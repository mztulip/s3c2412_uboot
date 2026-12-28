// SPDX-License-Identifier: GPL-2.0+
/*
 * Samsung S3C2412 / S3C2413 / S3C2440 SDI (SD/MMC) host controller driver
 * Supports SDSC, SDHC and SDXC cards in 1-bit and 4-bit PIO mode.
 */

#include <dm.h>
#include <errno.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <mmc.h>
#include <time.h>
#include <u-boot/schedule.h>
#include <asm/io.h>
#include <asm/arch/clk.h>
#include <asm/arch/s3c2412.h>

/* S3C2412 / S3C2440 SDI register offsets (base 0x5A000000) */
#define SDICON			0x00
#define SDIPRE			0x04
#define SDICMDARG		0x08
#define SDICMDCON		0x0C
#define SDICMDSTAT		0x10
#define SDIRSP0			0x14
#define SDIRSP1			0x18
#define SDIRSP2			0x1C
#define SDIRSP3			0x20
#define SDITIMER		0x24
#define SDIBSIZE		0x28
#define SDIDCON			0x2C
#define SDIDCNT			0x30
#define SDIDSTA			0x34
#define SDIFSTA			0x38
#define SDIIMSK			0x3C
#define SDIDATA			0x40

/* SDICON bits */
#define SDICON_SDRESET		BIT(8)
#define SDICON_MMCCLOCK		BIT(5)
#define SDICON_BYTEORDER	BIT(4)
#define SDICON_SDIOIRQ		BIT(3)
#define SDICON_RWAITEN		BIT(2)
#define SDICON_ENCLK		BIT(0)

/* SDICMDCON bits */
#define SDICMDCON_ABORT		BIT(12)
#define SDICMDCON_WITHDATA	BIT(11)
#define SDICMDCON_LONGRSP	BIT(10)
#define SDICMDCON_WAITRSP	BIT(9)
#define SDICMDCON_CMDSTART	BIT(8)
#define SDICMDCON_SENDERHOST	BIT(6)
#define SDICMDCON_INDEX_MASK	0x3F

/* SDICMDSTAT bits (write-1-to-clear) */
#define SDICMDSTAT_CRCFAIL	BIT(12)
#define SDICMDSTAT_CMDSENT	BIT(11)
#define SDICMDSTAT_CMDTIMEOUT	BIT(10)
#define SDICMDSTAT_RSPFIN	BIT(9)
#define SDICMDSTAT_XFERING	BIT(8)

/* SDIDCON bits */
#define SDIDCON_DS_WORD		(2U << 22)
#define SDIDCON_TXAFTERRESP	BIT(20)
#define SDIDCON_RXAFTERCMD	BIT(19)
#define SDIDCON_BLOCKMODE	BIT(17)
#define SDIDCON_WIDEBUS		BIT(16)
#define SDIDCON_DMAEN		BIT(15)
#define SDIDCON_DATSTART	BIT(14)
#define SDIDCON_XFER_RX		(2U << 12)
#define SDIDCON_XFER_TX		(3U << 12)
#define SDIDCON_BLKNUM_MASK	0xFFF

/* SDIDSTA bits (write-1-to-clear) */
#define SDIDSTA_SDIOIRQ		BIT(9)
#define SDIDSTA_FIFOFAIL	BIT(8)
#define SDIDSTA_CRCFAIL		BIT(7)
#define SDIDSTA_RXCRCFAIL	BIT(6)
#define SDIDSTA_DATATIMEOUT	BIT(5)
#define SDIDSTA_XFERFINISH	BIT(4)
#define SDIDSTA_BUSYFINISH	BIT(3)
#define SDIDSTA_TXDATAON	BIT(1)
#define SDIDSTA_RXDATAON	BIT(0)
#define SDIDSTA_ERR_MASK	(SDIDSTA_FIFOFAIL | SDIDSTA_CRCFAIL | \
				 SDIDSTA_RXCRCFAIL | SDIDSTA_DATATIMEOUT)

/* SDIFSTA bits */
#define SDIFSTA_FIFORESET	BIT(16)
#define SDIFSTA_FIFOFAIL	(3U << 14)
#define SDIFSTA_TFDET		BIT(13)
#define SDIFSTA_RFDET		BIT(12)
#define SDIFSTA_COUNT_MASK	0x7F

#define SDI_FIFO_SIZE		64

/* GPIO Port E offsets for SDCLK/SDCMD/SDDAT0..3 (GPE5..GPE10) */
#define GPECON_REG		((void __iomem *)(S3C2412_GPIO_BASE + 0x40))
#define GPEUP_REG		((void __iomem *)(S3C2412_GPIO_BASE + 0x48))
#define CLKPWR_CLKCON_REG	((void __iomem *)(S3C2412_CLKPWR_BASE + CLKCON_OFFSET))
#define CLKCON_PCLK_SDI		BIT(18)

struct s3c2412_sdi_plat {
	struct mmc_config cfg;
	struct mmc mmc;
};

struct s3c2412_sdi_priv {
	void __iomem *base;
	u32 bus_width;
};

static void s3c2412_sdi_hw_init(struct s3c2412_sdi_priv *priv)
{
	u32 con, up;

	/* Enable PCLK to SDI controller */
	setbits_le32(CLKPWR_CLKCON_REG, CLKCON_PCLK_SDI);

	/* Configure GPE5..GPE10 as SDCLK, SDCMD, SDDAT0..3 (func 0b10) */
	con = readl(GPECON_REG);
	con &= ~(0xFFFU << 10);
	con |= (0xAAA << 10);
	writel(con, GPECON_REG);

	/* Pull-up disabled on SDCLK (GPE5), enabled on SDCMD/SDDAT0..3 (GPE6..10) */
	up = readl(GPEUP_REG);
	up &= ~(0x3F << 5);
	up |= BIT(5);
	writel(up, GPEUP_REG);

	/* Soft-reset SDI controller and set safe init clock (~260 kHz) */
	writel(SDICON_SDRESET, priv->base + SDICON);
	udelay(100);
	writel(255, priv->base + SDIPRE);
	writel(0x007FFFFF, priv->base + SDITIMER);
	writel(0, priv->base + SDIIMSK);
	writel(SDICON_ENCLK, priv->base + SDICON);
	mdelay(2);
}

static int s3c2412_sdi_set_ios(struct udevice *dev)
{
	struct s3c2412_sdi_priv *priv = dev_get_priv(dev);
	struct mmc *mmc = mmc_get_mmc_dev(dev);
	ulong pclk = get_PCLK();
	u32 pre, con;

	priv->bus_width = mmc->bus_width;

	con = readl(priv->base + SDICON) & ~SDICON_SDRESET;

	if (mmc->clk_disable || mmc->clock == 0) {
		con &= ~SDICON_ENCLK;
		writel(con, priv->base + SDICON);
		return 0;
	}

	/* S3C2412: SDCLK = PCLK / (SDIPRE + 1) */
	if (mmc->clock >= pclk) {
		pre = 0;
	} else {
		pre = (pclk + mmc->clock - 1) / mmc->clock;
		if (pre > 0)
			pre--;
		if (pre > 255)
			pre = 255;
	}

	writel(pre, priv->base + SDIPRE);
	con |= SDICON_ENCLK;
	writel(con, priv->base + SDICON);
	udelay(100);

	return 0;
}

static int s3c2412_sdi_transfer_data(struct s3c2412_sdi_priv *priv,
				     struct mmc_data *data)
{
	u32 total = data->blocks * data->blocksize;
	u32 words = (total + 3) / 4;
	u32 i, sta, fsta;
	ulong start_ms;

	if (data->flags & MMC_DATA_READ) {
		u32 *dst = (u32 *)data->dest;

		for (i = 0; i < words; i++) {
			start_ms = get_timer(0);
			while (1) {
				fsta = readl(priv->base + SDIFSTA);
				if ((fsta & SDIFSTA_COUNT_MASK) >= 4)
					break;
				sta = readl(priv->base + SDIDSTA);
				if (sta & SDIDSTA_ERR_MASK)
					return -EIO;
				if (get_timer(start_ms) > 1000)
					return -ETIMEDOUT;
				if ((i & 0x3F) == 0)
					schedule();
			}
			dst[i] = readl(priv->base + SDIDATA);
		}
	} else {
		const u32 *src = (const u32 *)data->src;

		for (i = 0; i < words; i++) {
			start_ms = get_timer(0);
			while (1) {
				fsta = readl(priv->base + SDIFSTA);
				if (SDI_FIFO_SIZE - (fsta & SDIFSTA_COUNT_MASK) >= 4)
					break;
				sta = readl(priv->base + SDIDSTA);
				if (sta & SDIDSTA_ERR_MASK)
					return -EIO;
				if (get_timer(start_ms) > 1000)
					return -ETIMEDOUT;
				if ((i & 0x3F) == 0)
					schedule();
			}
			writel(src[i], priv->base + SDIDATA);
		}
	}

	/* Wait for data transfer finish */
	start_ms = get_timer(0);
	while (1) {
		sta = readl(priv->base + SDIDSTA);
		if (sta & SDIDSTA_ERR_MASK)
			return -EIO;
		if (sta & SDIDSTA_XFERFINISH)
			break;
		if (get_timer(start_ms) > 2000)
			return -ETIMEDOUT;
		schedule();
	}

	return 0;
}

static int s3c2412_sdi_send_cmd(struct udevice *dev, struct mmc_cmd *cmd,
				struct mmc_data *data)
{
	struct s3c2412_sdi_priv *priv = dev_get_priv(dev);
	u32 ccon, csta, dcon;
	ulong start_ms;
	int ret = 0;

	/* Clear previous status flags */
	writel(0xFFFFFFFF, priv->base + SDICMDSTAT);
	writel(0xFFFFFFFF, priv->base + SDIDSTA);
	writel(0, priv->base + SDIDCON);

	/* Prepare data path before sending command */
	if (data) {
		writel(0x007FFFFF, priv->base + SDITIMER);
		writel(data->blocksize, priv->base + SDIBSIZE);
		writel(SDIFSTA_FIFORESET, priv->base + SDIFSTA);

		dcon = (data->blocks & SDIDCON_BLKNUM_MASK) |
		       SDIDCON_BLOCKMODE | SDIDCON_DS_WORD | SDIDCON_DATSTART;
		if (priv->bus_width == 4)
			dcon |= SDIDCON_WIDEBUS;
		if (data->flags & MMC_DATA_READ)
			dcon |= SDIDCON_RXAFTERCMD | SDIDCON_XFER_RX;
		else
			dcon |= SDIDCON_TXAFTERRESP | SDIDCON_XFER_TX;

		writel(dcon, priv->base + SDIDCON);
	}

	/* Issue command */
	writel(cmd->cmdarg, priv->base + SDICMDARG);

	ccon = (cmd->cmdidx & SDICMDCON_INDEX_MASK) |
	       SDICMDCON_SENDERHOST | SDICMDCON_CMDSTART;
	if (cmd->resp_type & MMC_RSP_PRESENT)
		ccon |= SDICMDCON_WAITRSP;
	if (cmd->resp_type & MMC_RSP_136)
		ccon |= SDICMDCON_LONGRSP;
	if (data)
		ccon |= SDICMDCON_WITHDATA;

	writel(ccon, priv->base + SDICMDCON);

	/* Wait for command sent or response received */
	start_ms = get_timer(0);
	while (1) {
		csta = readl(priv->base + SDICMDSTAT);
		if (cmd->resp_type & MMC_RSP_PRESENT) {
			if (csta & SDICMDSTAT_CMDTIMEOUT) {
				ret = -ETIMEDOUT;
				goto done;
			}
			if (csta & SDICMDSTAT_RSPFIN)
				break;
		} else {
			if (csta & SDICMDSTAT_CMDSENT)
				break;
		}
		if (get_timer(start_ms) > 500) {
			ret = -ETIMEDOUT;
			goto done;
		}
	}

	if ((cmd->resp_type & MMC_RSP_CRC) && (csta & SDICMDSTAT_CRCFAIL)) {
		ret = -EILSEQ;
		goto done;
	}

	if (cmd->resp_type & MMC_RSP_136) {
		cmd->response[0] = readl(priv->base + SDIRSP0);
		cmd->response[1] = readl(priv->base + SDIRSP1);
		cmd->response[2] = readl(priv->base + SDIRSP2);
		cmd->response[3] = readl(priv->base + SDIRSP3);
	} else if (cmd->resp_type & MMC_RSP_PRESENT) {
		cmd->response[0] = readl(priv->base + SDIRSP0);
	}

	if (data)
		ret = s3c2412_sdi_transfer_data(priv, data);

done:
	writel(0xFFFFFFFF, priv->base + SDICMDSTAT);
	writel(0xFFFFFFFF, priv->base + SDIDSTA);
	if (data)
		writel(0, priv->base + SDIDCON);
	return ret;
}

static const struct dm_mmc_ops s3c2412_sdi_ops = {
	.send_cmd	= s3c2412_sdi_send_cmd,
	.set_ios	= s3c2412_sdi_set_ios,
};

static int s3c2412_sdi_probe(struct udevice *dev)
{
	struct mmc_uclass_priv *upriv = dev_get_uclass_priv(dev);
	struct s3c2412_sdi_plat *plat = dev_get_plat(dev);
	struct s3c2412_sdi_priv *priv = dev_get_priv(dev);
	struct mmc_config *cfg = &plat->cfg;
	fdt_addr_t addr;

	addr = dev_read_addr(dev);
	if (addr == FDT_ADDR_T_NONE)
		return -EINVAL;
	priv->base = (void __iomem *)addr;
	priv->bus_width = 1;

	s3c2412_sdi_hw_init(priv);

	cfg->name = dev->name;
	cfg->voltages = MMC_VDD_32_33 | MMC_VDD_33_34;
	cfg->host_caps = MMC_MODE_4BIT;
	cfg->f_min = 400000;
	cfg->f_max = 25000000;
	cfg->b_max = 128;

	upriv->mmc = &plat->mmc;
	return 0;
}

static int s3c2412_sdi_bind(struct udevice *dev)
{
	struct s3c2412_sdi_plat *plat = dev_get_plat(dev);

	return mmc_bind(dev, &plat->mmc, &plat->cfg);
}

static const struct udevice_id s3c2412_sdi_ids[] = {
	{ .compatible = "samsung,s3c2412-sdi" },
	{ .compatible = "samsung,s3c2440-sdi" },
	{ }
};

U_BOOT_DRIVER(s3c2412_sdi) = {
	.name		= "s3c2412_sdi",
	.id		= UCLASS_MMC,
	.of_match	= s3c2412_sdi_ids,
	.bind		= s3c2412_sdi_bind,
	.probe		= s3c2412_sdi_probe,
	.ops		= &s3c2412_sdi_ops,
	.plat_auto	= sizeof(struct s3c2412_sdi_plat),
	.priv_auto	= sizeof(struct s3c2412_sdi_priv),
};
