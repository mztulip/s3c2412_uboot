// SPDX-License-Identifier: GPL-2.0+
/*
 * S3C2412 4-wire resistive touchscreen driver + on-screen keyboard (OSK)
 * + console scrollback for Lark FreeBird (320x240 RGB565 framebuffer).
 *
 * Non-blocking at boot: UART2 and USB ACM start immediately and vidconsole
 * uses the full 320x240 display. Touch polling runs passively in
 * touchkbd_tstc() via CONSOLE_MUX. On the first touch:
 *  - if not yet calibrated (in RAM), runs a 4-point affine calibration
 *    (cancellable from UART/USB);
 *  - once calibrated, slides up a 320x104 on-screen QWERTY/SYM keyboard plus
 *    a 16 px scroll toolbar (PGUP / PGDN / END / status) while keeping
 *    vidconsole active in the top 320x120 (15-row) area.
 *  - Users can scroll through the 256-line console history either via the
 *    toolbar buttons or by dragging vertically on the console area.
 */

#include <command.h>
#include <console.h>
#include <dm.h>
#include <errno.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <stdio_dev.h>
#include <string.h>
#include <time.h>
#include <u-boot/schedule.h>
#include <video.h>
#include <video_console.h>
#include <video_font_6x8.h>
#include <asm/io.h>
#include <asm/arch/s3c2412.h>

/* ---- S3C2412 ADC / Touchscreen registers (0x58000000) ---- */

#define ADCREG(off)		((void __iomem *)(S3C2412_ADC_BASE + (off)))
#define ADCCON			ADCREG(0x00)
#define ADCTSC			ADCREG(0x04)
#define ADCDLY			ADCREG(0x08)
#define ADCDAT0			ADCREG(0x0C)
#define ADCDAT1			ADCREG(0x10)
#define ADCUPDN			ADCREG(0x14)

#define CLKPWR_CLKCON		((void __iomem *)(S3C2412_CLKPWR_BASE + CLKCON_OFFSET))
#define CLKCON_PCLK_ADC		BIT(24)

#define ADCCON_ECFLG		BIT(15)
#define ADCCON_PRSCEN		BIT(14)
#define ADCCON_PRSCVL(v)	(((v) & 0xff) << 6)
#define ADCCON_STDBM		BIT(2)
#define ADCCON_ENABLE_START	BIT(0)

/* 66.5 MHz / (66 + 1) ~= 992 kHz (< 2.5 MHz max ADC clock) */
#define ADCCON_BASE		(ADCCON_PRSCEN | ADCCON_PRSCVL(66))

#define ADCTSC_YM_SEN		BIT(7)
#define ADCTSC_YP_SEN		BIT(6)
#define ADCTSC_XM_SEN		BIT(5)
#define ADCTSC_XP_SEN		BIT(4)
#define ADCTSC_PULL_UP_DIS	BIT(3)
#define ADCTSC_AUTO_PST		BIT(2)
#define ADCTSC_XY_PST(v)	((v) & 0x3)

/* Wait-for-interrupt mode, waiting for stylus down */
#define ADCTSC_WAIT_DOWN	(ADCTSC_YM_SEN | ADCTSC_YP_SEN | ADCTSC_XP_SEN | ADCTSC_XY_PST(3))
/* Auto sequential X/Y conversion */
#define ADCTSC_AUTO_XY		(ADCTSC_PULL_UP_DIS | ADCTSC_AUTO_PST)

#define ADCDAT_UPDOWN		BIT(15)	/* 0 = stylus down, 1 = stylus up */
#define ADCDAT_MASK		0x3ff

/* ---- Screen, toolbar & keyboard geometry (320x240 RGB565) ---- */

#define SCR_W			320
#define SCR_H			240
#define CON_H_KBD		120	/* 15 text rows (15 * 8 = 120 px) */
#define BAR_Y			120	/* 16 px scroll toolbar (y=120..135) */
#define BAR_H			16
#define KBD_Y			136	/* 104 px keyboard (4 rows * 26 px) */
#define KBD_H			(SCR_H - KBD_Y)
#define KBD_ROW_H		26

/* RGB565 colors */
#define COL_BLACK		0x0000
#define COL_WHITE		0xFFFF
#define COL_RED			0xF800
#define COL_GREEN		0x07E0
#define COL_YELLOW		0xFFE0
#define COL_CYAN		0x07FF
#define COL_BG			0x18E3	/* dark slate */
#define COL_BAR_BG		0x10A2	/* very dark bar background */
#define COL_BAR_BTN		0x2965	/* toolbar button */
#define COL_KEY			0x39E7	/* medium gray */
#define COL_KEY_SPEC		0x2965	/* darker gray for modifiers */
#define COL_KEY_ENTER		0x1C64	/* dark green for ENTER */
#define COL_KEY_PRESSED		0x24BE	/* bright blue highlight */
#define COL_KEY_ACTIVE		0x03EF	/* teal for active SHF/123 */
#define COL_BORDER		0x6B4D	/* light gray key border */

/* ---- Console scrollback ring buffer (256 lines x 53 cols) ---- */

#define SB_LINES		256
#define SB_COLS			53	/* 320 / 6 = 53 chars */
#define SB_PAGE_STEP		8	/* lines per PGUP / PGDN tap */

static char sb_buf[SB_LINES][SB_COLS + 1];
static int sb_head;		/* index of current active line (0..SB_LINES-1) */
static int sb_count = 1;	/* total valid lines in buffer (1..SB_LINES) */
static int sb_col;		/* current column in active line (0..SB_COLS) */
static int sb_scroll;		/* lines scrolled up from live bottom (0 = live) */

/* ---- Calibration state (RAM only) ---- */

struct ts_cal_data {
	bool valid;
	s32 cx, cy;		/* raw center */
	s32 dx_rx, dx_ry;	/* raw delta for +256 px in X */
	s32 dy_rx, dy_ry;	/* raw delta for +176 px in Y */
	s32 det;		/* dx_rx * dy_ry - dy_rx * dx_ry */
};

static struct ts_cal_data ts_cal;

/* 4 calibration targets on 320x240 (span: dx=256, dy=176) */
static const struct {
	int x;
	int y;
} cal_pts[4] = {
	{  32,  32 },	/* TL */
	{ 288,  32 },	/* TR */
	{ 288, 208 },	/* BR */
	{  32, 208 },	/* BL */
};

/* ---- Keyboard state & key definitions ---- */

enum kbd_layer {
	LAYER_LOWER = 0,
	LAYER_UPPER = 1,
	LAYER_SYM   = 2,
};

enum key_action {
	ACT_CHAR = 0,
	ACT_SHIFT,
	ACT_SYM,
	ACT_BKSP,
	ACT_ENTER,
	ACT_HIDE,
};

struct osk_key {
	u16 x, y, w, h;
	enum key_action act;
	char ch;
	const char *label;
};

#define MAX_KEYS	35

static struct osk_key osk_keys[MAX_KEYS];
static int osk_key_count;

static bool kbd_visible;
static enum kbd_layer kbd_layer = LAYER_LOWER;
static int pressed_key = -1;
static bool pen_was_down;
static bool ignore_until_up;
static bool in_calibrate;
static bool dragging_console;
static int drag_last_y;
static ulong last_poll_ms;

static int orig_ysize;
static int orig_rows;

/* Circular input FIFO for stdio getc/tstc */
#define KBD_FIFO_SIZE	64
static char kbd_fifo[KBD_FIFO_SIZE];
static u8 kbd_head;
static u8 kbd_tail;

/* Forward declarations */
static void sb_render(bool sync);
static void bar_redraw(void);

static void kbd_fifo_push(char c)
{
	u8 next = (kbd_head + 1) % KBD_FIFO_SIZE;

	if (next != kbd_tail) {
		kbd_fifo[kbd_head] = c;
		kbd_head = next;
	}
}

static bool kbd_fifo_empty(void)
{
	return kbd_head == kbd_tail;
}

static int kbd_fifo_pop(void)
{
	char c;

	if (kbd_fifo_empty())
		return -1;
	c = kbd_fifo[kbd_tail];
	kbd_tail = (kbd_tail + 1) % KBD_FIFO_SIZE;
	return (unsigned char)c;
}

/* ---- Low-level S3C2412 ADC / Touchscreen hardware ---- */

static void ts_hw_init(void)
{
	setbits_le32(CLKPWR_CLKCON, CLKCON_PCLK_ADC);
	writel(ADCCON_BASE, ADCCON);
	writel(1000, ADCDLY);
	writel(ADCTSC_WAIT_DOWN, ADCTSC);
	udelay(100);
}

static bool ts_is_down(void)
{
	return !(readl(ADCDAT0) & ADCDAT_UPDOWN);
}

static int ts_read_raw_once(int *rx, int *ry)
{
	int t;
	u32 d0, d1;

	writel(ADCTSC_AUTO_XY, ADCTSC);
	writel(ADCCON_BASE | ADCCON_ENABLE_START, ADCCON);

	/* Wait for ENABLE_START to clear */
	for (t = 0; t < 2000; t++) {
		if (!(readl(ADCCON) & ADCCON_ENABLE_START))
			break;
		udelay(1);
	}

	/* Wait for End-Of-Conversion */
	for (t = 0; t < 2000; t++) {
		if (readl(ADCCON) & ADCCON_ECFLG)
			break;
		udelay(1);
	}
	if (!(readl(ADCCON) & ADCCON_ECFLG)) {
		writel(ADCTSC_WAIT_DOWN, ADCTSC);
		return -ETIMEDOUT;
	}

	d0 = readl(ADCDAT0);
	d1 = readl(ADCDAT1);

	/* Return to wait-for-down mode and let XP/YM settle */
	writel(ADCTSC_WAIT_DOWN, ADCTSC);
	udelay(60);

	if (!ts_is_down())
		return -EAGAIN;

	*rx = d0 & ADCDAT_MASK;
	*ry = d1 & ADCDAT_MASK;
	return 0;
}

static void sort5(int a[5])
{
	int i, j, tmp;

	for (i = 1; i < 5; i++) {
		tmp = a[i];
		j = i - 1;
		while (j >= 0 && a[j] > tmp) {
			a[j + 1] = a[j];
			j--;
		}
		a[j + 1] = tmp;
	}
}

/* Take 5 samples and return the median to reject resistive touch noise */
static int ts_read_raw(int *rx, int *ry)
{
	int xs[5], ys[5];
	int i, ret;

	for (i = 0; i < 5; i++) {
		ret = ts_read_raw_once(&xs[i], &ys[i]);
		if (ret)
			return ret;
		udelay(120);
	}
	sort5(xs);
	sort5(ys);
	*rx = xs[2];
	*ry = ys[2];
	return 0;
}

static bool ts_raw_to_screen(int rx, int ry, int *sx, int *sy)
{
	s32 drx, dry, x, y;

	if (!ts_cal.valid || ts_cal.det == 0)
		return false;

	drx = (s32)rx - ts_cal.cx;
	dry = (s32)ry - ts_cal.cy;

	x = 160 + (256 * (ts_cal.dy_ry * drx - ts_cal.dy_rx * dry)) / ts_cal.det;
	y = 120 + (176 * (-ts_cal.dx_ry * drx + ts_cal.dx_rx * dry)) / ts_cal.det;

	if (x < 0)
		x = 0;
	if (x >= SCR_W)
		x = SCR_W - 1;
	if (y < 0)
		y = 0;
	if (y >= SCR_H)
		y = SCR_H - 1;

	*sx = (int)x;
	*sy = (int)y;
	return true;
}

/* ---- Direct RGB565 framebuffer drawing helpers ---- */

static struct udevice *get_video_dev(void)
{
	struct udevice *dev;

	if (uclass_first_device_err(UCLASS_VIDEO, &dev))
		return NULL;
	return dev;
}

static struct udevice *get_vidconsole_dev(void)
{
	struct udevice *dev;

	if (uclass_first_device_err(UCLASS_VIDEO_CONSOLE, &dev))
		return NULL;
	return dev;
}

static u16 *get_fb(struct udevice **vid_out)
{
	struct udevice *vid = get_video_dev();
	struct video_priv *vp;

	if (!vid)
		return NULL;
	vp = dev_get_uclass_priv(vid);
	if (!vp || !vp->fb || vp->bpix != VIDEO_BPP16)
		return NULL;
	if (vid_out)
		*vid_out = vid;
	return (u16 *)vp->fb;
}

static void fb_put_px(u16 *fb, int x, int y, u16 col)
{
	if (x >= 0 && x < SCR_W && y >= 0 && y < SCR_H)
		fb[y * SCR_W + x] = col;
}

static void fb_fill_rect(u16 *fb, int x, int y, int w, int h, u16 col)
{
	int r, c;

	if (x < 0) {
		w += x;
		x = 0;
	}
	if (y < 0) {
		h += y;
		y = 0;
	}
	if (x + w > SCR_W)
		w = SCR_W - x;
	if (y + h > SCR_H)
		h = SCR_H - y;
	for (r = y; r < y + h; r++) {
		u16 *row = &fb[r * SCR_W + x];

		for (c = 0; c < w; c++)
			row[c] = col;
	}
}

static void fb_draw_rect(u16 *fb, int x, int y, int w, int h, u16 col)
{
	fb_fill_rect(fb, x, y, w, 1, col);
	fb_fill_rect(fb, x, y + h - 1, w, 1, col);
	fb_fill_rect(fb, x, y, 1, h, col);
	fb_fill_rect(fb, x + w - 1, y, 1, h, col);
}

static void fb_draw_char(u16 *fb, int x, int y, char ch, u16 fg, int scale)
{
	const unsigned char *glyph = &video_fontdata_6x8[((unsigned char)ch) * 8];
	int row, col, sr, sc;

	for (row = 0; row < 8; row++) {
		unsigned char bits = glyph[row];

		for (col = 0; col < 6; col++) {
			if (bits & (0x80 >> col)) {
				for (sr = 0; sr < scale; sr++)
					for (sc = 0; sc < scale; sc++)
						fb_put_px(fb,
							  x + col * scale + sc,
							  y + row * scale + sr,
							  fg);
			}
		}
	}
}

static void fb_draw_str(u16 *fb, int x, int y, const char *s, u16 fg, int scale)
{
	while (*s) {
		fb_draw_char(fb, x, y, *s++, fg, scale);
		x += 6 * scale;
	}
}

static void fb_draw_crosshair(u16 *fb, int cx, int cy, u16 col, u16 center_col)
{
	fb_fill_rect(fb, cx - 12, cy - 1, 25, 3, col);
	fb_fill_rect(fb, cx - 1, cy - 12, 3, 25, col);
	fb_fill_rect(fb, cx - 3, cy - 3, 7, 7, center_col);
}

/* ---- Console scrollback capture & rendering ---- */

static void sb_newline(void)
{
	sb_head = (sb_head + 1) % SB_LINES;
	sb_buf[sb_head][0] = '\0';
	sb_col = 0;
	if (sb_count < SB_LINES)
		sb_count++;
}

static int sb_visible_rows(void)
{
	return kbd_visible ? (CON_H_KBD / 8) : (SCR_H / 8);
}

static int sb_max_scroll(void)
{
	int vis = sb_visible_rows();

	return sb_count > vis ? (sb_count - vis) : 0;
}

static void sb_set_scroll(int new_scroll)
{
	int max_s = sb_max_scroll();

	if (new_scroll < 0)
		new_scroll = 0;
	if (new_scroll > max_s)
		new_scroll = max_s;
	if (new_scroll == sb_scroll)
		return;

	sb_scroll = new_scroll;
	sb_render(true);
	if (kbd_visible)
		bar_redraw();
}

/*
 * Called from vidconsole_put_char() for every non-escape character printed
 * to the video console. Records into the 256-line ring buffer and snaps
 * back to live view if new output arrives while scrolled back.
 */
void board_vidconsole_putc_hook(char ch)
{
	if (sb_scroll > 0 && !in_calibrate) {
		sb_scroll = 0;
		sb_render(false);
		if (kbd_visible)
			bar_redraw();
	}

	switch (ch) {
	case '\r':
		sb_col = 0;
		break;
	case '\n':
		sb_newline();
		break;
	case '\b':
		if (sb_col > 0) {
			sb_col--;
			sb_buf[sb_head][sb_col] = ' ';
		}
		break;
	case '\t': {
		int next_tab = (sb_col + 8) & ~7;

		if (next_tab > SB_COLS)
			next_tab = SB_COLS;
		while (sb_col < next_tab) {
			sb_buf[sb_head][sb_col++] = ' ';
			sb_buf[sb_head][sb_col] = '\0';
		}
		if (sb_col >= SB_COLS)
			sb_newline();
		break;
	}
	default:
		if ((unsigned char)ch >= 0x20) {
			if (sb_col >= SB_COLS)
				sb_newline();
			sb_buf[sb_head][sb_col++] = ch;
			if (sb_buf[sb_head][sb_col] == '\0' || sb_col == SB_COLS)
				sb_buf[sb_head][sb_col] = '\0';
		}
		break;
	}
}

/* Render the visible console rows from the scrollback ring buffer */
static void sb_render(bool sync)
{
	struct udevice *vid = NULL;
	struct udevice *vc = get_vidconsole_dev();
	u16 *fb = get_fb(&vid);
	int vis = sb_visible_rows();
	int area_h = vis * 8;
	int bottom_age = sb_scroll;	/* 0 = sb_head, 1 = line before sb_head */
	int top_age, row, age, idx;
	int shown;

	if (!fb || !vid)
		return;

	fb_fill_rect(fb, 0, 0, SCR_W, area_h, COL_BLACK);

	shown = sb_count - bottom_age;
	if (shown > vis)
		shown = vis;
	if (shown < 0)
		shown = 0;

	top_age = bottom_age + shown - 1;
	for (row = 0; row < shown; row++) {
		age = top_age - row;
		idx = (sb_head - age + SB_LINES) % SB_LINES;
		fb_draw_str(fb, 0, row * 8, sb_buf[idx], COL_WHITE, 1);
	}

	/* Keep vidconsole cursor synchronized when at live bottom */
	if (vc && sb_scroll == 0) {
		struct vidconsole_priv *vcp = dev_get_uclass_priv(vc);
		int cur_row = shown > 0 ? (shown - 1) : 0;

		vcp->ycur = cur_row * vcp->y_charsize;
		vcp->xcur_frac = VID_TO_POS(sb_col * vcp->x_charsize);
	}

	if (sync)
		video_sync(vid, true);
}

/* ---- Scroll toolbar (y=120..135) ---- */

static void bar_redraw(void)
{
	struct udevice *vid = NULL;
	u16 *fb = get_fb(&vid);
	char status[32];
	u16 status_col;

	if (!fb || !vid || !kbd_visible)
		return;

	fb_fill_rect(fb, 0, BAR_Y, SCR_W, BAR_H, COL_BAR_BG);
	fb_fill_rect(fb, 0, BAR_Y, SCR_W, 1, COL_CYAN);

	/* [0..63] ^ PGUP */
	fb_fill_rect(fb, 1, BAR_Y + 2, 62, BAR_H - 3, COL_BAR_BTN);
	fb_draw_rect(fb, 1, BAR_Y + 2, 62, BAR_H - 3, COL_BORDER);
	fb_draw_str(fb, 14, BAR_Y + 4, "^ PGUP", COL_WHITE, 1);

	/* [64..127] v PGDN */
	fb_fill_rect(fb, 65, BAR_Y + 2, 62, BAR_H - 3, COL_BAR_BTN);
	fb_draw_rect(fb, 65, BAR_Y + 2, 62, BAR_H - 3, COL_BORDER);
	fb_draw_str(fb, 78, BAR_Y + 4, "v PGDN", COL_WHITE, 1);

	/* [128..183] END */
	fb_fill_rect(fb, 129, BAR_Y + 2, 54, BAR_H - 3,
		     sb_scroll > 0 ? COL_KEY_ACTIVE : COL_BAR_BTN);
	fb_draw_rect(fb, 129, BAR_Y + 2, 54, BAR_H - 3, COL_BORDER);
	fb_draw_str(fb, 147, BAR_Y + 4, "END", COL_WHITE, 1);

	/* [184..319] Status text */
	if (sb_scroll > 0) {
		snprintf(status, sizeof(status), "SCROLL -%d/%d",
			 sb_scroll, sb_count);
		status_col = COL_YELLOW;
	} else {
		snprintf(status, sizeof(status), "LIVE (%dL)", sb_count);
		status_col = COL_GREEN;
	}
	fb_draw_str(fb, 192, BAR_Y + 4, status, status_col, 1);

	video_sync(vid, true);
}

static bool bar_handle_tap(int x, int y)
{
	if (y < BAR_Y || y >= BAR_Y + BAR_H)
		return false;

	if (x < 64)
		sb_set_scroll(sb_scroll + SB_PAGE_STEP);
	else if (x < 128)
		sb_set_scroll(sb_scroll - SB_PAGE_STEP);
	else if (x < 184)
		sb_set_scroll(0);
	return true;
}

/* ---- Keyboard layout & rendering ---- */

static void kbd_build_layout(void)
{
	static const char *const rows_lower[3] = {
		"qwertyuiop",
		"asdfghjkl-",
		" zxcvbnm. ",
	};
	static const char *const rows_upper[3] = {
		"QWERTYUIOP",
		"ASDFGHJKL_",
		" ZXCVBNM, ",
	};
	static const char *const rows_sym[3] = {
		"1234567890",
		"-/:;()$&@\"",
		" .,?!'=+* ",
	};
	const char *const *rows;
	int r, c, n = 0;

	if (kbd_layer == LAYER_LOWER)
		rows = rows_lower;
	else if (kbd_layer == LAYER_UPPER)
		rows = rows_upper;
	else
		rows = rows_sym;

	/* Rows 0..2: 10 keys of 32x26 px each */
	for (r = 0; r < 3; r++) {
		for (c = 0; c < 10; c++) {
			struct osk_key *k = &osk_keys[n++];

			k->x = c * 32;
			k->y = KBD_Y + r * KBD_ROW_H;
			k->w = 32;
			k->h = KBD_ROW_H;
			k->label = NULL;

			if (r == 2 && c == 0) {
				if (kbd_layer == LAYER_SYM) {
					k->act = ACT_SYM;
					k->label = "ABC";
				} else {
					k->act = ACT_SHIFT;
					k->label = "SHF";
				}
				k->ch = 0;
			} else if (r == 2 && c == 9) {
				k->act = ACT_BKSP;
				k->ch = '\b';
				k->label = "DEL";
			} else {
				k->act = ACT_CHAR;
				k->ch = rows[r][c];
			}
		}
	}

	/* Row 3: [123/ABC 56] [/ or _ 40] [SPACE 96] [HIDE 56] [ENTER 72] */
	osk_keys[n++] = (struct osk_key){
		0, KBD_Y + 3 * KBD_ROW_H, 56, KBD_ROW_H,
		ACT_SYM, 0, (kbd_layer == LAYER_SYM) ? "ABC" : "123"
	};
	osk_keys[n++] = (struct osk_key){
		56, KBD_Y + 3 * KBD_ROW_H, 40, KBD_ROW_H,
		ACT_CHAR, (kbd_layer == LAYER_SYM) ? '_' : '/', NULL
	};
	osk_keys[n++] = (struct osk_key){
		96, KBD_Y + 3 * KBD_ROW_H, 96, KBD_ROW_H,
		ACT_CHAR, ' ', "SPACE"
	};
	osk_keys[n++] = (struct osk_key){
		192, KBD_Y + 3 * KBD_ROW_H, 56, KBD_ROW_H,
		ACT_HIDE, 0, "HIDE"
	};
	osk_keys[n++] = (struct osk_key){
		248, KBD_Y + 3 * KBD_ROW_H, 72, KBD_ROW_H,
		ACT_ENTER, '\r', "ENTER"
	};

	osk_key_count = n;
}

static void kbd_draw_key(u16 *fb, int idx, bool pressed)
{
	const struct osk_key *k = &osk_keys[idx];
	u16 bg;
	char buf[2];
	const char *txt;
	int scale, tw, th, tx, ty;

	if (pressed) {
		bg = COL_KEY_PRESSED;
	} else if (k->act == ACT_ENTER) {
		bg = COL_KEY_ENTER;
	} else if (k->act == ACT_SHIFT && kbd_layer == LAYER_UPPER) {
		bg = COL_KEY_ACTIVE;
	} else if (k->act == ACT_SYM && kbd_layer == LAYER_SYM) {
		bg = COL_KEY_ACTIVE;
	} else if (k->act != ACT_CHAR || k->label) {
		bg = COL_KEY_SPEC;
	} else {
		bg = COL_KEY;
	}

	fb_fill_rect(fb, k->x + 1, k->y + 1, k->w - 2, k->h - 2, bg);
	fb_draw_rect(fb, k->x + 1, k->y + 1, k->w - 2, k->h - 2, COL_BORDER);

	if (k->label) {
		txt = k->label;
		scale = 1;
	} else {
		buf[0] = k->ch;
		buf[1] = '\0';
		txt = buf;
		scale = 2;
	}

	tw = strlen(txt) * 6 * scale;
	th = 8 * scale;
	tx = k->x + (k->w - tw) / 2;
	ty = k->y + (k->h - th) / 2;
	fb_draw_str(fb, tx, ty, txt, COL_WHITE, scale);
}

static void kbd_redraw_all(void)
{
	struct udevice *vid = NULL;
	u16 *fb = get_fb(&vid);
	int i;

	if (!fb)
		return;

	kbd_build_layout();
	fb_fill_rect(fb, 0, KBD_Y, SCR_W, KBD_H, COL_BG);

	for (i = 0; i < osk_key_count; i++)
		kbd_draw_key(fb, i, i == pressed_key);

	bar_redraw();
	video_sync(vid, true);
}

static void kbd_show(void)
{
	struct udevice *vid = get_video_dev();
	struct udevice *vc = get_vidconsole_dev();
	struct video_priv *vp;
	struct vidconsole_priv *vcp;

	if (!vid || !vc)
		return;
	vp = dev_get_uclass_priv(vid);
	vcp = dev_get_uclass_priv(vc);

	if (!kbd_visible) {
		orig_ysize = vp->ysize;
		orig_rows = vcp->rows;
		vp->ysize = CON_H_KBD;
		vcp->rows = CON_H_KBD / vcp->y_charsize;
		kbd_visible = true;
	}

	sb_scroll = 0;
	pressed_key = -1;
	sb_render(false);
	kbd_redraw_all();
}

static void kbd_hide(void)
{
	struct udevice *vid = get_video_dev();
	struct udevice *vc = get_vidconsole_dev();

	if (!kbd_visible)
		return;

	if (vid && orig_ysize > 0) {
		struct video_priv *vp = dev_get_uclass_priv(vid);

		vp->ysize = orig_ysize;
	}
	if (vc && orig_rows > 0) {
		struct vidconsole_priv *vcp = dev_get_uclass_priv(vc);

		vcp->rows = orig_rows;
	}

	kbd_visible = false;
	sb_scroll = 0;
	pressed_key = -1;
	dragging_console = false;

	/* Restore full 30-row history view on the whole screen */
	sb_render(true);
}

static int kbd_hit_test(int x, int y)
{
	int i;

	if (y < KBD_Y)
		return -1;
	for (i = 0; i < osk_key_count; i++) {
		const struct osk_key *k = &osk_keys[i];

		if (x >= k->x && x < k->x + k->w &&
		    y >= k->y && y < k->y + k->h)
			return i;
	}
	return -1;
}

/* ---- Non-recursive check for abort from serial/usbacm during calibration ---- */

static bool other_console_key_pressed(void)
{
	static const char *const names[] = { "serial", "usbacm" };
	int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct stdio_dev *sdev = stdio_get_by_name(names[i]);

		if (sdev && sdev->tstc && sdev->tstc(sdev)) {
			if (sdev->getc)
				sdev->getc(sdev);
			return true;
		}
	}
	return false;
}

/* ---- Interactive 4-point affine calibration ---- */

static int touch_calibrate(void)
{
	struct udevice *vid = NULL;
	u16 *fb = get_fb(&vid);
	int rx[4], ry[4];
	int i, up_cnt;
	bool was_visible = kbd_visible;
	char msg[64];

	if (!fb || !vid)
		return -ENODEV;

	in_calibrate = true;
	if (was_visible)
		kbd_hide();

	for (i = 0; i < 4; i++) {
		fb_fill_rect(fb, 0, 0, SCR_W, SCR_H, COL_BLACK);
		snprintf(msg, sizeof(msg), "TOUCH CALIBRATION (%d/4)", i + 1);
		fb_draw_str(fb, 80, 96, msg, COL_YELLOW, 1);
		fb_draw_str(fb, 68, 114, "Tap the + crosshair", COL_WHITE, 1);
		fb_draw_str(fb, 44, 130, "(press UART/USB key to cancel)",
			    COL_BORDER, 1);
		fb_draw_crosshair(fb, cal_pts[i].x, cal_pts[i].y,
				  COL_WHITE, COL_RED);
		video_sync(vid, true);

		/* First wait for stylus UP (debounce 80 ms) */
		up_cnt = 0;
		while (up_cnt < 8) {
			schedule();
			if (other_console_key_pressed())
				goto cancelled;
			if (!ts_is_down())
				up_cnt++;
			else
				up_cnt = 0;
			mdelay(10);
		}

		/* Now wait for a clean stylus DOWN + median read */
		while (1) {
			schedule();
			if (other_console_key_pressed())
				goto cancelled;
			if (ts_is_down()) {
				mdelay(25);
				if (ts_read_raw(&rx[i], &ry[i]) == 0)
					break;
			}
			mdelay(10);
		}

		/* Visual confirmation */
		fb_draw_crosshair(fb, cal_pts[i].x, cal_pts[i].y,
				  COL_GREEN, COL_GREEN);
		video_sync(vid, true);
		mdelay(150);
	}

	/* Compute 2D affine calibration from the 4 corners */
	{
		s32 dx_rx = ((rx[1] - rx[0]) + (rx[2] - rx[3])) / 2;
		s32 dx_ry = ((ry[1] - ry[0]) + (ry[2] - ry[3])) / 2;
		s32 dy_rx = ((rx[3] - rx[0]) + (rx[2] - rx[1])) / 2;
		s32 dy_ry = ((ry[3] - ry[0]) + (ry[2] - ry[1])) / 2;
		s32 det = dx_rx * dy_ry - dy_rx * dx_ry;
		s32 abs_det = det < 0 ? -det : det;

		if (abs_det < 5000) {
			fb_fill_rect(fb, 0, 0, SCR_W, SCR_H, COL_BLACK);
			fb_draw_str(fb, 40, 112,
				    "Calibration failed (bad points)",
				    COL_RED, 1);
			video_sync(vid, true);
			mdelay(1000);
			goto cancelled;
		}

		ts_cal.cx = (rx[0] + rx[1] + rx[2] + rx[3]) / 4;
		ts_cal.cy = (ry[0] + ry[1] + ry[2] + ry[3]) / 4;
		ts_cal.dx_rx = dx_rx;
		ts_cal.dx_ry = dx_ry;
		ts_cal.dy_rx = dy_rx;
		ts_cal.dy_ry = dy_ry;
		ts_cal.det = det;
		ts_cal.valid = true;
	}

	/* Wait for release so we don't immediately click a key */
	up_cnt = 0;
	while (up_cnt < 5) {
		schedule();
		if (!ts_is_down())
			up_cnt++;
		else
			up_cnt = 0;
		mdelay(10);
	}

	in_calibrate = false;
	pen_was_down = false;
	ignore_until_up = false;

	kbd_show();
	printf("\nTouch calibrated (det=%d). Keyboard active.\n", ts_cal.det);
	return 0;

cancelled:
	in_calibrate = false;
	pen_was_down = false;
	ignore_until_up = true;
	sb_render(true);
	printf("\nTouch calibration cancelled.\n");
	return -ECANCELED;
}

/* ---- stdio_dev polling (called via CONSOLE_MUX) ---- */

static void touchkbd_poll(void)
{
	struct udevice *vid = NULL;
	u16 *fb;
	bool down;
	int rx, ry, sx, sy, hit;

	if (in_calibrate)
		return;

	if (get_timer(last_poll_ms) < 15)
		return;
	last_poll_ms = get_timer(0);

	down = ts_is_down();

	if (!down) {
		if (pressed_key >= 0 && kbd_visible) {
			fb = get_fb(&vid);
			if (fb && vid) {
				kbd_draw_key(fb, pressed_key, false);
				video_sync(vid, true);
			}
			pressed_key = -1;
		}
		pen_was_down = false;
		ignore_until_up = false;
		dragging_console = false;
		return;
	}

	if (ignore_until_up)
		return;

	/* Continuous vertical drag-scroll when dragging inside console area */
	if (dragging_console && kbd_visible) {
		if (ts_read_raw(&rx, &ry) == 0 &&
		    ts_raw_to_screen(rx, ry, &sx, &sy)) {
			int dy = sy - drag_last_y;
			int delta_lines = dy / 8;

			if (delta_lines != 0) {
				drag_last_y += delta_lines * 8;
				/* Drag down = pull older lines down (scroll up) */
				sb_set_scroll(sb_scroll + delta_lines);
			}
		}
		return;
	}

	if (pen_was_down)
		return;

	pen_was_down = true;

	/* First touch when uncalibrated: trigger calibration on demand */
	if (!ts_cal.valid) {
		touch_calibrate();
		return;
	}

	/* First touch when keyboard is hidden: show it */
	if (!kbd_visible) {
		kbd_show();
		ignore_until_up = true;
		return;
	}

	/* Keyboard is visible: sample touch and route to console/toolbar/keys */
	if (ts_read_raw(&rx, &ry) != 0) {
		pen_was_down = false;
		return;
	}
	if (!ts_raw_to_screen(rx, ry, &sx, &sy))
		return;

	/* Touch in console area starts drag-scrolling */
	if (sy < CON_H_KBD) {
		dragging_console = true;
		drag_last_y = sy;
		return;
	}

	/* Touch on scroll toolbar */
	if (bar_handle_tap(sx, sy))
		return;

	/* Touch on keyboard keys */
	hit = kbd_hit_test(sx, sy);
	if (hit < 0)
		return;

	/* Typing snaps console back to live bottom */
	if (sb_scroll > 0 && osk_keys[hit].act != ACT_HIDE)
		sb_set_scroll(0);

	pressed_key = hit;
	fb = get_fb(&vid);
	if (fb && vid) {
		kbd_draw_key(fb, hit, true);
		video_sync(vid, true);
	}

	switch (osk_keys[hit].act) {
	case ACT_CHAR:
		kbd_fifo_push(osk_keys[hit].ch);
		if (kbd_layer == LAYER_UPPER) {
			kbd_layer = LAYER_LOWER;
			pressed_key = -1;
			kbd_redraw_all();
		}
		break;
	case ACT_BKSP:
		kbd_fifo_push('\b');
		break;
	case ACT_ENTER:
		kbd_fifo_push('\r');
		break;
	case ACT_SHIFT:
		kbd_layer = (kbd_layer == LAYER_UPPER) ?
			    LAYER_LOWER : LAYER_UPPER;
		pressed_key = -1;
		kbd_redraw_all();
		break;
	case ACT_SYM:
		kbd_layer = (kbd_layer == LAYER_SYM) ?
			    LAYER_LOWER : LAYER_SYM;
		pressed_key = -1;
		kbd_redraw_all();
		break;
	case ACT_HIDE:
		kbd_hide();
		ignore_until_up = true;
		break;
	}
}

static int touchkbd_tstc(struct stdio_dev *sdev)
{
	if (!kbd_fifo_empty())
		return 1;
	touchkbd_poll();
	return !kbd_fifo_empty();
}

static int touchkbd_getc(struct stdio_dev *sdev)
{
	while (kbd_fifo_empty()) {
		schedule();
		touchkbd_poll();
	}
	return kbd_fifo_pop();
}

int freebird_touch_init(void)
{
	struct stdio_dev sdev;

	ts_hw_init();

	memset(&sdev, 0, sizeof(sdev));
	strcpy(sdev.name, "touchkbd");
	sdev.flags = DEV_FLAGS_INPUT;
	sdev.tstc = touchkbd_tstc;
	sdev.getc = touchkbd_getc;

	return stdio_register(&sdev);
}

/* ---- 'touch' diagnostic & control command ---- */

static int do_touch(struct cmd_tbl *cmdtp, int flag, int argc,
		    char *const argv[])
{
	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "info")) {
		printf("ADC: ADCCON=0x%08x ADCTSC=0x%08x ADCDAT0=0x%08x ADCDAT1=0x%08x down=%d\n",
		       readl(ADCCON), readl(ADCTSC),
		       readl(ADCDAT0), readl(ADCDAT1), ts_is_down());
		if (ts_cal.valid) {
			printf("Calibration: valid (cx=%d cy=%d det=%d)\n",
			       ts_cal.cx, ts_cal.cy, ts_cal.det);
		} else {
			printf("Calibration: not calibrated\n");
		}
		printf("Keyboard: %s, Scrollback: %d lines (offset=%d)\n",
		       kbd_visible ? "visible" : "hidden", sb_count, sb_scroll);
		return 0;
	}

	if (!strcmp(argv[1], "cal"))
		return touch_calibrate() == 0 ? 0 : CMD_RET_FAILURE;

	if (!strcmp(argv[1], "kbd")) {
		if (argc < 3)
			return CMD_RET_USAGE;
		if (!strcmp(argv[2], "on")) {
			if (!ts_cal.valid)
				printf("Warning: not calibrated yet (run 'touch cal' or tap screen)\n");
			kbd_show();
			return 0;
		}
		if (!strcmp(argv[2], "off")) {
			kbd_hide();
			return 0;
		}
		return CMD_RET_USAGE;
	}

	if (!strcmp(argv[1], "scroll")) {
		if (argc < 3)
			return CMD_RET_USAGE;
		if (!strcmp(argv[2], "up")) {
			sb_set_scroll(sb_scroll + SB_PAGE_STEP);
			return 0;
		}
		if (!strcmp(argv[2], "down")) {
			sb_set_scroll(sb_scroll - SB_PAGE_STEP);
			return 0;
		}
		if (!strcmp(argv[2], "end")) {
			sb_set_scroll(0);
			return 0;
		}
		return CMD_RET_USAGE;
	}

	if (!strcmp(argv[1], "test")) {
		bool was_down = false;

		printf("Touch test: tap screen to see raw/cal coords (UART/USB key exits)\n");
		while (!other_console_key_pressed()) {
			schedule();
			if (ts_is_down()) {
				int rx, ry, sx, sy;

				if (ts_read_raw(&rx, &ry) == 0) {
					if (ts_raw_to_screen(rx, ry, &sx, &sy))
						printf("DOWN raw=(%4d,%4d) scr=(%3d,%3d)\n",
						       rx, ry, sx, sy);
					else
						printf("DOWN raw=(%4d,%4d)\n",
						       rx, ry);
				}
				was_down = true;
				mdelay(100);
			} else if (was_down) {
				printf("UP\n");
				was_down = false;
			}
			mdelay(20);
		}
		return 0;
	}

	return CMD_RET_USAGE;
}

U_BOOT_CMD(
	touch, 3, 0, do_touch,
	"S3C2412 touchscreen, on-screen keyboard and console scrollback",
	"info             - show ADC, calibration and scrollback status\n"
	"touch cal              - run 4-point touchscreen calibration\n"
	"touch test             - live raw/screen coordinate readout\n"
	"touch kbd on|off       - show or hide the on-screen keyboard\n"
	"touch scroll up|down|end - scroll console history"
);
