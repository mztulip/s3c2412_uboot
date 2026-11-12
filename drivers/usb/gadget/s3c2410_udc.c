// SPDX-License-Identifier: GPL-2.0+
/*
 * Samsung S3C2410 / S3C2412 USB Device Controller (UDC) Driver
 * (C) 2026 S3C2412 support
 */

#include <config.h>
#include <dm.h>
#include <malloc.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/list.h>
#include <linux/usb/ch9.h>
#include <linux/usb/gadget.h>
#include <asm/io.h>
#include <asm/byteorder.h>

#define S3C2410_UDC_FUNC_ADDR_REG	0x0140
#define S3C2410_UDC_PWR_REG		0x0144
#define S3C2410_UDC_EP_INT_REG		0x0148
#define S3C2410_UDC_USB_INT_REG		0x0158
#define S3C2410_UDC_EP_INT_EN_REG	0x015C
#define S3C2410_UDC_USB_INT_EN_REG	0x016C
#define S3C2410_UDC_FRAME_NUM1_REG	0x0170
#define S3C2410_UDC_FRAME_NUM2_REG	0x0174
#define S3C2410_UDC_INDEX_REG		0x0178

/* Indexed registers */
#define S3C2410_UDC_MAXP_REG		0x0180
#define S3C2410_UDC_EP0_CSR_REG		0x0184
#define S3C2410_UDC_IN_CSR1_REG		0x0184
#define S3C2410_UDC_IN_CSR2_REG		0x0188
#define S3C2410_UDC_OUT_CSR1_REG	0x0190
#define S3C2410_UDC_OUT_CSR2_REG	0x0194
#define S3C2410_UDC_OUT_FIFO_CNT1_REG	0x0198
#define S3C2410_UDC_OUT_FIFO_CNT2_REG	0x019C

/* FIFOs */
#define S3C2410_UDC_EP0_FIFO_REG	0x01C0

#define S3C2410_UDC_FUNCADDR_UPDATE	(1 << 7)

#define S3C2410_UDC_PWR_DEFAULT		0x00

#define S3C2410_UDC_INT_EP0		(1 << 0)
#define S3C2410_UDC_INT_EP1		(1 << 1)
#define S3C2410_UDC_INT_EP2		(1 << 2)
#define S3C2410_UDC_INT_EP3		(1 << 3)
#define S3C2410_UDC_INT_EP4		(1 << 4)

#define S3C2410_UDC_USBINT_RESET	(1 << 2)
#define S3C2410_UDC_USBINT_RESUME	(1 << 1)
#define S3C2410_UDC_USBINT_SUSPEND	(1 << 0)

#define S3C2410_UDC_INTE_EP0		(1 << 0)
#define S3C2410_UDC_USBINTE_RESET	(1 << 2)

#define S3C2410_UDC_EP0_CSR_OPKRDY	(1 << 0)
#define S3C2410_UDC_EP0_CSR_IPKRDY	(1 << 1)
#define S3C2410_UDC_EP0_CSR_SENTSTL	(1 << 2)
#define S3C2410_UDC_EP0_CSR_DE		(1 << 3)
#define S3C2410_UDC_EP0_CSR_SE		(1 << 4)
#define S3C2410_UDC_EP0_CSR_SENDSTL	(1 << 5)
#define S3C2410_UDC_EP0_CSR_SOPKTRDY	(1 << 6)
#define S3C2410_UDC_EP0_CSR_SSE		(1 << 7)

#define S3C2410_UDC_ICSR1_PKTRDY	(1 << 0)
#define S3C2410_UDC_ICSR1_UNDRUN	(1 << 2)
#define S3C2410_UDC_ICSR1_FFLUSH	(1 << 3)
#define S3C2410_UDC_ICSR1_SENDSTL	(1 << 4)
#define S3C2410_UDC_ICSR1_SENTSTL	(1 << 5)
#define S3C2410_UDC_ICSR1_CLRDT		(1 << 6)

#define S3C2410_UDC_ICSR2_DMAIEN	(1 << 4)
#define S3C2410_UDC_ICSR2_MODEIN	(1 << 5)
#define S3C2410_UDC_ICSR2_ISO		(1 << 6)
#define S3C2410_UDC_ICSR2_AUTOSET	(1 << 7)

#define S3C2410_UDC_OCSR1_PKTRDY	(1 << 0)
#define S3C2410_UDC_OCSR1_OVRRUN	(1 << 2)
#define S3C2410_UDC_OCSR1_DERROR	(1 << 3)
#define S3C2410_UDC_OCSR1_FFLUSH	(1 << 4)
#define S3C2410_UDC_OCSR1_SENDSTL	(1 << 5)
#define S3C2410_UDC_OCSR1_SENTSTL	(1 << 6)
#define S3C2410_UDC_OCSR1_CLRDT		(1 << 7)

#define S3C2410_UDC_OCSR2_DMAIEN	(1 << 5)
#define S3C2410_UDC_OCSR2_ISO		(1 << 6)
#define S3C2410_UDC_OCSR2_AUTOCLR	(1 << 7)

enum ep0_state {
	EP0_IDLE,
	EP0_IN_DATA_PHASE,
	EP0_OUT_DATA_PHASE,
};

struct s3c2410_udc;

struct s3c2410_ep {
	struct usb_ep ep;
	struct s3c2410_udc *dev;
	struct list_head queue;
	u8 num;
	u8 is_in;
	u16 fifo_size;
	u8 bEndpointAddress;
	u8 bmAttributes;
	int halted;
};

struct s3c2410_request {
	struct usb_request req;
	struct list_head queue;
	bool last_in_fifo;	/* IN: last packet written, host has not taken it */
};

struct s3c2410_udc {
	struct usb_gadget gadget;
	struct usb_gadget_driver *driver;
	void __iomem *regs;
	struct s3c2410_ep ep[5];
	int address;
	enum ep0_state ep0state;
	struct udevice *dev;
};

static struct s3c2410_udc *the_controller;

static inline u8 udc_read(struct s3c2410_udc *dev, u32 reg)
{
	return readb(dev->regs + reg);
}

static inline void udc_write(struct s3c2410_udc *dev, u8 val, u32 reg)
{
	writeb(val, dev->regs + reg);
}

static void s3c2410_udc_done(struct s3c2410_ep *ep, struct s3c2410_request *req, int status)
{
	list_del_init(&req->queue);

	if (req->req.status == -EINPROGRESS)
		req->req.status = status;

	if (req->req.complete)
		req->req.complete(&ep->ep, &req->req);
}

static void s3c2410_udc_nuke(struct s3c2410_ep *ep, int status)
{
	while (!list_empty(&ep->queue))
		s3c2410_udc_done(ep, list_entry(ep->queue.next,
						struct s3c2410_request, queue),
				 status);
}

static int s3c2410_udc_write_fifo(struct s3c2410_ep *ep, struct s3c2410_request *req)
{
	struct s3c2410_udc *dev = ep->dev;
	u32 count;
	int is_last = 0;
	u8 *buf;
	u32 fifo_reg = S3C2410_UDC_EP0_FIFO_REG + (ep->num * 4);

	count = req->req.length - req->req.actual;
	if (count > ep->fifo_size)
		count = ep->fifo_size;

	/*
	 * A full packet only ends the transfer when no ZLP was asked for
	 * (req.zero, set by composite when the reply is shorter than
	 * wLength). Otherwise the next call sends the ZLP; without it the
	 * host keeps sending IN tokens, e.g. for the 16-byte "Samsung"
	 * string descriptor with a 16-byte EP0.
	 */
	if (count < ep->fifo_size)
		is_last = 1;
	else
		is_last = req->req.actual + count == req->req.length &&
			  !req->req.zero;

	buf = req->req.buf + req->req.actual;
	for (u32 i = 0; i < count; i++)
		udc_write(dev, buf[i], fifo_reg);

	req->req.actual += count;

	if (ep->num == 0) {
		udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
		if (is_last) {
			udc_write(dev, S3C2410_UDC_EP0_CSR_IPKRDY | S3C2410_UDC_EP0_CSR_DE,
				  S3C2410_UDC_EP0_CSR_REG);
			dev->ep0state = EP0_IDLE;
		} else {
			udc_write(dev, S3C2410_UDC_EP0_CSR_IPKRDY, S3C2410_UDC_EP0_CSR_REG);
		}
	} else {
		udc_write(dev, ep->num, S3C2410_UDC_INDEX_REG);
		udc_write(dev, S3C2410_UDC_ICSR1_PKTRDY, S3C2410_UDC_IN_CSR1_REG);
		/*
		 * Complete only once the host has the packet (handle_ep sees
		 * IN_PKT_RDY clear). Completing here, from inside usb_ep_queue(),
		 * ran f_acm's tx_complete (tx_on = true) before __acm_tx set
		 * tx_on = false after the queue call, and the console hung in
		 * __acm_tx for good after the first echo with an idle FIFO.
		 */
		req->last_in_fifo = is_last;
		return is_last;
	}

	if (is_last)
		s3c2410_udc_done(ep, req, 0);

	return is_last;
}

static int s3c2410_udc_read_fifo(struct s3c2410_ep *ep, struct s3c2410_request *req)
{
	struct s3c2410_udc *dev = ep->dev;
	u32 count, fifo_count;
	int is_last = 0;
	u8 *buf;
	u32 fifo_reg = S3C2410_UDC_EP0_FIFO_REG + (ep->num * 4);

	/* With INDEX = 0 the OUT count registers hold the EP0 count too */
	udc_write(dev, ep->num, S3C2410_UDC_INDEX_REG);
	count = udc_read(dev, S3C2410_UDC_OUT_FIFO_CNT1_REG) |
		(udc_read(dev, S3C2410_UDC_OUT_FIFO_CNT2_REG) << 8);
	fifo_count = count;

	if (req->req.actual + count > req->req.length)
		count = req->req.length - req->req.actual;

	buf = req->req.buf + req->req.actual;
	for (u32 i = 0; i < count; i++)
		buf[i] = udc_read(dev, fifo_reg);

	req->req.actual += count;

	if (ep->num == 0) {
		udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
		if (fifo_count < ep->fifo_size || req->req.actual >= req->req.length) {
			is_last = 1;
			udc_write(dev, S3C2410_UDC_EP0_CSR_SOPKTRDY | S3C2410_UDC_EP0_CSR_DE,
				  S3C2410_UDC_EP0_CSR_REG);
			dev->ep0state = EP0_IDLE;
		} else {
			udc_write(dev, S3C2410_UDC_EP0_CSR_SOPKTRDY,
				  S3C2410_UDC_EP0_CSR_REG);
		}
	} else {
		udc_write(dev, ep->num, S3C2410_UDC_INDEX_REG);
		u8 csr = udc_read(dev, S3C2410_UDC_OUT_CSR1_REG);
		udc_write(dev, csr & ~S3C2410_UDC_OCSR1_PKTRDY, S3C2410_UDC_OUT_CSR1_REG);
		if (count < ep->fifo_size || req->req.actual >= req->req.length)
			is_last = 1;
	}

	if (is_last)
		s3c2410_udc_done(ep, req, 0);

	return is_last;
}

static void s3c2410_udc_handle_ep0(struct s3c2410_udc *dev)
{
	struct s3c2410_ep *ep = &dev->ep[0];
	struct s3c2410_request *req = NULL;
	struct usb_ctrlrequest crq;
	u8 ep0csr;

	if (!list_empty(&ep->queue))
		req = list_entry(ep->queue.next, struct s3c2410_request, queue);

	udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
	ep0csr = udc_read(dev, S3C2410_UDC_EP0_CSR_REG);

	/* Clear sent stall */
	if (ep0csr & S3C2410_UDC_EP0_CSR_SENTSTL) {
		udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
		udc_write(dev, 0, S3C2410_UDC_EP0_CSR_REG);
		dev->ep0state = EP0_IDLE;
		return;
	}

	/* Clear setup end: the host gave up on the current control transfer */
	if (ep0csr & S3C2410_UDC_EP0_CSR_SE) {
		udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
		udc_write(dev, S3C2410_UDC_EP0_CSR_SSE, S3C2410_UDC_EP0_CSR_REG);
		dev->ep0state = EP0_IDLE;
		s3c2410_udc_nuke(ep, -ECONNRESET);
		req = NULL;
	}

	if (ep0csr & S3C2410_UDC_EP0_CSR_OPKRDY) {
		/*
		 * The UDC has no SETUP flag: in the OUT data stage OPKRDY is a
		 * data packet. Never parse it as a SETUP, even if the gadget has
		 * not queued its request yet; the poll in the irq handler gets
		 * back here once it has.
		 */
		if (dev->ep0state == EP0_OUT_DATA_PHASE) {
			if (req)
				s3c2410_udc_read_fifo(ep, req);
			return;
		}

		/* New SETUP: nothing from an older control transfer survives */
		s3c2410_udc_nuke(ep, -ECONNRESET);
		req = NULL;

		/* Read 8-byte setup packet from EP0 FIFO */
		u8 *p = (u8 *)&crq;
		for (int i = 0; i < 8; i++)
			p[i] = udc_read(dev, S3C2410_UDC_EP0_FIFO_REG);

		/*
		 * DEBUG (FreeBird, no UART): log every SETUP packet to RAM so it
		 * can be dumped on the LCD with "md.b 0x30f00000 0x100".
		 * Word 0 = count, words 2.. = 8-byte packets (first 30 kept).
		 */
		{
			u32 *log = (u32 *)0x30F00000;
			u32 n = log[0];

			if (n < 30)
				memcpy(&log[2 + 2 * n], &crq, 8);
			log[0] = n + 1;
		}

		/* Standard requests */
		if (crq.bRequest == USB_REQ_SET_ADDRESS &&
		    crq.bRequestType == USB_RECIP_DEVICE) {
			u8 addr = crq.wValue & 0x7F;
			dev->address = addr;
			udc_write(dev, addr | S3C2410_UDC_FUNCADDR_UPDATE,
				  S3C2410_UDC_FUNC_ADDR_REG);
			udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
			udc_write(dev, S3C2410_UDC_EP0_CSR_SOPKTRDY | S3C2410_UDC_EP0_CSR_DE,
				  S3C2410_UDC_EP0_CSR_REG);
			dev->ep0state = EP0_IDLE;
			return;
		}

		if (crq.bRequestType & USB_DIR_IN)
			dev->ep0state = EP0_IN_DATA_PHASE;
		else
			dev->ep0state = crq.wLength ? EP0_OUT_DATA_PHASE : EP0_IDLE;

		udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
		if (crq.wLength)
			udc_write(dev, S3C2410_UDC_EP0_CSR_SOPKTRDY,
				  S3C2410_UDC_EP0_CSR_REG);

		int ret = -EOPNOTSUPP;

		if (dev->driver && dev->driver->setup)
			ret = dev->driver->setup(&dev->gadget, &crq);

		/*
		 * No data stage: ack (DATA_END) or stall only once the gadget
		 * has decided, like the vendor bootloader and Linux do.
		 */
		udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
		if (ret < 0) {
			udc_write(dev, (crq.wLength ? 0 : S3C2410_UDC_EP0_CSR_SOPKTRDY) |
				  S3C2410_UDC_EP0_CSR_SENDSTL, S3C2410_UDC_EP0_CSR_REG);
			dev->ep0state = EP0_IDLE;
			s3c2410_udc_nuke(ep, -EPIPE);
		} else if (!crq.wLength) {
			udc_write(dev, S3C2410_UDC_EP0_CSR_SOPKTRDY | S3C2410_UDC_EP0_CSR_DE,
				  S3C2410_UDC_EP0_CSR_REG);
		}
		return;
	}

	if (dev->ep0state == EP0_IN_DATA_PHASE) {
		if (!(ep0csr & S3C2410_UDC_EP0_CSR_IPKRDY) && req)
			s3c2410_udc_write_fifo(ep, req);
	}
}

static void s3c2410_udc_handle_ep(struct s3c2410_ep *ep)
{
	struct s3c2410_udc *dev = ep->dev;
	struct s3c2410_request *req = NULL;

	if (!list_empty(&ep->queue))
		req = list_entry(ep->queue.next, struct s3c2410_request, queue);

	udc_write(dev, ep->num, S3C2410_UDC_INDEX_REG);

	if (ep->is_in) {
		u8 csr = udc_read(dev, S3C2410_UDC_IN_CSR1_REG);
		if (csr & S3C2410_UDC_ICSR1_SENTSTL) {
			udc_write(dev, csr & ~S3C2410_UDC_ICSR1_SENTSTL,
				  S3C2410_UDC_IN_CSR1_REG);
			return;
		}
		if (csr & S3C2410_UDC_ICSR1_PKTRDY)
			return;
		if (req && req->last_in_fifo) {
			s3c2410_udc_done(ep, req, 0);
			req = list_empty(&ep->queue) ? NULL :
			      list_entry(ep->queue.next, struct s3c2410_request, queue);
		}
		if (req)
			s3c2410_udc_write_fifo(ep, req);
	} else {
		u8 csr = udc_read(dev, S3C2410_UDC_OUT_CSR1_REG);
		if (csr & S3C2410_UDC_OCSR1_SENTSTL) {
			udc_write(dev, csr & ~S3C2410_UDC_OCSR1_SENTSTL,
				  S3C2410_UDC_OUT_CSR1_REG);
			return;
		}
		if ((csr & S3C2410_UDC_OCSR1_PKTRDY) && req)
			s3c2410_udc_read_fifo(ep, req);
	}
}

static int s3c2410_udc_irq(struct s3c2410_udc *dev)
{
	u8 usb_status = udc_read(dev, S3C2410_UDC_USB_INT_REG);
	u8 ep_status = udc_read(dev, S3C2410_UDC_EP_INT_REG);
	u8 old_idx = udc_read(dev, S3C2410_UDC_INDEX_REG);

	if (usb_status)
		udc_write(dev, usb_status, S3C2410_UDC_USB_INT_REG);
	if (ep_status)
		udc_write(dev, ep_status, S3C2410_UDC_EP_INT_REG);

	if (usb_status & S3C2410_UDC_USBINT_RESET) {
		dev->gadget.speed = USB_SPEED_FULL;
		dev->address = 0;
		dev->ep0state = EP0_IDLE;
		s3c2410_udc_nuke(&dev->ep[0], -ESHUTDOWN);
		udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
		udc_write(dev, (dev->ep[0].fifo_size >> 3), S3C2410_UDC_MAXP_REG);
		if (dev->driver && dev->driver->reset)
			dev->driver->reset(&dev->gadget);
	}

	if (usb_status & S3C2410_UDC_USBINT_RESUME) {
		if (dev->driver && dev->driver->resume)
			dev->driver->resume(&dev->gadget);
	}

	if (usb_status & S3C2410_UDC_USBINT_SUSPEND) {
		if (dev->driver && dev->driver->suspend)
			dev->driver->suspend(&dev->gadget);
	}

	if (ep_status & S3C2410_UDC_INT_EP0) {
		s3c2410_udc_handle_ep0(dev);
	} else {
		/*
		 * Same as the bulk endpoints below: do not rely on the EP0
		 * interrupt bit. On hardware some control requests (e.g. CDC
		 * SET_CONTROL_LINE_STATE) were silently lost, leaving f_acm
		 * with DTR=0 so it never sent anything to the host.
		 */
		udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
		u8 ep0csr = udc_read(dev, S3C2410_UDC_EP0_CSR_REG);

		if ((ep0csr & (S3C2410_UDC_EP0_CSR_OPKRDY | S3C2410_UDC_EP0_CSR_SENTSTL |
			       S3C2410_UDC_EP0_CSR_SE)) ||
		    (dev->ep0state == EP0_IN_DATA_PHASE &&
		     !(ep0csr & S3C2410_UDC_EP0_CSR_IPKRDY) &&
		     !list_empty(&dev->ep[0].queue)))
			s3c2410_udc_handle_ep0(dev);
	}

	for (int i = 1; i <= 4; i++) {
		if (ep_status & (1 << i))
			s3c2410_udc_handle_ep(&dev->ep[i]);
	}

	for (int i = 1; i <= 4; i++) {
		udc_write(dev, i, S3C2410_UDC_INDEX_REG);
		if (!dev->ep[i].is_in) {
			if (udc_read(dev, S3C2410_UDC_OUT_CSR1_REG) & S3C2410_UDC_OCSR1_PKTRDY)
				s3c2410_udc_handle_ep(&dev->ep[i]);
		} else if (!list_empty(&dev->ep[i].queue) &&
			   !(udc_read(dev, S3C2410_UDC_IN_CSR1_REG) & S3C2410_UDC_ICSR1_PKTRDY)) {
			/*
			 * A request queued while the FIFO was busy only moves on
			 * the EP IN interrupt; if that bit is missed the queue
			 * stalls for good (seen on hardware with f_acm). Poll it
			 * like the OUT endpoints.
			 */
			s3c2410_udc_handle_ep(&dev->ep[i]);
		}
	}

	udc_write(dev, old_idx, S3C2410_UDC_INDEX_REG);
	return 0;
}

static struct usb_request *s3c2410_udc_alloc_request(struct usb_ep *_ep, gfp_t gfp_flags)
{
	struct s3c2410_request *req;

	req = calloc(1, sizeof(*req));
	if (!req)
		return NULL;

	INIT_LIST_HEAD(&req->queue);
	return &req->req;
}

static void s3c2410_udc_free_request(struct usb_ep *_ep, struct usb_request *_req)
{
	struct s3c2410_request *req = container_of(_req, struct s3c2410_request, req);
	free(req);
}

static int s3c2410_udc_ep_enable(struct usb_ep *_ep, const struct usb_endpoint_descriptor *desc)
{
	struct s3c2410_ep *ep = container_of(_ep, struct s3c2410_ep, ep);
	struct s3c2410_udc *dev = ep->dev;
	u8 old_idx;

	ep->is_in = (desc->bEndpointAddress & USB_DIR_IN) != 0;
	ep->bEndpointAddress = desc->bEndpointAddress;
	ep->bmAttributes = desc->bmAttributes;
	ep->ep.maxpacket = usb_endpoint_maxp(desc);

	old_idx = udc_read(dev, S3C2410_UDC_INDEX_REG);
	udc_write(dev, ep->num, S3C2410_UDC_INDEX_REG);
	udc_write(dev, (ep->ep.maxpacket >> 3), S3C2410_UDC_MAXP_REG);

	if (ep->is_in) {
		udc_write(dev, S3C2410_UDC_ICSR1_FFLUSH | S3C2410_UDC_ICSR1_CLRDT,
			  S3C2410_UDC_IN_CSR1_REG);
		udc_write(dev, S3C2410_UDC_ICSR2_MODEIN, S3C2410_UDC_IN_CSR2_REG);
	} else {
		/*
		 * The endpoint direction is IN_CSR2.MODE_IN, which comes out of
		 * a bus reset set (IN). Clear it or the UDC ignores OUT tokens
		 * (host sees -EIO on every bulk OUT). Same as Linux.
		 */
		udc_write(dev, S3C2410_UDC_ICSR1_CLRDT, S3C2410_UDC_IN_CSR1_REG);
		udc_write(dev, 0, S3C2410_UDC_IN_CSR2_REG);
		udc_write(dev, S3C2410_UDC_OCSR1_FFLUSH | S3C2410_UDC_OCSR1_CLRDT,
			  S3C2410_UDC_OUT_CSR1_REG);
		udc_write(dev, 0, S3C2410_UDC_OUT_CSR2_REG);
	}

	u8 ep_inte = udc_read(dev, S3C2410_UDC_EP_INT_EN_REG);
	udc_write(dev, ep_inte | (1 << ep->num), S3C2410_UDC_EP_INT_EN_REG);

	udc_write(dev, old_idx, S3C2410_UDC_INDEX_REG);
	return 0;
}

static int s3c2410_udc_ep_disable(struct usb_ep *_ep)
{
	struct s3c2410_ep *ep = container_of(_ep, struct s3c2410_ep, ep);
	struct s3c2410_udc *dev = ep->dev;
	struct s3c2410_request *req;
	u8 old_idx;

	while (!list_empty(&ep->queue)) {
		req = list_entry(ep->queue.next, struct s3c2410_request, queue);
		s3c2410_udc_done(ep, req, -ESHUTDOWN);
	}

	old_idx = udc_read(dev, S3C2410_UDC_INDEX_REG);
	udc_write(dev, ep->num, S3C2410_UDC_INDEX_REG);
	if (ep->is_in)
		udc_write(dev, S3C2410_UDC_ICSR1_FFLUSH, S3C2410_UDC_IN_CSR1_REG);
	else
		udc_write(dev, S3C2410_UDC_OCSR1_FFLUSH, S3C2410_UDC_OUT_CSR1_REG);

	u8 ep_inte = udc_read(dev, S3C2410_UDC_EP_INT_EN_REG);
	udc_write(dev, ep_inte & ~(1 << ep->num), S3C2410_UDC_EP_INT_EN_REG);

	udc_write(dev, old_idx, S3C2410_UDC_INDEX_REG);
	return 0;
}

static int s3c2410_udc_queue(struct usb_ep *_ep, struct usb_request *_req, gfp_t gfp_flags)
{
	struct s3c2410_ep *ep = container_of(_ep, struct s3c2410_ep, ep);
	struct s3c2410_request *req = container_of(_req, struct s3c2410_request, req);
	struct s3c2410_udc *dev = ep->dev;
	int was_empty = list_empty(&ep->queue);

	req->req.actual = 0;
	req->req.status = -EINPROGRESS;
	req->last_in_fifo = false;

	/*
	 * No data stage (SET_CONFIGURATION, SET_CONTROL_LINE_STATE, ...):
	 * the gadget queues a zero-length request and the status stage is
	 * acked by handle_ep0 when setup() returns. Complete it right away.
	 * Left on the queue it was the next SETUP's "request", and since
	 * composite reuses one ep0 request, re-queueing it corrupted the list.
	 */
	if (ep->num == 0 && dev->ep0state == EP0_IDLE) {
		s3c2410_udc_done(ep, req, 0);
		return 0;
	}

	list_add_tail(&req->queue, &ep->queue);

	if (ep->num == 0) {
		if (dev->ep0state == EP0_IN_DATA_PHASE) {
			udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
			u8 ep0csr = udc_read(dev, S3C2410_UDC_EP0_CSR_REG);
			if (!(ep0csr & S3C2410_UDC_EP0_CSR_IPKRDY))
				s3c2410_udc_write_fifo(ep, req);
		}
	} else if (was_empty) {
		s3c2410_udc_handle_ep(ep);
	}

	return 0;
}

static int s3c2410_udc_dequeue(struct usb_ep *_ep, struct usb_request *_req)
{
	struct s3c2410_ep *ep = container_of(_ep, struct s3c2410_ep, ep);
	struct s3c2410_request *req;

	list_for_each_entry(req, &ep->queue, queue) {
		if (&req->req == _req) {
			s3c2410_udc_done(ep, req, -ECONNRESET);
			return 0;
		}
	}
	return -EINVAL;
}

static int s3c2410_udc_set_halt(struct usb_ep *_ep, int value)
{
	struct s3c2410_ep *ep = container_of(_ep, struct s3c2410_ep, ep);
	struct s3c2410_udc *dev = ep->dev;
	u8 old_idx;

	if (ep->num == 0) {
		udc_write(dev, 0, S3C2410_UDC_INDEX_REG);
		udc_write(dev, S3C2410_UDC_EP0_CSR_SENDSTL, S3C2410_UDC_EP0_CSR_REG);
		return 0;
	}

	old_idx = udc_read(dev, S3C2410_UDC_INDEX_REG);
	udc_write(dev, ep->num, S3C2410_UDC_INDEX_REG);
	if (ep->is_in) {
		u8 csr = udc_read(dev, S3C2410_UDC_IN_CSR1_REG);
		if (value)
			csr |= S3C2410_UDC_ICSR1_SENDSTL;
		else
			csr &= ~S3C2410_UDC_ICSR1_SENDSTL;
		udc_write(dev, csr, S3C2410_UDC_IN_CSR1_REG);
	} else {
		u8 csr = udc_read(dev, S3C2410_UDC_OUT_CSR1_REG);
		if (value)
			csr |= S3C2410_UDC_OCSR1_SENDSTL;
		else
			csr &= ~S3C2410_UDC_OCSR1_SENDSTL;
		udc_write(dev, csr, S3C2410_UDC_OUT_CSR1_REG);
	}
	udc_write(dev, old_idx, S3C2410_UDC_INDEX_REG);
	ep->halted = value ? 1 : 0;
	return 0;
}

static const struct usb_ep_ops s3c2410_ep_ops = {
	.enable		= s3c2410_udc_ep_enable,
	.disable	= s3c2410_udc_ep_disable,
	.alloc_request	= s3c2410_udc_alloc_request,
	.free_request	= s3c2410_udc_free_request,
	.queue		= s3c2410_udc_queue,
	.dequeue	= s3c2410_udc_dequeue,
	.set_halt	= s3c2410_udc_set_halt,
};

static int s3c2410_udc_start(struct usb_gadget *g, struct usb_gadget_driver *driver)
{
	struct s3c2410_udc *dev = container_of(g, struct s3c2410_udc, gadget);

	dev->driver = driver;

	memset((void *)0x30F00000, 0, 256);	/* DEBUG: SETUP log, see handle_ep0 */

	udc_write(dev, 0, S3C2410_UDC_PWR_REG);
	udc_write(dev, 0, S3C2410_UDC_FUNC_ADDR_REG);

	udc_write(dev, S3C2410_UDC_USBINTE_RESET, S3C2410_UDC_USB_INT_EN_REG);
	udc_write(dev, S3C2410_UDC_INTE_EP0, S3C2410_UDC_EP_INT_EN_REG);

	return 0;
}

static int s3c2410_udc_stop(struct usb_gadget *g)
{
	struct s3c2410_udc *dev = container_of(g, struct s3c2410_udc, gadget);

	udc_write(dev, 0, S3C2410_UDC_USB_INT_EN_REG);
	udc_write(dev, 0, S3C2410_UDC_EP_INT_EN_REG);

	dev->driver = NULL;
	return 0;
}

static int s3c2410_udc_get_frame(struct usb_gadget *g)
{
	struct s3c2410_udc *dev = container_of(g, struct s3c2410_udc, gadget);

	return udc_read(dev, S3C2410_UDC_FRAME_NUM1_REG) |
		(udc_read(dev, S3C2410_UDC_FRAME_NUM2_REG) << 8);
}

/* Board hook: D+ pull-up (on this board GPC7, see board/samsung/s3c2412/power.c). The gadget core calls pullup(1) after the gadget driver is
 * bound and pullup(0) when it is unregistered, so the host sees a disconnect/connect and enumerates the device cleanly. */
__weak void s3c2410_udc_board_pullup(int on)
{
}

static int s3c2410_udc_pullup(struct usb_gadget *g, int is_on)
{
	s3c2410_udc_board_pullup(is_on);
	return 0;
}

static const struct usb_gadget_ops s3c2410_ops = {
	.get_frame	= s3c2410_udc_get_frame,
	.pullup		= s3c2410_udc_pullup,
	.udc_start	= s3c2410_udc_start,
	.udc_stop	= s3c2410_udc_stop,
};

static const char *const ep_names[] = {
	"ep0", "ep1-bulk", "ep2-bulk", "ep3-bulk", "ep4-bulk",
};

static int s3c2410_udc_init(struct s3c2410_udc *udc, struct udevice *dev)
{
	int i;

	udc->gadget.ops = &s3c2410_ops;
	udc->gadget.ep0 = &udc->ep[0].ep;
	udc->gadget.name = "s3c2410_udc";
	udc->gadget.speed = USB_SPEED_FULL;
	udc->gadget.is_dualspeed = 0;

	INIT_LIST_HEAD(&udc->gadget.ep_list);

	for (i = 0; i < 5; i++) {
		struct s3c2410_ep *ep = &udc->ep[i];

		ep->dev = udc;
		ep->num = i;
		ep->ep.name = ep_names[i];
		ep->ep.ops = &s3c2410_ep_ops;
		INIT_LIST_HEAD(&ep->queue);

		if (i == 0) {
			ep->fifo_size = 16;
			ep->ep.maxpacket = 16;
			ep->ep.caps.type_control = 1;
			ep->ep.caps.dir_in = 1;
			ep->ep.caps.dir_out = 1;
		} else {
			ep->fifo_size = 64;
			ep->ep.maxpacket = 64;
			ep->ep.caps.type_bulk = 1;
			ep->ep.caps.type_int = 1;
			ep->ep.caps.dir_in = 1;
			ep->ep.caps.dir_out = 1;
			list_add_tail(&ep->ep.ep_list, &udc->gadget.ep_list);
		}
	}

	the_controller = udc;

	return usb_add_gadget_udc((struct device *)dev, &udc->gadget);
}

#if CONFIG_IS_ENABLED(DM_USB_GADGET)
static int s3c2410_udc_probe(struct udevice *dev)
{
	struct s3c2410_udc *udc = dev_get_priv(dev);

	udc->dev = dev;
	udc->regs = dev_remap_addr(dev);
	if (!udc->regs)
		udc->regs = (void __iomem *)dev_read_addr(dev);
	if (!udc->regs || (uintptr_t)udc->regs == FDT_ADDR_T_NONE)
		udc->regs = (void __iomem *)0x52000000;

	return s3c2410_udc_init(udc, dev);
}

static int s3c2410_udc_remove(struct udevice *dev)
{
	struct s3c2410_udc *udc = dev_get_priv(dev);

	usb_del_gadget_udc(&udc->gadget);
	return 0;
}

static int s3c2410_udc_handle_interrupts_dm(struct udevice *dev)
{
	struct s3c2410_udc *udc = dev_get_priv(dev);

	return s3c2410_udc_irq(udc);
}

static const struct usb_gadget_generic_ops s3c2410_udc_gadget_ops = {
	.handle_interrupts = s3c2410_udc_handle_interrupts_dm,
};

static const struct udevice_id s3c2410_udc_ids[] = {
	{ .compatible = "samsung,s3c2412-udc" },
	{ .compatible = "samsung,s3c2410-udc" },
	{ }
};

U_BOOT_DRIVER(s3c2410_udc) = {
	.name = "s3c2410_udc",
	.id = UCLASS_USB_GADGET_GENERIC,
	.of_match = s3c2410_udc_ids,
	.ops = &s3c2410_udc_gadget_ops,
	.probe = s3c2410_udc_probe,
	.remove = s3c2410_udc_remove,
	.priv_auto = sizeof(struct s3c2410_udc),
};
#else
static struct s3c2410_udc controller_instance;

int usb_gadget_register_driver(struct usb_gadget_driver *driver)
{
	struct s3c2410_udc *udc = &controller_instance;

	if (!udc->regs) {
		udc->regs = (void __iomem *)0x52000000;
		s3c2410_udc_init(udc, NULL);
	}

	return usb_gadget_probe_driver(driver);
}

int dm_usb_gadget_handle_interrupts(struct udevice *dev)
{
	if (the_controller)
		return s3c2410_udc_irq(the_controller);
	return 0;
}
#endif
