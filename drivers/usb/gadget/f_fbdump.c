// SPDX-License-Identifier: GPL-2.0+
/*
 * FreeBird dump function: one vendor-specific interface with a single bulk
 * IN endpoint, next to the CDC ACM console. It streams a RAM region to a
 * libusb host (the console stays on ACM, so commands still go through it):
 *
 *   host:  nand read.raw 0x30200000 <off> <pages>
 *          fbdump 0x30200000 0x2100000 <index>
 *   bulk IN: header (32 B) | data (<length> B) | md5 of data (16 B)
 *
 * Header, little endian: u32 magic 'FBDP', u32 version (1), u32 index,
 * u32 length, u32 source address, 3 x u32 reserved (0).
 */

#include <command.h>
#include <errno.h>
#include <g_dnl.h>
#include <malloc.h>
#include <string.h>
#include <time.h>
#include <u-boot/md5.h>
#include <watchdog.h>
#include <linux/delay.h>

#include <linux/usb/ch9.h>
#include <linux/usb/gadget.h>
#include <linux/usb/composite.h>

#define FBDUMP_MAGIC		0x50444246	/* 'F' 'B' 'D' 'P' */
#define FBDUMP_VERSION		1
#define FBDUMP_HDR_SIZE		32
#define FBDUMP_MD5_SIZE		16
#define FBDUMP_IDLE_MS		10000		/* abort when nothing moves for this long */

struct f_fbdump {
	struct usb_function usb_function;
	struct usb_ep *ep_in;
	struct udevice *udc;
	int intf_id;
	bool connected;
};

static struct f_fbdump *fbdump_fn;

static struct usb_interface_descriptor fbdump_intf_desc = {
	.bLength =		USB_DT_INTERFACE_SIZE,
	.bDescriptorType =	USB_DT_INTERFACE,
	.bNumEndpoints =	1,
	.bInterfaceClass =	USB_CLASS_VENDOR_SPEC,
};

static struct usb_endpoint_descriptor fbdump_fs_in_desc = {
	.bLength =		USB_DT_ENDPOINT_SIZE,
	.bDescriptorType =	USB_DT_ENDPOINT,
	.bEndpointAddress =	USB_DIR_IN,
	.bmAttributes =		USB_ENDPOINT_XFER_BULK,
};

static struct usb_descriptor_header *fbdump_fs_function[] = {
	(struct usb_descriptor_header *)&fbdump_intf_desc,
	(struct usb_descriptor_header *)&fbdump_fs_in_desc,
	NULL,
};

static int fbdump_bind(struct usb_configuration *c, struct usb_function *f)
{
	struct f_fbdump *fb = container_of(f, struct f_fbdump, usb_function);
	struct usb_ep *ep;
	int id;

	id = usb_interface_id(c, f);
	if (id < 0)
		return id;

	fbdump_intf_desc.bInterfaceNumber = id;
	fb->intf_id = id;

	ep = usb_ep_autoconfig(c->cdev->gadget, &fbdump_fs_in_desc);
	if (!ep)
		return -ENODEV;

	fb->ep_in = ep;
	ep->driver_data = c->cdev;	/* claim */

	return 0;
}

static void fbdump_unbind(struct usb_configuration *c, struct usb_function *f)
{
	struct f_fbdump *fb = container_of(f, struct f_fbdump, usb_function);

	if (fbdump_fn == fb)
		fbdump_fn = NULL;
	free(fb);
}

static int fbdump_set_alt(struct usb_function *f, unsigned int intf, unsigned int alt)
{
	struct f_fbdump *fb = container_of(f, struct f_fbdump, usb_function);

	if (intf != fb->intf_id)
		return -EINVAL;

	usb_ep_disable(fb->ep_in);
	usb_ep_enable(fb->ep_in, &fbdump_fs_in_desc);
	fb->connected = true;

	return 0;
}

static void fbdump_disable(struct usb_function *f)
{
	struct f_fbdump *fb = container_of(f, struct f_fbdump, usb_function);

	fb->connected = false;
	usb_ep_disable(fb->ep_in);
}

/* Called from f_acm.c while the ACM function is added to the configuration */
int fbdump_add(struct usb_configuration *c)
{
	struct f_fbdump *fb;
	int ret;

	fb = calloc(1, sizeof(*fb));
	if (!fb)
		return -ENOMEM;

	fb->usb_function.name = "f_fbdump";
	fb->usb_function.bind = fbdump_bind;
	fb->usb_function.unbind = fbdump_unbind;
	fb->usb_function.set_alt = fbdump_set_alt;
	fb->usb_function.disable = fbdump_disable;
	fb->usb_function.descriptors = fbdump_fs_function;

	ret = udc_device_get_by_index(0, &fb->udc);
	if (ret)
		goto err;

	ret = usb_add_function(c, &fb->usb_function);
	if (ret)
		goto err;

	fbdump_fn = fb;
	return 0;

err:
	free(fb);
	return ret;
}

struct fbdump_xfer {
	int done;
	int status;
};

static void fbdump_complete(struct usb_ep *ep, struct usb_request *req)
{
	struct fbdump_xfer *x = req->context;

	if (req->status && !x->status)
		x->status = req->status;
	x->done++;
}

/* Queue header + data + md5 and wait until the host has read all of it. */
static int fbdump_send(const void *data, u32 len, u32 index)
{
	struct f_fbdump *fb = fbdump_fn;
	struct usb_request *req[3] = { NULL, NULL, NULL };
	struct fbdump_xfer x = { 0, 0 };
	u32 hdr[FBDUMP_HDR_SIZE / 4] = { FBDUMP_MAGIC, FBDUMP_VERSION, index, len,
					 (u32)(uintptr_t)data };
	u8 md5[FBDUMP_MD5_SIZE];
	void *buf[3] = { hdr, (void *)data, md5 };
	u32 size[3] = { FBDUMP_HDR_SIZE, len, FBDUMP_MD5_SIZE };
	u32 last_progress = 0, progress;
	ulong t0;
	int i, ret = 0, queued = 0;

	if (!fb || !fb->connected)
		return -ENOTCONN;

	md5_wd(data, len, md5, 0x10000);

	for (i = 0; i < 3; i++) {
		req[i] = usb_ep_alloc_request(fb->ep_in, 0);
		if (!req[i]) {
			ret = -ENOMEM;
			goto out;
		}
		req[i]->buf = buf[i];
		req[i]->length = size[i];
		req[i]->complete = fbdump_complete;
		req[i]->context = &x;
	}

	for (i = 0; i < 3; i++) {
		ret = usb_ep_queue(fb->ep_in, req[i], 0);
		if (ret)
			goto out;
		queued++;
	}

	t0 = get_timer(0);
	while (x.done < 3) {
		dm_usb_gadget_handle_interrupts(fb->udc);
		schedule();

		progress = req[0]->actual + req[1]->actual + req[2]->actual;
		if (progress != last_progress) {
			last_progress = progress;
			t0 = get_timer(0);
		}

		if (ctrlc()) {
			ret = -ECANCELED;
			break;
		}
		if (get_timer(t0) > FBDUMP_IDLE_MS) {
			ret = -ETIMEDOUT;
			break;
		}
		if (!fb->connected) {
			ret = -ENOTCONN;
			break;
		}
	}

	if (x.done < 3)
		for (i = 0; i < queued; i++)
			usb_ep_dequeue(fb->ep_in, req[i]);

	if (!ret && x.status)
		ret = x.status;
out:
	for (i = 0; i < 3; i++)
		if (req[i])
			usb_ep_free_request(fb->ep_in, req[i]);

	return ret;
}

static int do_fbdump(struct cmd_tbl *cmdtp, int flag, int argc, char *const argv[])
{
	ulong addr, len, index = 0;
	int ret;

	if (argc < 3 || argc > 4)
		return CMD_RET_USAGE;

	addr = hextoul(argv[1], NULL);
	len = hextoul(argv[2], NULL);
	if (argc == 4)
		index = hextoul(argv[3], NULL);

	ret = fbdump_send((void *)addr, len, index);
	if (ret) {
		printf("fbdump: failed (%d)\n", ret);
		return CMD_RET_FAILURE;
	}

	printf("fbdump: chunk %lu, %lu bytes sent\n", index, len);
	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(fbdump, 4, 0, do_fbdump,
	   "stream a RAM region to the host over the vendor bulk IN endpoint",
	   "<addr> <len> [index]\n"
	   "    sends header(32) + data + md5(16) on the extra USB interface\n"
	   "    (libusb on the host reads endpoint 0x84)");
