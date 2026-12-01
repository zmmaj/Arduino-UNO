#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <str_error.h>
#include <fibril.h>
#include <fibril_synch.h>
#include <macros.h>

#include <ddf/driver.h>
#include <ddf/log.h>
#include <io/chardev_srv.h>

#include <usb/debug.h>
#include <usb/classes/classes.h>
#include <usb/dev/device.h>
#include <usb/dev/driver.h>
#include <usb/dev/pipes.h>
#include <usb/request.h>
#include <usb/descriptor.h>
#include <usb/dev/request.h>

#include "cyclic_buffer.h"

#define NAME "usbch340"

/*
ARDUINO UNO
WCH i kineski klonovi koriste nekoliko različitih Product ID-jeva 
(npr. 0x7523 za CH340, 0x5523 za CH341, 0x7522 za CH340K/E):
*/

static const char srbin_verzija[] = "SRBINOS_VER:1.0.0";
const char *__attribute__((used)) srbin_verzija_ptr = srbin_verzija;

#define CH340_EP_BULK_IN   1
#define CH340_EP_BULK_OUT  2

/* Specijalne komande za programiranje Arduina iz SrBinOS-a */
#define CH340_CMD_BOOTLOADER_MODE  1  /* 115200 baud + DTR reset puls */
#define CH340_CMD_NORMAL_MODE      2  /* Povratak na 9600 baud */

static errno_t ch340_ctrl_out(usb_pipe_t *ctrl_pipe, uint8_t req,
    uint16_t val, uint16_t idx);

typedef struct usbch340 {
	usb_device_t *usb_dev;
	ddf_fun_t *fun;
	chardev_srvs_t cds;

	usb_pipe_t *bulk_in;
	usb_pipe_t *bulk_out;

	cyclic_buffer_t input_buffer;
	fibril_mutex_t mutex;
	fibril_condvar_t input_available;

	unsigned client_connections;
	bool removed;
	fid_t polling_fibril;
} usbch340_t;

static inline usbch340_t *usb_to_ch340(usb_device_t *usb_dev)
{
	return usb_device_data_get(usb_dev);
}

static inline usbch340_t *fun_to_ch340(ddf_fun_t *fun)
{
	return usb_to_ch340(usb_device_get(ddf_fun_get_dev(fun)));
}

static inline usbch340_t *srv_to_ch340(chardev_srv_t *srv)
{
	return (usbch340_t *)srv->srvs->sarg;
}

static errno_t ch340_set_baud_and_reset(usbch340_t *ch, bool bootloader)
{
	usb_pipe_t *ctrl = usb_device_get_default_pipe(ch->usb_dev);
	errno_t rc;

		if (bootloader) {
		/* Tacna Linux ch341 inicijalizacija za 115200 baud (0.16% odstupanje) */
		rc = ch340_ctrl_out(ctrl, 0x9A, 0x1312, 0xCC03);
		if (rc != EOK) return rc;
		ch340_ctrl_out(ctrl, 0x9A, 0x0F2C, 0x0008);
		ch340_ctrl_out(ctrl, 0x9A, 0x2518, 0x00C3);
		/* Reset UART RX/TX FIFO bafera na CH340 */
		ch340_ctrl_out(ctrl, 0x9A, 0x2727, 0x0000);

		/* Spusti DTR/RTS pa podigni posle 50ms -> resetuje ATmega328P u bootloader */
		ch340_ctrl_out(ctrl, 0xA4, 0xFFFF, 0x0000);
		fibril_usleep(50000);
		ch340_ctrl_out(ctrl, 0xA4, 0xFF9F, 0x0000);
		fibril_usleep(120000);
	} else {
		/* Povratak na 9600 baud za normalan rad (0xB202) */
		rc = ch340_ctrl_out(ctrl, 0x9A, 0x1312, 0xB202);
		if (rc != EOK) return rc;
		ch340_ctrl_out(ctrl, 0x9A, 0x0F2C, 0x0008);
		ch340_ctrl_out(ctrl, 0x9A, 0x2518, 0x00C3);
	}

	/* Ocisti stare bajtove iz prijemnog bafera */
	fibril_mutex_lock(&ch->mutex);
	buf_clear(&ch->input_buffer);
	fibril_mutex_unlock(&ch->mutex);

	return EOK;
}

static void ch340_default_handler(chardev_srv_t *srv, ipc_call_t *call)
{
	usbch340_t *ch = srv_to_ch340(srv);
	sysarg_t cmd = ipc_get_arg1(call);

	if (cmd == CH340_CMD_BOOTLOADER_MODE) {
		errno_t rc = ch340_set_baud_and_reset(ch, true);
		async_answer_0(call, rc);
		return;
	} else if (cmd == CH340_CMD_NORMAL_MODE) {
		errno_t rc = ch340_set_baud_and_reset(ch, false);
		async_answer_0(call, rc);
		return;
	}

	async_answer_0(call, ENOTSUP);
}


/* Slanje kontrolne komande CH340 čipu (OUT -> bmRequestType = 0x40) */
static errno_t ch340_ctrl_out(usb_pipe_t *ctrl_pipe, uint8_t req,
    uint16_t val, uint16_t idx)
{
	usb_device_request_setup_packet_t setup = {
		.request_type = 0x40, /* Host-to-Device | Vendor | Device */
		.request = req,
		.value = uint16_host2usb(val),
		.index = uint16_host2usb(idx),
		.length = 0
	};

	return usb_pipe_control_write(ctrl_pipe, &setup, sizeof(setup), NULL, 0);
}

/* Čitanje kontrolnog odgovora sa CH340 čipa (IN -> bmRequestType = 0xC0) */
static errno_t ch340_ctrl_in(usb_pipe_t *ctrl_pipe, uint8_t req,
    uint16_t val, uint16_t idx, void *buf, size_t len)
{
	usb_device_request_setup_packet_t setup = {
		.request_type = 0xC0, /* Device-to-Host | Vendor | Device */
		.request = req,
		.value = uint16_host2usb(val),
		.index = uint16_host2usb(idx),
		.length = uint16_host2usb(len)
	};

	size_t act_size = 0;
	return usb_pipe_control_read(ctrl_pipe, &setup, sizeof(setup), buf, len, &act_size);
}




/* Tolerantna inicijalizacija za sve originale i kineske klonove CH340/HL-340 */
static errno_t ch340_hw_init(usb_device_t *usb_dev)
{
	usb_pipe_t *ctrl = usb_device_get_default_pipe(usb_dev);
	uint8_t buf[2] = { 0, 0 };
	errno_t rc;

	/* 0. Aktiviranje USB konfiguracije (obavezno po USB standardu) */
	const usb_standard_configuration_descriptor_t *config_desc =
	    usb_device_descriptors(usb_dev)->full_config;
	if (!config_desc)
		return EINVAL;

	rc = usb_request_set_configuration(ctrl, config_desc->configuration_number);
	if (rc != EOK)
		return rc;

	/* 1. Opcione komande - sumnjivi klonovi cesto vracaju ESTALL, sto ignorisemo */
	if (ch340_ctrl_in(ctrl, 0x5F, 0x0000, 0x0000, buf, sizeof(buf)) == EOK) {
		usb_log_info("CH340 revizija: 0x%02x 0x%02x", buf[0], buf[1]);
	} else {
		usb_log_info("CH340: Klon bez verzije (preskacem 0x5F).");
	}

	/* Neki klonovi odbijaju 0xA1 ako su vec inicijalizovani po resetu */
	rc = ch340_ctrl_out(ctrl, 0xA1, 0x0000, 0x0000);
	if (rc != EOK && rc != ESTALL)
		return rc;

	/* 2. Obavezno: Podesavanje 9600 baud (8N1) */
	rc = ch340_ctrl_out(ctrl, 0x9A, 0x1312, 0xB202);
	if (rc != EOK) {
		usb_log_error("CH340: Neuspelo podesavanje baud rate-a: %s", str_error(rc));
		return rc;
	}

	/* Opcioni preskaler registar (neki klonovi ga nemaju) */
	ch340_ctrl_out(ctrl, 0x9A, 0x0F2C, 0x0008);

	/* Opcioni status linije */
	ch340_ctrl_in(ctrl, 0x95, 0x2518, 0x0000, buf, sizeof(buf));

	/* 3. Obavezno: Format 8N1 */
	rc = ch340_ctrl_out(ctrl, 0x9A, 0x2518, 0x00C3);
	if (rc != EOK) {
		usb_log_error("CH340: Neuspelo podesavanje 8N1: %s", str_error(rc));
		return rc;
	}

	/* 4. Obavezno: DTR i RTS signali (resetuje Arduino) */
	rc = ch340_ctrl_out(ctrl, 0xA4, 0xFF9F, 0x0000);
	if (rc != EOK) {
		usb_log_error("CH340: Neuspelo aktiviranje DTR/RTS: %s", str_error(rc));
		return rc;
	}

	return EOK;
}



/* Pozadinska nit koja čita podatke koje Arduino šalje preko USB-a */
static errno_t ch340_polling_fibril(void *arg)
{
	usbch340_t *ch = (usbch340_t *)arg;
	uint8_t buf[64];
	size_t act_size;

	while (true) {
		fibril_mutex_lock(&ch->mutex);
		if (ch->removed) {
			fibril_mutex_unlock(&ch->mutex);
			break;
		}
		fibril_mutex_unlock(&ch->mutex);

		act_size = 0;
		errno_t rc = usb_pipe_read(ch->bulk_in, buf, sizeof(buf), &act_size);
		if (rc != EOK) {
			fibril_usleep(20000);
			continue;
		}

		if (act_size > 0) {
			printf("usbch340: primljeno %zu bajtova sa Arduina!\n", act_size);
			fibril_mutex_lock(&ch->mutex);
			for (size_t i = 0; i < act_size; i++) {
				if (!buf_push_back(&ch->input_buffer, buf[i])) {
					break;
				}
			}
			fibril_condvar_broadcast(&ch->input_available);
			fibril_mutex_unlock(&ch->mutex);
		}
	}

	return EOK;
}


static errno_t ch340_open(chardev_srvs_t *srvs, chardev_srv_t *srv)
{
	usbch340_t *ch = srv_to_ch340(srv);
	errno_t rc = EOK;

	fibril_mutex_lock(&ch->mutex);
	if (ch->removed) {
		rc = ENXIO;
	} else {
		ch->client_connections++;
	}
	fibril_mutex_unlock(&ch->mutex);

	return rc;
}

static errno_t ch340_close(chardev_srv_t *srv)
{
	usbch340_t *ch = srv_to_ch340(srv);

	fibril_mutex_lock(&ch->mutex);
	assert(ch->client_connections > 0);
	if (--ch->client_connections == 0)
		buf_clear(&ch->input_buffer);
	fibril_mutex_unlock(&ch->mutex);

	return EOK;
}

static errno_t ch340_read(chardev_srv_t *srv, void *buf, size_t count,
    size_t *nread, chardev_flags_t flags)
{
	(void) flags;
	usbch340_t *ch = srv_to_ch340(srv);
	char *bp = (char *)buf;
	size_t pos = 0;

	if (count == 0) {
		*nread = 0;
		return EOK;
	}

	fibril_mutex_lock(&ch->mutex);
	while (!buf_is_empty(&ch->input_buffer) && pos < count) {
		bp[pos++] = (char)buf_pop_front(&ch->input_buffer);
	}
	fibril_mutex_unlock(&ch->mutex);

	*nread = pos;
	return EOK;
}



static errno_t ch340_write(chardev_srv_t *srv, const void *buf, size_t count,
    size_t *nwritten)
{
	usbch340_t *ch = srv_to_ch340(srv);

	fibril_mutex_lock(&ch->mutex);
	if (ch->removed) {
		fibril_mutex_unlock(&ch->mutex);
		return ENXIO;
	}
	fibril_mutex_unlock(&ch->mutex);

	const uint8_t *ptr = (const uint8_t *)buf;

	/* Escape komanda iz SrBinOS aplikacije za bootloader reset (115200) ili normalan rad (9600) */
	if (count == 4 && *(ptr + 0) == 0xFF && *(ptr + 1) == 0xFE && *(ptr + 2) == 0x01) {
		if (*(ptr + 3) == CH340_CMD_BOOTLOADER_MODE) {
			errno_t rc = ch340_set_baud_and_reset(ch, true);
			*nwritten = 4;
			return rc;
		} else if (*(ptr + 3) == CH340_CMD_NORMAL_MODE) {
			errno_t rc = ch340_set_baud_and_reset(ch, false);
			*nwritten = 4;
			return rc;
		}
	}

	size_t total_sent = 0;

	/* Za STK500 pakete (133 bajta) saljemo u blokovima od 32B, a za tekst saljemo 1 po 1 bajt sa 5ms pauze (EEPROM upis traje 3.3ms/bajt) */
	size_t max_chunk = (count == 133) ? 32 : 1;
	unsigned int delay_us = (count == 133) ? 3000 : 5000;

	while (total_sent < count) {
		size_t chunk = count - total_sent;
		if (chunk > max_chunk)
			chunk = max_chunk;

		errno_t rc = usb_pipe_write(ch->bulk_out, ptr + total_sent, chunk);
		if (rc != EOK) {
			usb_log_error("CH340: Greska pri slanju (%zu/%zu bajtova): %s",
			    total_sent, count, str_error(rc));
			if (total_sent > 0)
				break;
			return rc;
		}
		total_sent += chunk;

		if (total_sent < count)
			fibril_usleep(delay_us);
	}

	*nwritten = total_sent;
	return EOK;
}



static chardev_ops_t ch340_chardev_ops = {
	.open = ch340_open,
	.close = ch340_close,
	.read = ch340_read,
	.write = ch340_write,
	.def_handler = ch340_default_handler
};

static void ch340_char_conn(ipc_call_t *icall, void *arg)
{
	usbch340_t *ch = fun_to_ch340((ddf_fun_t *)arg);
	chardev_conn(icall, &ch->cds);
}

static const usb_endpoint_description_t bulk_in_ep = {
	.transfer_type = USB_TRANSFER_BULK,
	.direction = USB_DIRECTION_IN,
	.interface_class = USB_CLASS_VENDOR_SPECIFIC,
	.interface_subclass = -1,
	.interface_protocol = -1,
	.flags = 0
};

static const usb_endpoint_description_t bulk_out_ep = {
	.transfer_type = USB_TRANSFER_BULK,
	.direction = USB_DIRECTION_OUT,
	.interface_class = USB_CLASS_VENDOR_SPECIFIC,
	.interface_subclass = -1,
	.interface_protocol = -1,
	.flags = 0
};



static const usb_endpoint_description_t *ch340_endpoints[] = {
	[CH340_EP_BULK_IN] = &bulk_in_ep,
	[CH340_EP_BULK_OUT] = &bulk_out_ep,
	NULL
};

static errno_t device_add(usb_device_t *dev)
{
	errno_t rc;
	usb_log_info("Pronadjen Arduino CH340 uredjaj: '%s'", usb_device_get_name(dev));

	usbch340_t *ch = usb_device_data_alloc(dev, sizeof(usbch340_t));
	if (!ch)
		return ENOMEM;

	ch->usb_dev = dev;
	fibril_mutex_initialize(&ch->mutex);
	fibril_condvar_initialize(&ch->input_available);
	buf_clear(&ch->input_buffer);

	/* 1. Prvo aktiviramo konfiguraciju i inicijalizujemo CH340 cip */
	rc = ch340_hw_init(dev);
	if (rc != EOK) {
		usb_log_error("CH340: Neuspela hardverska inicijalizacija: %s", str_error(rc));
		return rc;
	}

	/* 2. Zatim mapiramo Bulk IN i Bulk OUT endpoint-e */
	usb_endpoint_mapping_t *ep_in = usb_device_get_mapped_ep_desc(dev, &bulk_in_ep);
	usb_endpoint_mapping_t *ep_out = usb_device_get_mapped_ep_desc(dev, &bulk_out_ep);

	if (!ep_in || !ep_in->present || !ep_out || !ep_out->present) {
		usb_log_error("CH340: Nedostaju Bulk IN/OUT endpointi.");
		return ENOENT;
	}

	ch->bulk_in = &ep_in->pipe;
	ch->bulk_out = &ep_out->pipe;

usb_log_info("CH340 endpointi uspesno mapirani!");

	/* 3. Kreiramo DDF funkciju i registrujemo serijski karakter uredjaj */
	ddf_fun_t *fun = usb_device_ddf_fun_create(dev, fun_exposed, "a");
	if (!fun)
		return ENOMEM;

	ch->fun = fun;
	ddf_fun_set_conn_handler(fun, ch340_char_conn);

	chardev_srvs_init(&ch->cds);
	ch->cds.ops = &ch340_chardev_ops;
	ch->cds.sarg = ch;

	rc = ddf_fun_bind(fun);
	if (rc != EOK) {
		ddf_fun_destroy(fun);
		return rc;
	}

	rc = ddf_fun_add_to_category(fun, "serial");
	if (rc != EOK) {
		ddf_fun_unbind(fun);
		ddf_fun_destroy(fun);
		return rc;
	}

	/* 4. Pokrecemo pozadinsku nit za citanje podataka sa Arduina */
	ch->polling_fibril = fibril_create(ch340_polling_fibril, ch);
	if (!ch->polling_fibril) {
		ddf_fun_unbind(fun);
		ddf_fun_destroy(fun);
		return ENOMEM;
	}
	fibril_add_ready(ch->polling_fibril);

	usb_log_info("Arduino CH340 uspesno inicijalizovan i spreman na 9600 baud!");
	return EOK;
}


static errno_t device_remove(usb_device_t *dev)
{
	usbch340_t *ch = usb_to_ch340(dev);

	fibril_mutex_lock(&ch->mutex);
	ch->removed = true;
	fibril_condvar_broadcast(&ch->input_available);
	fibril_mutex_unlock(&ch->mutex);

	errno_t rc = ddf_fun_unbind(ch->fun);
	if (rc != EOK)
		return rc;

	ddf_fun_destroy(ch->fun);
	return EOK;
}

static errno_t function_online(ddf_fun_t *fun)
{
	return ddf_fun_online(fun);
}

static errno_t function_offline(ddf_fun_t *fun)
{
	return ddf_fun_offline(fun);
}

static const usb_driver_ops_t ch340_driver_ops = {
	.device_add = device_add,
	.device_remove = device_remove,
	.device_gone = device_remove,
	.function_online = function_online,
	.function_offline = function_offline
};

static const usb_driver_t ch340_driver = {
	.name = NAME,
	.ops = &ch340_driver_ops,
	.endpoints = &ch340_endpoints[1]
};

int main(int argc, char *argv[])
{
	if (argc > 100) {
		printf("%s\n", srbin_verzija);
	}
	printf(NAME ": SrBinOS USB-CH340 (Arduino) drajver.\n");
	log_init(NAME);
	return usb_driver_main(&ch340_driver);
}
