/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2026 Vladimir Goncharov
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

/*
 * uftspi - SPI controller on the MPSSE engine of the FTDI FT232H.
 *
 * The MPSSE command set is documented in FTDI Application Note AN_108,
 * "Command Processor for MPSSE and MCU Host Bus Emulation Modes".
 *
 * The driver exposes a spibus; SPI slave devices attach via device
 * hints, e.g.:
 *
 *	hint.spigen.0.at="spibus0"
 *	hint.spigen.0.cs=0
 *	hint.spigen.0.clock=1000000
 *	hint.spigen.0.mode=0
 *
 * MPSSE SPI pinout: ADBUS0 = SCK, ADBUS1 = MOSI, ADBUS2 = MISO.
 * Chip selects 0..4 map to ADBUS3..ADBUS7.
 *
 * Note: uftdi(4) also matches the FT232H and probes at the same priority.
 * When uftdi is loaded first it will claim the device; prevent that with
 * devmatch_blocklist="uftdi" in rc.conf or by kldloading uftspi first.
 */

#include <sys/stdint.h>
#include <sys/stddef.h>
#include <sys/param.h>
#include <sys/queue.h>
#include <sys/types.h>
#include <sys/systm.h>
#include <sys/kernel.h>
#include <sys/bus.h>
#include <sys/module.h>
#include <sys/lock.h>
#include <sys/mutex.h>
#include <sys/condvar.h>
#include <sys/sysctl.h>
#include <sys/sx.h>
#include <sys/unistd.h>
#include <sys/callout.h>
#include <sys/malloc.h>
#include <sys/priv.h>

#include <dev/usb/usb.h>
#include <dev/usb/usbdi.h>
#include <dev/usb/usbdi_util.h>
#include "usbdevs.h"

#define	USB_DEBUG_VAR uftspi_debug
#include <dev/usb/usb_debug.h>
#include <dev/usb/usb_process.h>
#include <dev/usb/usb_core.h>

#include <dev/spibus/spi.h>
#include <dev/spibus/spibusvar.h>
#include "spibus_if.h"

/* FTDI vendor requests (see AN_108 and the D2XX programming guide) */
#define	FTDI_SIO_RESET		0x00
#define	FTDI_SIO_SET_LATENCY	0x09
#define	FTDI_SIO_SET_BITMODE	0x0b

#define	FTDI_SIO_RESET_SIO	0x0000
#define	FTDI_SIO_RESET_PURGE_RX	0x0001
#define	FTDI_SIO_RESET_PURGE_TX	0x0002

/* FTDI_SIO_SET_BITMODE wValue: mode in the high byte, pin mask in the low */
#define	FTDI_BITMODE_RESET	0x0000
#define	FTDI_BITMODE_MPSSE	0x0200

/* MPSSE opcodes */
#define	MPSSE_TXF_RXR_BYTES_MSB	0x31	/* out on falling edge, in on rising */
#define	MPSSE_TXR_RXF_BYTES_MSB	0x34	/* out on rising edge, in on falling */
#define	MPSSE_SET_BITS_LOW	0x80	/* ADBUS: opcode, value, direction */
#define	MPSSE_LOOPBACK_OFF	0x85
#define	MPSSE_TCK_DIVISOR	0x86	/* opcode, div low, div high */
#define	MPSSE_SEND_IMMEDIATE	0x87
#define	MPSSE_DIS_DIV_5		0x8a	/* use the 60 MHz master clock */
#define	MPSSE_DIS_3_PHASE	0x8d
#define	MPSSE_DIS_ADAPTIVE	0x97
#define	MPSSE_BAD_COMMAND	0xfa	/* echoed on an invalid opcode */

/* ADBUS pin assignment in MPSSE SPI mode */
#define	UFTSPI_PIN_SCK		0x01
#define	UFTSPI_PIN_MOSI		0x02
#define	UFTSPI_PIN_MISO		0x04
#define	UFTSPI_PIN_CS(n)	(0x08 << (n))
#define	UFTSPI_NCS		5

#define	UFTSPI_MASTER_CLOCK	60000000
#define	UFTSPI_MAX_CLOCK	30000000
#define	UFTSPI_MIN_CLOCK	(UFTSPI_MASTER_CLOCK / (2 * 65536))
#define	UFTSPI_LATENCY_MS	1

/* Two modem-status bytes lead every bulk-in packet. */
#define	UFTSPI_ISTATUS_SIZE	2

/*
 * Payload bytes per MPSSE shift command.  Replies are read only after the
 * whole command block has been written, so a block must fit in the chip's
 * 1 KiB receive FIFO or the MPSSE engine stalls waiting for the host and
 * the bulk-out transfer never completes.
 */
#define	UFTSPI_MAX_CHUNK	768
#define	UFTSPI_OBUFSZ		(UFTSPI_MAX_CHUNK + 16)
#define	UFTSPI_IBUFSZ		2048

#define	UFTSPI_TIMEOUT_MS	1000

enum {
	UFTSPI_BULK_WR,
	UFTSPI_BULK_RD,
	UFTSPI_N_TRANSFER,
};

enum {
	UFTSPI_IO_IDLE,
	UFTSPI_IO_PENDING,
	UFTSPI_IO_DONE,
	UFTSPI_IO_ERROR,
};

struct uftspi_softc {
	device_t		sc_dev;
	device_t		sc_spibus;
	struct usb_device	*sc_udev;
	struct mtx		sc_mtx;
	struct cv		sc_cv;
	struct usb_xfer		*sc_xfer[UFTSPI_N_TRANSFER];
	uint16_t		sc_index;	/* FTDI channel, 1 = A */
	int			sc_dying;

	uint8_t			sc_obuf[UFTSPI_OBUFSZ];
	int			sc_olen;
	int			sc_ostate;

	uint8_t			*sc_ibuf;
	int			sc_iwant;
	int			sc_igot;
	int			sc_istate;

	uint8_t			sc_pinval;	/* ADBUS shadow value */
	uint8_t			sc_pindir;	/* ADBUS shadow direction */
	uint32_t		sc_cur_clock;
};

static SYSCTL_NODE(_hw_usb, OID_AUTO, uftspi, CTLFLAG_RW | CTLFLAG_MPSAFE, 0,
    "USB FTDI MPSSE SPI controller");

static int uftspi_default_clock = 10000000;
SYSCTL_INT(_hw_usb_uftspi, OID_AUTO, default_clock, CTLFLAG_RWTUN,
    &uftspi_default_clock, 0,
    "SPI clock in Hz for children that do not set the clock hint");

#ifdef USB_DEBUG
static int uftspi_debug = 0;
SYSCTL_INT(_hw_usb_uftspi, OID_AUTO, debug, CTLFLAG_RWTUN,
    &uftspi_debug, 0, "Debug level");
#endif

static device_probe_t uftspi_probe;
static device_attach_t uftspi_attach;
static device_detach_t uftspi_detach;

static usb_callback_t uftspi_write_callback;
static usb_callback_t uftspi_read_callback;

static const STRUCT_USB_HOST_ID uftspi_devs[] = {
	{USB_VPI(USB_VENDOR_FTDI, USB_PRODUCT_FTDI_232H, 0)},
};

static const struct usb_config uftspi_config[UFTSPI_N_TRANSFER] = {
	[UFTSPI_BULK_WR] = {
		.type = UE_BULK,
		.endpoint = UE_ADDR_ANY,
		.direction = UE_DIR_OUT,
		.bufsize = UFTSPI_OBUFSZ,
		.flags = {.pipe_bof = 1,},
		.callback = &uftspi_write_callback,
		.timeout = UFTSPI_TIMEOUT_MS,
	},
	[UFTSPI_BULK_RD] = {
		.type = UE_BULK,
		.endpoint = UE_ADDR_ANY,
		.direction = UE_DIR_IN,
		.bufsize = UFTSPI_IBUFSZ,
		.flags = {.pipe_bof = 1, .short_xfer_ok = 1,},
		.callback = &uftspi_read_callback,
		.timeout = UFTSPI_TIMEOUT_MS,
	},
};

static void
uftspi_write_callback(struct usb_xfer *xfer, usb_error_t error)
{
	struct uftspi_softc *sc = usbd_xfer_softc(xfer);
	struct usb_page_cache *pc;

	switch (USB_GET_STATE(xfer)) {
	case USB_ST_TRANSFERRED:
		sc->sc_ostate = UFTSPI_IO_DONE;
		cv_broadcast(&sc->sc_cv);
		break;
	case USB_ST_SETUP:
		if (sc->sc_ostate != UFTSPI_IO_PENDING)
			break;
		pc = usbd_xfer_get_frame(xfer, 0);
		usbd_copy_in(pc, 0, sc->sc_obuf, sc->sc_olen);
		usbd_xfer_set_frame_len(xfer, 0, sc->sc_olen);
		usbd_transfer_submit(xfer);
		break;
	default:
		DPRINTF("write error: %s\n", usbd_errstr(error));
		sc->sc_ostate = UFTSPI_IO_ERROR;
		cv_broadcast(&sc->sc_cv);
		if (error != USB_ERR_CANCELLED)
			usbd_xfer_set_stall(xfer);
		break;
	}
}

static void
uftspi_read_callback(struct usb_xfer *xfer, usb_error_t error)
{
	struct uftspi_softc *sc = usbd_xfer_softc(xfer);
	struct usb_page_cache *pc;
	int actlen, offset, pktlen, copylen;

	usbd_xfer_status(xfer, &actlen, NULL, NULL, NULL);

	switch (USB_GET_STATE(xfer)) {
	case USB_ST_TRANSFERRED:
		if (sc->sc_istate != UFTSPI_IO_PENDING)
			break;
		pc = usbd_xfer_get_frame(xfer, 0);
		offset = 0;
		/*
		 * Every max_packet_size packet starts with two modem
		 * status bytes which are not payload.
		 */
		while (actlen >= UFTSPI_ISTATUS_SIZE) {
			pktlen = min(actlen, xfer->max_packet_size) -
			    UFTSPI_ISTATUS_SIZE;
			copylen = min(pktlen, sc->sc_iwant - sc->sc_igot);
			if (copylen > 0) {
				usbd_copy_out(pc,
				    offset + UFTSPI_ISTATUS_SIZE,
				    sc->sc_ibuf + sc->sc_igot, copylen);
				sc->sc_igot += copylen;
			}
			offset += UFTSPI_ISTATUS_SIZE + pktlen;
			actlen -= UFTSPI_ISTATUS_SIZE + pktlen;
		}
		if (sc->sc_igot >= sc->sc_iwant) {
			sc->sc_istate = UFTSPI_IO_DONE;
			cv_broadcast(&sc->sc_cv);
			break;
		}
		/* FALLTHROUGH */
	case USB_ST_SETUP:
		usbd_xfer_set_frame_len(xfer, 0, usbd_xfer_max_len(xfer));
		usbd_transfer_submit(xfer);
		break;
	default:
		DPRINTF("read error: %s\n", usbd_errstr(error));
		sc->sc_istate = UFTSPI_IO_ERROR;
		cv_broadcast(&sc->sc_cv);
		if (error != USB_ERR_CANCELLED)
			usbd_xfer_set_stall(xfer);
		break;
	}
}

/*
 * Write sc_olen bytes from sc_obuf to the bulk-out endpoint.
 * Called with the softc mutex held.
 */
static int
uftspi_write_obuf(struct uftspi_softc *sc, int len)
{

	mtx_assert(&sc->sc_mtx, MA_OWNED);
	KASSERT(len <= UFTSPI_OBUFSZ, ("uftspi: obuf overflow"));

	if (sc->sc_dying)
		return (ENXIO);

	sc->sc_olen = len;
	sc->sc_ostate = UFTSPI_IO_PENDING;
	usbd_transfer_start(sc->sc_xfer[UFTSPI_BULK_WR]);
	while (sc->sc_ostate == UFTSPI_IO_PENDING && !sc->sc_dying)
		cv_wait(&sc->sc_cv, &sc->sc_mtx);
	usbd_transfer_stop(sc->sc_xfer[UFTSPI_BULK_WR]);

	return (sc->sc_ostate == UFTSPI_IO_DONE ? 0 : EIO);
}

/*
 * Read exactly 'want' payload bytes from the bulk-in endpoint into 'buf'.
 * Called with the softc mutex held.
 */
static int
uftspi_read(struct uftspi_softc *sc, uint8_t *buf, int want)
{

	mtx_assert(&sc->sc_mtx, MA_OWNED);

	if (sc->sc_dying)
		return (ENXIO);

	sc->sc_ibuf = buf;
	sc->sc_iwant = want;
	sc->sc_igot = 0;
	sc->sc_istate = UFTSPI_IO_PENDING;
	usbd_transfer_start(sc->sc_xfer[UFTSPI_BULK_RD]);
	while (sc->sc_istate == UFTSPI_IO_PENDING && !sc->sc_dying)
		cv_wait(&sc->sc_cv, &sc->sc_mtx);
	usbd_transfer_stop(sc->sc_xfer[UFTSPI_BULK_RD]);
	sc->sc_ibuf = NULL;

	return (sc->sc_istate == UFTSPI_IO_DONE ? 0 : EIO);
}

static usb_error_t
uftspi_ctrl_write(struct uftspi_softc *sc, uint8_t request, uint16_t value)
{
	struct usb_device_request req;

	req.bmRequestType = UT_WRITE_VENDOR_DEVICE;
	req.bRequest = request;
	USETW(req.wValue, value);
	USETW(req.wIndex, sc->sc_index);
	USETW(req.wLength, 0);

	return (usbd_do_request(sc->sc_udev, NULL, &req, NULL));
}

/* Update the ADBUS pins from the shadow value/direction. */
static int
uftspi_set_pins(struct uftspi_softc *sc)
{

	sc->sc_obuf[0] = MPSSE_SET_BITS_LOW;
	sc->sc_obuf[1] = sc->sc_pinval;
	sc->sc_obuf[2] = sc->sc_pindir;
	return (uftspi_write_obuf(sc, 3));
}

static int
uftspi_set_clock(struct uftspi_softc *sc, uint32_t hz)
{
	uint32_t div;

	if (hz == 0)
		return (EINVAL);
	if (hz > UFTSPI_MAX_CLOCK)
		hz = UFTSPI_MAX_CLOCK;
	if (hz < UFTSPI_MIN_CLOCK)
		hz = UFTSPI_MIN_CLOCK;

	/* SCK = 60MHz / (2 * (div + 1)), round down to not exceed 'hz' */
	div = howmany(UFTSPI_MASTER_CLOCK, 2 * hz) - 1;
	if (div > 0xffff)
		div = 0xffff;

	DPRINTF("clock %u Hz -> divisor %u (actual %u Hz)\n", hz, div,
	    UFTSPI_MASTER_CLOCK / (2 * (div + 1)));

	sc->sc_obuf[0] = MPSSE_TCK_DIVISOR;
	sc->sc_obuf[1] = div & 0xff;
	sc->sc_obuf[2] = (div >> 8) & 0xff;
	return (uftspi_write_obuf(sc, 3));
}

/*
 * Verify that the MPSSE engine responds: an invalid opcode must be
 * answered with "0xfa <opcode>".
 */
static int
uftspi_mpsse_sync(struct uftspi_softc *sc)
{
	uint8_t resp[2];
	int err;

	sc->sc_obuf[0] = 0xaa;	/* not a valid MPSSE opcode */
	sc->sc_obuf[1] = MPSSE_SEND_IMMEDIATE;
	err = uftspi_write_obuf(sc, 2);
	if (err != 0)
		return (err);
	err = uftspi_read(sc, resp, sizeof(resp));
	if (err != 0)
		return (err);
	if (resp[0] != MPSSE_BAD_COMMAND || resp[1] != 0xaa) {
		device_printf(sc->sc_dev,
		    "MPSSE sync failed: got %02x %02x\n", resp[0], resp[1]);
		return (ENXIO);
	}
	return (0);
}

static int
uftspi_mpsse_init(struct uftspi_softc *sc)
{
	int err;

	sc->sc_obuf[0] = MPSSE_DIS_DIV_5;
	sc->sc_obuf[1] = MPSSE_DIS_ADAPTIVE;
	sc->sc_obuf[2] = MPSSE_DIS_3_PHASE;
	sc->sc_obuf[3] = MPSSE_LOOPBACK_OFF;
	err = uftspi_write_obuf(sc, 4);
	if (err != 0)
		return (err);

	err = uftspi_mpsse_sync(sc);
	if (err != 0)
		return (err);

	sc->sc_cur_clock = uftspi_default_clock;
	err = uftspi_set_clock(sc, sc->sc_cur_clock);
	if (err != 0)
		return (err);

	/* SCK/MOSI low, CS0 deasserted (high); MISO is an input. */
	sc->sc_pinval = UFTSPI_PIN_CS(0);
	sc->sc_pindir = UFTSPI_PIN_SCK | UFTSPI_PIN_MOSI | UFTSPI_PIN_CS(0);
	return (uftspi_set_pins(sc));
}

static int
uftspi_cs_set(struct uftspi_softc *sc, uint32_t cs, bool cs_high, bool active)
{

	sc->sc_pindir |= UFTSPI_PIN_CS(cs);
	/* active-low idles high, active-high idles low */
	if (active == cs_high)
		sc->sc_pinval |= UFTSPI_PIN_CS(cs);
	else
		sc->sc_pinval &= ~UFTSPI_PIN_CS(cs);
	return (uftspi_set_pins(sc));
}

/*
 * Full-duplex shift of 'len' bytes, in UFTSPI_MAX_CHUNK pieces.
 * spibus guarantees the rx buffer mirrors the tx buffer.
 */
static int
uftspi_shift(struct uftspi_softc *sc, uint8_t opcode, const uint8_t *tx,
    uint8_t *rx, uint32_t len)
{
	uint32_t n;
	int err;

	while (len > 0) {
		n = MIN(len, UFTSPI_MAX_CHUNK);
		sc->sc_obuf[0] = opcode;
		sc->sc_obuf[1] = (n - 1) & 0xff;
		sc->sc_obuf[2] = ((n - 1) >> 8) & 0xff;
		memcpy(sc->sc_obuf + 3, tx, n);
		sc->sc_obuf[3 + n] = MPSSE_SEND_IMMEDIATE;
		err = uftspi_write_obuf(sc, n + 4);
		if (err != 0)
			return (err);
		err = uftspi_read(sc, rx, n);
		if (err != 0)
			return (err);
		tx += n;
		rx += n;
		len -= n;
	}
	return (0);
}

static int
uftspi_transfer(device_t dev, device_t child, struct spi_command *cmd)
{
	struct uftspi_softc *sc = device_get_softc(dev);
	uint32_t cs, mode, clock, cs_delay;
	uint8_t opcode;
	bool cs_high;
	int err;

	if ((cmd->flags & SPI_FLAG_NO_SLEEP) != 0)
		return (EOPNOTSUPP);

	spibus_get_cs(child, &cs);
	spibus_get_mode(child, &mode);
	spibus_get_clock(child, &clock);
	spibus_get_cs_delay(child, &cs_delay);

	cs_high = (cs & SPIBUS_CS_HIGH) != 0;
	cs &= ~SPIBUS_CS_HIGH;
	if (cs >= UFTSPI_NCS)
		return (EINVAL);
	if (mode > SPIBUS_MODE_CPOL_CPHA)
		return (EINVAL);
	if (clock == 0)
		clock = uftspi_default_clock;

	/*
	 * CPOL=0: clock idles low, data is shifted out on the falling
	 * edge and sampled on the rising edge.  CPOL=1: the opposite.
	 */
	if ((mode & SPIBUS_MODE_CPOL) == 0)
		opcode = MPSSE_TXF_RXR_BYTES_MSB;
	else
		opcode = MPSSE_TXR_RXF_BYTES_MSB;

	mtx_lock(&sc->sc_mtx);

	if (sc->sc_dying) {
		mtx_unlock(&sc->sc_mtx);
		return (ENXIO);
	}

	err = 0;
	if (clock != sc->sc_cur_clock) {
		err = uftspi_set_clock(sc, clock);
		if (err == 0)
			sc->sc_cur_clock = clock;
	}

	/* SCK idle level */
	if ((mode & SPIBUS_MODE_CPOL) != 0)
		sc->sc_pinval |= UFTSPI_PIN_SCK;
	else
		sc->sc_pinval &= ~UFTSPI_PIN_SCK;

	if (err == 0)
		err = uftspi_cs_set(sc, cs, cs_high, true);
	if (err == 0 && cs_delay > 0)
		DELAY(cs_delay);
	if (err == 0 && cmd->tx_cmd_sz > 0)
		err = uftspi_shift(sc, opcode, cmd->tx_cmd, cmd->rx_cmd,
		    cmd->tx_cmd_sz);
	if (err == 0 && cmd->tx_data_sz > 0)
		err = uftspi_shift(sc, opcode, cmd->tx_data, cmd->rx_data,
		    cmd->tx_data_sz);

	if (err != 0 || (cmd->flags & SPI_FLAG_KEEP_CS) == 0)
		(void)uftspi_cs_set(sc, cs, cs_high, false);

	mtx_unlock(&sc->sc_mtx);

	return (err);
}

static int
uftspi_probe(device_t dev)
{
	struct usb_attach_arg *uaa = device_get_ivars(dev);

	if (uaa->usb_mode != USB_MODE_HOST)
		return (ENXIO);
	if (uaa->info.bConfigIndex != 0)
		return (ENXIO);
	if (uaa->info.bIfaceIndex != 0)
		return (ENXIO);

	return (usbd_lookup_id_by_uaa(uftspi_devs, sizeof(uftspi_devs), uaa));
}

static int
uftspi_attach(device_t dev)
{
	struct uftspi_softc *sc = device_get_softc(dev);
	struct usb_attach_arg *uaa = device_get_ivars(dev);
	usb_error_t uerr;
	int err;

	sc->sc_dev = dev;
	sc->sc_udev = uaa->device;
	/* FTDI channel index: 1 = channel A */
	sc->sc_index = uaa->info.bIfaceIndex + 1;

	mtx_init(&sc->sc_mtx, "uftspi", NULL, MTX_DEF);
	cv_init(&sc->sc_cv, "uftspi");

	device_set_usb_desc(dev);

	uerr = usbd_transfer_setup(uaa->device, &uaa->info.bIfaceIndex,
	    sc->sc_xfer, uftspi_config, UFTSPI_N_TRANSFER, sc, &sc->sc_mtx);
	if (uerr != 0) {
		device_printf(dev, "usbd_transfer_setup failed: %s\n",
		    usbd_errstr(uerr));
		goto fail;
	}

	uerr = uftspi_ctrl_write(sc, FTDI_SIO_RESET, FTDI_SIO_RESET_SIO);
	if (uerr == 0)
		uerr = uftspi_ctrl_write(sc, FTDI_SIO_RESET,
		    FTDI_SIO_RESET_PURGE_RX);
	if (uerr == 0)
		uerr = uftspi_ctrl_write(sc, FTDI_SIO_RESET,
		    FTDI_SIO_RESET_PURGE_TX);
	if (uerr == 0)
		uerr = uftspi_ctrl_write(sc, FTDI_SIO_SET_LATENCY,
		    UFTSPI_LATENCY_MS);
	if (uerr == 0)
		uerr = uftspi_ctrl_write(sc, FTDI_SIO_SET_BITMODE,
		    FTDI_BITMODE_RESET);
	if (uerr == 0)
		uerr = uftspi_ctrl_write(sc, FTDI_SIO_SET_BITMODE,
		    FTDI_BITMODE_MPSSE);
	if (uerr != 0) {
		device_printf(dev, "FTDI setup failed: %s\n",
		    usbd_errstr(uerr));
		goto fail;
	}

	mtx_lock(&sc->sc_mtx);
	err = uftspi_mpsse_init(sc);
	mtx_unlock(&sc->sc_mtx);
	if (err != 0) {
		device_printf(dev, "MPSSE init failed: %d\n", err);
		goto fail;
	}

	sc->sc_spibus = device_add_child(dev, "spibus", DEVICE_UNIT_ANY);
	if (sc->sc_spibus == NULL) {
		device_printf(dev, "adding spibus child failed\n");
		goto fail;
	}
	bus_attach_children(dev);

	return (0);

fail:
	usbd_transfer_unsetup(sc->sc_xfer, UFTSPI_N_TRANSFER);
	cv_destroy(&sc->sc_cv);
	mtx_destroy(&sc->sc_mtx);
	return (ENXIO);
}

static int
uftspi_detach(device_t dev)
{
	struct uftspi_softc *sc = device_get_softc(dev);
	int err;

	err = bus_generic_detach(dev);
	if (err != 0)
		return (err);

	mtx_lock(&sc->sc_mtx);
	sc->sc_dying = 1;
	cv_broadcast(&sc->sc_cv);
	mtx_unlock(&sc->sc_mtx);

	usbd_transfer_unsetup(sc->sc_xfer, UFTSPI_N_TRANSFER);
	cv_destroy(&sc->sc_cv);
	mtx_destroy(&sc->sc_mtx);

	return (0);
}

static device_method_t uftspi_methods[] = {
	/* Device interface */
	DEVMETHOD(device_probe,		uftspi_probe),
	DEVMETHOD(device_attach,	uftspi_attach),
	DEVMETHOD(device_detach,	uftspi_detach),

	/* SPI interface */
	DEVMETHOD(spibus_transfer,	uftspi_transfer),

	DEVMETHOD_END
};

/* The driver name must be "spi" so that the spibus driver attaches to us. */
static driver_t uftspi_driver = {
	"spi",
	uftspi_methods,
	sizeof(struct uftspi_softc),
};

DRIVER_MODULE(uftspi, uhub, uftspi_driver, NULL, NULL);
MODULE_DEPEND(uftspi, usb, 1, 1, 1);
MODULE_DEPEND(uftspi, spibus, 1, 1, 1);
MODULE_VERSION(uftspi, 1);
USB_PNP_HOST_INFO(uftspi_devs);
