/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2019 Ganbold Tsagaankhuu <ganbold@freebsd.org>
 * Copyright (c) 2022 Søren Schmidt <sos@FreeBSD.org>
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
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR ``AS IS'' AND ANY EXPRESS OR
 * IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT
 * NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/bus.h>
#include <sys/kernel.h>
#include <sys/lock.h>
#include <sys/module.h>
#include <sys/mutex.h>
#include <sys/resource.h>
#include <sys/rman.h>
#include <sys/sysctl.h>
#include <sys/taskqueue.h>

#include <machine/bus.h>
#include <machine/resource.h>

#include <dev/fdt/fdt_common.h>
#include <dev/ofw/ofw_bus.h>
#include <dev/ofw/ofw_bus_subr.h>

#include <dev/ofw/ofw_subr.h>
#include <dev/clk/clk.h>
#include <dev/clk/clk_fixed.h>
#include <dev/ofw/openfirm.h>
#include <dev/syscon/syscon.h>
#include <dev/phy/phy.h>

#include <dev/mmc/bridge.h>
#include <dev/mmc/mmcbrvar.h>
#include <dev/mmc/mmcreg.h>

#include <dev/sdhci/sdhci.h>
#include <dev/sdhci/sdhci_fdt.h>

#include "mmcbr_if.h"
#include "sdhci_if.h"

#include "opt_mmccam.h"

#include "clkdev_if.h"
#include "syscon_if.h"

#define	SDHCI_FDT_RK3399	1
#define	SDHCI_FDT_RK3568	2

#define	RK3399_GRF_EMMCCORE_CON0		0xf000
#define	 RK3399_CORECFG_BASECLKFREQ		0xff00
#define	 RK3399_CORECFG_TIMEOUTCLKUNIT		(1 << 7)
#define	 RK3399_CORECFG_TUNINGCOUNT		0x3f
#define	RK3399_GRF_EMMCCORE_CON11		0xf02c
#define	 RK3399_CORECFG_CLOCKMULTIPLIER		0xff

/* DWC MSHC vendor area 1: its offset is in the P_VENDOR_AREA1 register */
#define	RK3568_EMMC_P_VENDOR_AREA1		0x00e8
#define	 VENDOR_AREA1_MASK			0x0fff
#define	RK3568_EMMC_HOST_CTRL3			0x0008	/* in vendor area 1 */
#define	 HOST_CTRL3_CMD_CONFLICT_CHECK		0x00000001
#define	 HOST_CTRL3_INTCLK_GATE_DIS		0x00000010
#define	RK3568_EMMC_ATCTRL			0x0040	/* in vendor area 1 */

#define	RK3568_EMMC_DLL_CTRL			0x0800
#define	 DLL_CTRL_START				0x00000001
#define	 DLL_CTRL_SRST				0x00000002
#define	 DLL_CTRL_START_POINT_DEFAULT		0x00050000
#define	 DLL_CTRL_INCREMENT_DEFAULT		0x00000200
#define	 DLL_CTRL_BYPASS			0x01000000

#define	RK3568_EMMC_DLL_RXCLK			0x0804
#define	 DLL_RXCLK_DELAY_ENABLE			0x08000000
#define	 DLL_RXCLK_NO_INV			0x20000000
#define	 DLL_RXCLK_ORI_GATE			0x80000000

#define	RK3568_EMMC_DLL_TXCLK			0x0808
#define	 DLL_TXCLK_DELAY_ENABLE			0x08000000
#define	 DLL_TXCLK_TAPNUM_DEFAULT		0x00000010
#define	 DLL_TXCLK_TAPNUM_FROM_SW		0x01000000

#define	RK3568_EMMC_DLL_STRBIN			0x080c
#define	 DLL_STRBIN_DELAY_ENABLE		0x08000000
#define	 DLL_STRBIN_TAPNUM_DEFAULT		0x00000004
#define	 DLL_STRBIN_TAPNUM_FROM_SW		0x01000000
#define	 DLL_STRBIN_DELAY_NUM_SEL		0x04000000
#define	 DLL_STRBIN_DELAY_NUM_DEFAULT		0x00160000

#define	RK3568_EMMC_DLL_CMDOUT			0x0810

#define	RK3568_EMMC_DLL_STATUS0			0x0840
#define	 DLL_STATUS0_DLL_LOCK			0x00000100
#define	 DLL_STATUS0_DLL_TIMEOUT		0x00000200

/*
 * cclk_emmc sources on RK3566/RK3568 (parents of cclk_emmc_sel), fastest
 * first. The SDHCI clock divider does not work on this controller: the card
 * clock is cclk_emmc itself, so the requested rate is rounded down to one of
 * these and the mux is switched to it.
 */
static const struct {
	int		freq;
	const char	*name;
} rk3568_emmc_clks[] = {
	{ 200000000, "clk_gpll_div_200m" },
	{ 150000000, "clk_gpll_div_150m" },
	{ 100000000, "clk_cpll_div_100m" },
	{  50000000, "clk_cpll_div_50m" },
	{  24000000, "xin24m" },
	{    375000, "clk_osc0_div_375k" },
};

#define	LOWEST_SET_BIT(mask)	((((mask) - 1) & (mask)) ^ (mask))
#define	SHIFTIN(x, mask)	((x) * LOWEST_SET_BIT(mask))

static struct ofw_compat_data compat_data[] = {
	{ "rockchip,rk3399-sdhci-5.1",	SDHCI_FDT_RK3399 },
	{ "rockchip,rk3568-dwcmshc",	SDHCI_FDT_RK3568 },
	{ NULL, 0 }
};

static int
sdhci_fdt_rockchip_probe(device_t dev)
{
	if (!ofw_bus_status_okay(dev))
		return (ENXIO);

	switch (ofw_bus_search_compatible(dev, compat_data)->ocd_data) {
	case SDHCI_FDT_RK3399:
		device_set_desc(dev, "Rockchip RK3399 fdt SDHCI controller");
		break;
	case SDHCI_FDT_RK3568:
		device_set_desc(dev, "Rockchip RK3568 fdt SDHCI controller");
		break;
	default:
		return (ENXIO);
	}

	return (BUS_PROBE_DEFAULT);
}

static int
sdhci_init_rk3399(device_t dev)
{
	struct sdhci_fdt_softc *sc = device_get_softc(dev);
	uint64_t freq;
	uint32_t mask, val;
	int error;

	error = clk_get_freq(sc->clk_xin, &freq);
	if (error != 0) {
		device_printf(dev, "cannot get xin clock frequency\n");
		return (ENXIO);
	}

	/* Disable clock multiplier */
	mask = RK3399_CORECFG_CLOCKMULTIPLIER;
	val = 0;
	SYSCON_WRITE_4(sc->syscon, RK3399_GRF_EMMCCORE_CON11, (mask << 16) | val);

	/* Set base clock frequency */
	mask = RK3399_CORECFG_BASECLKFREQ;
	val = SHIFTIN((freq + (1000000 / 2)) / 1000000,
	    RK3399_CORECFG_BASECLKFREQ);
	SYSCON_WRITE_4(sc->syscon, RK3399_GRF_EMMCCORE_CON0, (mask << 16) | val);

	return (0);
}

/*
 * Point cclk_emmc_sel at the fastest source not above `clock'. Returns the
 * card clock that results, or 0 if the mux could not be switched.
 */
static int
rk3568_emmc_set_rate(device_t dev, clk_t core, int clock)
{
	clk_t sel, src;
	u_int i;
	int err;

	for (i = 0; i < nitems(rk3568_emmc_clks) - 1; i++)
		if (rk3568_emmc_clks[i].freq <= clock)
			break;
	if (clk_get_parent(core, &sel) != 0) {
		device_printf(dev, "no parent of the core clock\n");
		return (0);
	}
	err = clk_get_by_name(dev, rk3568_emmc_clks[i].name, &src);
	if (err == 0) {
		err = clk_set_parent_by_clk(sel, src);
		clk_release(src);
	}
	clk_release(sel);
	if (err != 0) {
		device_printf(dev, "cannot switch the core clock to %s: %d\n",
		    rk3568_emmc_clks[i].name, err);
		return (0);
	}
	return (rk3568_emmc_clks[i].freq);
}

/*
 * The SDHCI divider is not functional here (the card clock comes from the
 * CRU), so keep it at 0 like Linux does: only the enable bits stay.
 */
static void
rk3568_emmc_clear_divider(struct sdhci_slot *slot, struct resource *res)
{
	uint16_t clk;

	clk = bus_read_2(res, SDHCI_CLOCK_CONTROL);
	if ((clk & ~(uint16_t)0x003f) == 0)
		return;
	bus_write_2(res, SDHCI_CLOCK_CONTROL, clk & 0x003f & ~SDHCI_CLOCK_CARD_EN);
	bus_write_2(res, SDHCI_CLOCK_CONTROL, clk & 0x003f);
}

static int
sdhci_fdt_rockchip_set_clock(device_t dev, struct sdhci_slot *slot, int clock)
{
	struct sdhci_fdt_softc *sc = device_get_softc(dev);
	int32_t val;
	int i;

	if (ofw_bus_search_compatible(dev, compat_data)->ocd_data ==
	    SDHCI_FDT_RK3568) {
		/* Rockchip only supports 375 kHz for the identification mode */
		if (clock != 0 && clock <= 400000)
			clock = 375000;

		if (clock) {
			struct resource *res = sc->mem_res[slot->num];
			bus_size_t area1;
			uint32_t ctrl3;

			int actual = rk3568_emmc_set_rate(dev, sc->clk_core,
			    clock);
			if (actual != 0)
				clock = actual;

			/*
			 * Disable the command conflict check and the internal
			 * clock gate (as Linux sdhci-of-dwcmshc does on every
			 * clock change); with the check on, the card does not
			 * get past CMD3 in the identification mode.
			 */
			area1 = bus_read_2(res, RK3568_EMMC_P_VENDOR_AREA1) &
			    VENDOR_AREA1_MASK;
			ctrl3 = bus_read_4(res, area1 + RK3568_EMMC_HOST_CTRL3);
			ctrl3 &= ~HOST_CTRL3_CMD_CONFLICT_CHECK;
			ctrl3 |= HOST_CTRL3_INTCLK_GATE_DIS;
			bus_write_4(res, area1 + RK3568_EMMC_HOST_CTRL3, ctrl3);

			if (clock <= 52000000) {
				/*
				 * DLL off, sample and drive clocks reset. The
				 * bypass and start bits are needed if the DLL
				 * is not locked (it may be left locked by the
				 * boot loader). RXCLK must not be inverted in
				 * the identification mode.
				 */
				bus_write_4(res, RK3568_EMMC_DLL_CTRL,
				    DLL_CTRL_BYPASS | DLL_CTRL_START);
				bus_write_4(res, RK3568_EMMC_DLL_RXCLK,
				    DLL_RXCLK_ORI_GATE);
				bus_write_4(res, RK3568_EMMC_DLL_TXCLK, 0x0);
				bus_write_4(res, RK3568_EMMC_DLL_CMDOUT, 0x0);
				bus_write_4(res, RK3568_EMMC_DLL_STRBIN,
				    DLL_RXCLK_DELAY_ENABLE |
				    DLL_STRBIN_DELAY_NUM_SEL |
				    DLL_STRBIN_DELAY_NUM_DEFAULT);
				/*
				 * No tuned sampling clock below HS200 (the boot
				 * loader may leave it selected).
				 */
				bus_write_2(res, SDHCI_HOST_CONTROL2,
				    bus_read_2(res, SDHCI_HOST_CONTROL2) &
				    ~(SDHCI_CTRL2_EXEC_TUNING |
				    SDHCI_CTRL2_SAMPLING_CLOCK));
				clock = sdhci_fdt_set_clock(dev, slot, clock);
				rk3568_emmc_clear_divider(slot, res);
				return (clock);
			}

			/* Reset the DLL */
			bus_write_4(sc->mem_res[slot->num],
			    RK3568_EMMC_DLL_CTRL, DLL_CTRL_SRST);
			DELAY(1);
			bus_write_4(sc->mem_res[slot->num],
			    RK3568_EMMC_DLL_CTRL, 0);
			bus_write_4(sc->mem_res[slot->num],
			    RK3568_EMMC_DLL_RXCLK,
			    DLL_RXCLK_DELAY_ENABLE | DLL_RXCLK_NO_INV);
			bus_write_4(sc->mem_res[slot->num],
			    RK3568_EMMC_DLL_CTRL, DLL_CTRL_START_POINT_DEFAULT |
			    DLL_CTRL_INCREMENT_DEFAULT | DLL_CTRL_START);
			for (i = 0; i < 500; i++) {
				val = bus_read_4(sc->mem_res[slot->num],
				    RK3568_EMMC_DLL_STATUS0);
				if (val & DLL_STATUS0_DLL_LOCK &&
				    !(val & DLL_STATUS0_DLL_TIMEOUT))
					break;
				DELAY(1000);
			}
			bus_write_4(sc->mem_res[slot->num],
			    area1 + RK3568_EMMC_ATCTRL,
			    (0x1 << 16 | 0x3 << 17 | 0x3 << 19));
			bus_write_4(sc->mem_res[slot->num],
			    RK3568_EMMC_DLL_TXCLK, DLL_TXCLK_DELAY_ENABLE |
			    DLL_TXCLK_TAPNUM_DEFAULT | DLL_TXCLK_TAPNUM_FROM_SW |
			    DLL_RXCLK_NO_INV);
			bus_write_4(sc->mem_res[slot->num],
			    RK3568_EMMC_DLL_STRBIN, DLL_STRBIN_DELAY_ENABLE |
			    DLL_STRBIN_TAPNUM_DEFAULT |
			    DLL_STRBIN_TAPNUM_FROM_SW);
			clock = sdhci_fdt_set_clock(dev, slot, clock);
			rk3568_emmc_clear_divider(slot, sc->mem_res[slot->num]);
			return (clock);
		}
	}
	return (sdhci_fdt_set_clock(dev, slot, clock));
}

/*
 * RK3568: a read that crosses the SDMA buffer boundary (the DMA_END restart
 * in the middle of one command) fails with a data CRC error. Linux uses
 * ADMA2 and never takes that path; here requests are kept within one SDMA
 * bounce buffer instead (mmcsd splits larger ones).
 */
static int
sdhci_fdt_rockchip_read_ivar(device_t bus, device_t child, int which,
    uintptr_t *result)
{
	struct sdhci_slot *slot;
	int err;

	err = sdhci_generic_read_ivar(bus, child, which, result);
	if (err != 0 || which != MMCBR_IVAR_MAX_DATA)
		return (err);
	if (ofw_bus_search_compatible(bus, compat_data)->ocd_data ==
	    SDHCI_FDT_RK3568) {
		slot = device_get_ivars(child);
		if (*result > slot->sdma_bbufsz / MMC_SECTOR_SIZE)
			*result = slot->sdma_bbufsz / MMC_SECTOR_SIZE;
	}
	return (0);
}

static int
sdhci_fdt_rockchip_attach(device_t dev)
{
	struct sdhci_fdt_softc *sc = device_get_softc(dev);
	int err, compat;

	sc->dev = dev;
	compat = ofw_bus_search_compatible(dev, compat_data)->ocd_data;
	switch (compat) {
	case SDHCI_FDT_RK3399:
		err = sdhci_init_clocks(dev);
		if (err != 0) {
			device_printf(dev, "Cannot init clocks\n");
			return (err);
		}
		sdhci_export_clocks(sc);
		if ((err = sdhci_init_phy(sc)) != 0) {
			device_printf(dev, "Cannot init phy\n");
			return (err);
		}
		if ((err = sdhci_get_syscon(sc)) != 0) {
			device_printf(dev, "Cannot get syscon handle\n");
			return (err);
		}
		err = sdhci_init_rk3399(dev);
		if (err != 0) {
			device_printf(dev, "Cannot init RK3399 SDHCI\n");
			return (err);
		}
		break;
	case SDHCI_FDT_RK3568:
		/* setup & enable clocks */
		if (clk_get_by_ofw_name(dev, 0, "core", &sc->clk_core)) {
			device_printf(dev, "cannot get core clock\n");
			return (ENXIO);
		}
		clk_enable(sc->clk_core);
		/*
		 * The data timeout counter runs from tclk_emmc (24 MHz), not
		 * from the rate in CAPS, so the computed timeouts are far too
		 * short and long eMMC writes / cache flushes time out. Use the
		 * maximum, like Linux (SDHCI_QUIRK_BROKEN_TIMEOUT_VAL).
		 */
		sc->quirks |= SDHCI_QUIRK_BROKEN_TIMEOUT_VAL;
		break;
	default:
		break;
	}

	return (sdhci_fdt_attach(dev));
}

static device_method_t sdhci_fdt_rockchip_methods[] = {
	/* device_if */
	DEVMETHOD(device_probe,		sdhci_fdt_rockchip_probe),
	DEVMETHOD(device_attach,	sdhci_fdt_rockchip_attach),

	/* Bus interface */
	DEVMETHOD(bus_read_ivar,	sdhci_fdt_rockchip_read_ivar),

	/* SDHCI methods */
	DEVMETHOD(sdhci_set_clock,	sdhci_fdt_rockchip_set_clock),

	DEVMETHOD_END
};
extern driver_t sdhci_fdt_driver;

DEFINE_CLASS_1(sdhci_rockchip, sdhci_fdt_rockchip_driver, sdhci_fdt_rockchip_methods,
    sizeof(struct sdhci_fdt_softc), sdhci_fdt_driver);
DRIVER_MODULE(sdhci_rockchip, simplebus, sdhci_fdt_rockchip_driver, NULL, NULL);
