// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5KGD2 32 MP 10-bit RAW MIPI CSI-2 sensor driver
 *
 * The sensor is a 4-cell (Tetracell) Bayer sensor controlled through a
 * 16-bit address/data CCI interface. Only the full 6560x4928 RAW10 mode is
 * supported.
 *
 * Most configuration writes use Samsung's indirect register window
 * (0x6028/0x602a/0x6f12) to load firmware and per-mode settings, followed by
 * direct SMIA-style registers on page 0x4000. The tables below are extracted
 * from the taoyao vendor sensor module
 * (com.qti.sensormodule.taoyao_ofilm_s5kgd2_front.bin).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5KGD2_LINK_FREQ		873600000LL
#define S5KGD2_MCLK_FREQ		19200000
#define S5KGD2_DATA_LANES		4
#define S5KGD2_RGB_DEPTH		10

#define S5KGD2_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5KGD2_CHIP_ID			0x0842

#define S5KGD2_REG_PAGE_SELECT		CCI_REG16(0x6028)
#define S5KGD2_PAGE_4000		0x4000
#define S5KGD2_REG_TOP_PAGE		CCI_REG16(0xfcfc)

#define S5KGD2_REG_STREAMING		CCI_REG16(0x0100)
#define S5KGD2_STREAMING_ON		0x0103
#define S5KGD2_STREAMING_OFF		0x0000

#define S5KGD2_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5KGD2_REG_AGAIN		CCI_REG16(0x0204)
#define S5KGD2_REG_VTS			CCI_REG16(0x0340)
#define S5KGD2_REG_HTS			CCI_REG16(0x0342)
#define S5KGD2_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define S5KGD2_VTS_MAX			0xffff
#define S5KGD2_EXPOSURE_MIN		6
#define S5KGD2_EXPOSURE_MARGIN		8
#define S5KGD2_EXPOSURE_DEFAULT		0x0100

/* Analogue gain: linear, register value = real gain * 32 (1x..16x) */
#define S5KGD2_AGAIN_MIN		0x0020
#define S5KGD2_AGAIN_MAX		0x0200
#define S5KGD2_AGAIN_DEFAULT		S5KGD2_AGAIN_MIN

#define S5KGD2_WIDTH			6560
#define S5KGD2_HEIGHT			4928
#define S5KGD2_HTS			10000
#define S5KGD2_VTS			5284

#define S5KGD2_PAIR(addr, val)		(((u32)(addr) << 16) | (u16)(val))

static const s64 s5kgd2_link_freqs[] = {
	S5KGD2_LINK_FREQ,
};

static const char * const s5kgd2_supply_names[] = {
	"vddd",
	"vdda",
	"vddio",
};

#define S5KGD2_NUM_SUPPLIES		ARRAY_SIZE(s5kgd2_supply_names)

static const char * const s5kgd2_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Colour Bars",
	"Fade to Grey Colour Bars",
	"PN9",
};

struct s5kgd2_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
};

static const struct s5kgd2_mode s5kgd2_modes[] = {
	{
		.width = S5KGD2_WIDTH,
		.height = S5KGD2_HEIGHT,
		.hts = S5KGD2_HTS,
		.vts = S5KGD2_VTS,
	},
};

/* Vendor init sequence part 1: 5 writes from module initSettings */
static const u32 s5kgd2_init_regs_1[] = {
	S5KGD2_PAIR(0xfcfc, 0x4000), S5KGD2_PAIR(0x6028, 0x4000), S5KGD2_PAIR(0x0000, 0x0001),
	S5KGD2_PAIR(0x0000, 0x0842), S5KGD2_PAIR(0x6010, 0x0001),
};

/* Vendor init sequence part 2: 302 writes (firmware load and setup) */
static const u32 s5kgd2_init_regs_2[] = {
	S5KGD2_PAIR(0x6214, 0xff7d), S5KGD2_PAIR(0x6218, 0x0000), S5KGD2_PAIR(0x0a02, 0xffff),
	S5KGD2_PAIR(0x0136, 0x1300), S5KGD2_PAIR(0x013e, 0x00c8), S5KGD2_PAIR(0x6028, 0x2001),
	S5KGD2_PAIR(0x602a, 0xe4c6), S5KGD2_PAIR(0x6f12, 0x3616), S5KGD2_PAIR(0x602a, 0xe5ae),
	S5KGD2_PAIR(0x6f12, 0x3406), S5KGD2_PAIR(0x6028, 0x2001), S5KGD2_PAIR(0x602a, 0xef60),
	S5KGD2_PAIR(0x6f12, 0x10b5), S5KGD2_PAIR(0x6f12, 0x0b49), S5KGD2_PAIR(0x6f12, 0x0948),
	S5KGD2_PAIR(0x6f12, 0x0b4a), S5KGD2_PAIR(0x6f12, 0xc1f8), S5KGD2_PAIR(0x6f12, 0x8c07),
	S5KGD2_PAIR(0x6f12, 0x0a4c), S5KGD2_PAIR(0x6f12, 0x101a), S5KGD2_PAIR(0x6f12, 0xc1f8),
	S5KGD2_PAIR(0x6f12, 0x9007), S5KGD2_PAIR(0x6f12, 0x207a), S5KGD2_PAIR(0x6f12, 0x08b1),
	S5KGD2_PAIR(0x6f12, 0xfff7), S5KGD2_PAIR(0x6f12, 0xb2fd), S5KGD2_PAIR(0x6f12, 0x607a),
	S5KGD2_PAIR(0x6f12, 0x0028), S5KGD2_PAIR(0x6f12, 0x03d0), S5KGD2_PAIR(0x6f12, 0xbde8),
	S5KGD2_PAIR(0x6f12, 0x1040), S5KGD2_PAIR(0x6f12, 0x00f0), S5KGD2_PAIR(0x6f12, 0xaeb8),
	S5KGD2_PAIR(0x6f12, 0x10bd), S5KGD2_PAIR(0x6f12, 0x2001), S5KGD2_PAIR(0x6f12, 0xf1b4),
	S5KGD2_PAIR(0x6f12, 0x2001), S5KGD2_PAIR(0x6f12, 0x8400), S5KGD2_PAIR(0x6f12, 0x2002),
	S5KGD2_PAIR(0x6f12, 0x3600), S5KGD2_PAIR(0x6f12, 0x2001), S5KGD2_PAIR(0x6f12, 0xeef4),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x2de9),
	S5KGD2_PAIR(0x6f12, 0xf047), S5KGD2_PAIR(0x6f12, 0x554e), S5KGD2_PAIR(0x6f12, 0x0446),
	S5KGD2_PAIR(0x6f12, 0x90b0), S5KGD2_PAIR(0x6f12, 0x3078), S5KGD2_PAIR(0x6f12, 0x0d46),
	S5KGD2_PAIR(0x6f12, 0x0028), S5KGD2_PAIR(0x6f12, 0x2bd0), S5KGD2_PAIR(0x6f12, 0xd4f8),
	S5KGD2_PAIR(0x6f12, 0x04a0), S5KGD2_PAIR(0x6f12, 0x0024), S5KGD2_PAIR(0x6f12, 0x4022),
	S5KGD2_PAIR(0x6f12, 0x51a1), S5KGD2_PAIR(0x6f12, 0x6846), S5KGD2_PAIR(0x6f12, 0x00f0),
	S5KGD2_PAIR(0x6f12, 0xc7f8), S5KGD2_PAIR(0x6f12, 0x0027), S5KGD2_PAIR(0x6f12, 0x3846),
	S5KGD2_PAIR(0x6f12, 0x05eb), S5KGD2_PAIR(0x6f12, 0x4401), S5KGD2_PAIR(0x6f12, 0x01f1),
	S5KGD2_PAIR(0x6f12, 0x8041), S5KGD2_PAIR(0x6f12, 0xc882), S5KGD2_PAIR(0x6f12, 0x641c),
	S5KGD2_PAIR(0x6f12, 0x102c), S5KGD2_PAIR(0x6f12, 0xf7db), S5KGD2_PAIR(0x6f12, 0x0024),
	S5KGD2_PAIR(0x6f12, 0xb046), S5KGD2_PAIR(0x6f12, 0x4ff4), S5KGD2_PAIR(0x6f12, 0x0059),
	S5KGD2_PAIR(0x6f12, 0x98f8), S5KGD2_PAIR(0x6f12, 0x0100), S5KGD2_PAIR(0x6f12, 0x0128),
	S5KGD2_PAIR(0x6f12, 0x26d0), S5KGD2_PAIR(0x6f12, 0x4e46), S5KGD2_PAIR(0x6f12, 0x00f0),
	S5KGD2_PAIR(0x6f12, 0xb7f8), S5KGD2_PAIR(0x6f12, 0x08eb), S5KGD2_PAIR(0x6f12, 0xc000),
	S5KGD2_PAIR(0x6f12, 0x3844), S5KGD2_PAIR(0x6f12, 0x807c), S5KGD2_PAIR(0x6f12, 0xa042),
	S5KGD2_PAIR(0x6f12, 0x40d1), S5KGD2_PAIR(0x6f12, 0x08eb), S5KGD2_PAIR(0x6f12, 0x4700),
	S5KGD2_PAIR(0x6f12, 0x4088), S5KGD2_PAIR(0x6f12, 0x7043), S5KGD2_PAIR(0x6f12, 0x400b),
	S5KGD2_PAIR(0x6f12, 0x4845), S5KGD2_PAIR(0x6f12, 0x1bd8), S5KGD2_PAIR(0x6f12, 0x0021),
	S5KGD2_PAIR(0x6f12, 0x1ee0), S5KGD2_PAIR(0x6f12, 0x4d48), S5KGD2_PAIR(0x6f12, 0x0022),
	S5KGD2_PAIR(0x6f12, 0x0168), S5KGD2_PAIR(0x6f12, 0x0e0c), S5KGD2_PAIR(0x6f12, 0x8fb2),
	S5KGD2_PAIR(0x6f12, 0x3946), S5KGD2_PAIR(0x6f12, 0x3046), S5KGD2_PAIR(0x6f12, 0xfff7),
	S5KGD2_PAIR(0x6f12, 0x73fe), S5KGD2_PAIR(0x6f12, 0x2946), S5KGD2_PAIR(0x6f12, 0x2046),
	S5KGD2_PAIR(0x6f12, 0x00f0), S5KGD2_PAIR(0x6f12, 0xa0f8), S5KGD2_PAIR(0x6f12, 0x10b0),
	S5KGD2_PAIR(0x6f12, 0x3946), S5KGD2_PAIR(0x6f12, 0x3046), S5KGD2_PAIR(0x6f12, 0xbde8),
	S5KGD2_PAIR(0x6f12, 0xf047), S5KGD2_PAIR(0x6f12, 0x0122), S5KGD2_PAIR(0x6f12, 0xfff7),
	S5KGD2_PAIR(0x6f12, 0x67be), S5KGD2_PAIR(0x6f12, 0x1df8), S5KGD2_PAIR(0x6f12, 0x0410),
	S5KGD2_PAIR(0x6f12, 0x5af8), S5KGD2_PAIR(0x6f12, 0x2160), S5KGD2_PAIR(0x6f12, 0xd4e7),
	S5KGD2_PAIR(0x6f12, 0xb0fa), S5KGD2_PAIR(0x6f12, 0x80f1), S5KGD2_PAIR(0x6f12, 0xc1f1),
	S5KGD2_PAIR(0x6f12, 0x1201), S5KGD2_PAIR(0x6f12, 0xc9b2), S5KGD2_PAIR(0x6f12, 0x05eb),
	S5KGD2_PAIR(0x6f12, 0x4402), S5KGD2_PAIR(0x6f12, 0x02f1), S5KGD2_PAIR(0x6f12, 0x8042),
	S5KGD2_PAIR(0x6f12, 0xc840), S5KGD2_PAIR(0x6f12, 0xd086), S5KGD2_PAIR(0x6f12, 0xe017),
	S5KGD2_PAIR(0x6f12, 0x04eb), S5KGD2_PAIR(0x6f12, 0x9072), S5KGD2_PAIR(0x6f12, 0x9010),
	S5KGD2_PAIR(0x6f12, 0x05eb), S5KGD2_PAIR(0x6f12, 0x4000), S5KGD2_PAIR(0x6f12, 0x00f1),
	S5KGD2_PAIR(0x6f12, 0x8040), S5KGD2_PAIR(0x6f12, 0x1630), S5KGD2_PAIR(0x6f12, 0x0388),
	S5KGD2_PAIR(0x6f12, 0x22f0), S5KGD2_PAIR(0x6f12, 0x0302), S5KGD2_PAIR(0x6f12, 0xa21a),
	S5KGD2_PAIR(0x6f12, 0x9200), S5KGD2_PAIR(0x6f12, 0x9140), S5KGD2_PAIR(0x6f12, 0x1943),
	S5KGD2_PAIR(0x6f12, 0x0180), S5KGD2_PAIR(0x6f12, 0x7f1c), S5KGD2_PAIR(0x6f12, 0x1fe0),
	S5KGD2_PAIR(0x6f12, 0x4e45), S5KGD2_PAIR(0x6f12, 0x01d8), S5KGD2_PAIR(0x6f12, 0x0020),
	S5KGD2_PAIR(0x6f12, 0x04e0), S5KGD2_PAIR(0x6f12, 0xb6fa), S5KGD2_PAIR(0x6f12, 0x86f0),
	S5KGD2_PAIR(0x6f12, 0xc0f1), S5KGD2_PAIR(0x6f12, 0x1200), S5KGD2_PAIR(0x6f12, 0xc0b2),
	S5KGD2_PAIR(0x6f12, 0x05eb), S5KGD2_PAIR(0x6f12, 0x4401), S5KGD2_PAIR(0x6f12, 0x01f1),
	S5KGD2_PAIR(0x6f12, 0x8041), S5KGD2_PAIR(0x6f12, 0xc640), S5KGD2_PAIR(0x6f12, 0xce86),
	S5KGD2_PAIR(0x6f12, 0xe117), S5KGD2_PAIR(0x6f12, 0x04eb), S5KGD2_PAIR(0x6f12, 0x9172),
	S5KGD2_PAIR(0x6f12, 0x9110), S5KGD2_PAIR(0x6f12, 0x05eb), S5KGD2_PAIR(0x6f12, 0x4101),
	S5KGD2_PAIR(0x6f12, 0x01f1), S5KGD2_PAIR(0x6f12, 0x8041), S5KGD2_PAIR(0x6f12, 0x1631),
	S5KGD2_PAIR(0x6f12, 0x0b88), S5KGD2_PAIR(0x6f12, 0x22f0), S5KGD2_PAIR(0x6f12, 0x0302),
	S5KGD2_PAIR(0x6f12, 0xa21a), S5KGD2_PAIR(0x6f12, 0x9200), S5KGD2_PAIR(0x6f12, 0x9040),
	S5KGD2_PAIR(0x6f12, 0x1843), S5KGD2_PAIR(0x6f12, 0x0880), S5KGD2_PAIR(0x6f12, 0x641c),
	S5KGD2_PAIR(0x6f12, 0x402c), S5KGD2_PAIR(0x6f12, 0x8edb), S5KGD2_PAIR(0x6f12, 0x2048),
	S5KGD2_PAIR(0x6f12, 0x1321), S5KGD2_PAIR(0x6f12, 0x05f1), S5KGD2_PAIR(0x6f12, 0x8045),
	S5KGD2_PAIR(0x6f12, 0x90f8), S5KGD2_PAIR(0x6f12, 0x7428), S5KGD2_PAIR(0x6f12, 0x41ea),
	S5KGD2_PAIR(0x6f12, 0x0221), S5KGD2_PAIR(0x6f12, 0x90f8), S5KGD2_PAIR(0x6f12, 0x7528),
	S5KGD2_PAIR(0x6f12, 0x41ea), S5KGD2_PAIR(0x6f12, 0x0231), S5KGD2_PAIR(0x6f12, 0xa981),
	S5KGD2_PAIR(0x6f12, 0x90f8), S5KGD2_PAIR(0x6f12, 0x3201), S5KGD2_PAIR(0x6f12, 0xe881),
	S5KGD2_PAIR(0x6f12, 0x10b0), S5KGD2_PAIR(0x6f12, 0xbde8), S5KGD2_PAIR(0x6f12, 0xf087),
	S5KGD2_PAIR(0x6f12, 0x10b5), S5KGD2_PAIR(0x6f12, 0x1748), S5KGD2_PAIR(0x6f12, 0x0022),
	S5KGD2_PAIR(0x6f12, 0xaff2), S5KGD2_PAIR(0x6f12, 0x4f11), S5KGD2_PAIR(0x6f12, 0x036a),
	S5KGD2_PAIR(0x6f12, 0x1648), S5KGD2_PAIR(0x6f12, 0x9847), S5KGD2_PAIR(0x6f12, 0x1249),
	S5KGD2_PAIR(0x6f12, 0x0860), S5KGD2_PAIR(0x6f12, 0x10bd), S5KGD2_PAIR(0x6f12, 0x2001),
	S5KGD2_PAIR(0x6f12, 0xf180), S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x6f12, 0x0203),
	S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x6f12, 0x0203), S5KGD2_PAIR(0x6f12, 0x0405),
	S5KGD2_PAIR(0x6f12, 0x0607), S5KGD2_PAIR(0x6f12, 0x0405), S5KGD2_PAIR(0x6f12, 0x0607),
	S5KGD2_PAIR(0x6f12, 0x0809), S5KGD2_PAIR(0x6f12, 0x0a0b), S5KGD2_PAIR(0x6f12, 0x0809),
	S5KGD2_PAIR(0x6f12, 0x0a0b), S5KGD2_PAIR(0x6f12, 0x0c0d), S5KGD2_PAIR(0x6f12, 0x0e0f),
	S5KGD2_PAIR(0x6f12, 0x0c0d), S5KGD2_PAIR(0x6f12, 0x0e0f), S5KGD2_PAIR(0x6f12, 0x0001),
	S5KGD2_PAIR(0x6f12, 0x0203), S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x6f12, 0x0203),
	S5KGD2_PAIR(0x6f12, 0x0405), S5KGD2_PAIR(0x6f12, 0x0607), S5KGD2_PAIR(0x6f12, 0x0405),
	S5KGD2_PAIR(0x6f12, 0x0607), S5KGD2_PAIR(0x6f12, 0x0809), S5KGD2_PAIR(0x6f12, 0x0a0b),
	S5KGD2_PAIR(0x6f12, 0x0809), S5KGD2_PAIR(0x6f12, 0x0a0b), S5KGD2_PAIR(0x6f12, 0x0c0d),
	S5KGD2_PAIR(0x6f12, 0x0e0f), S5KGD2_PAIR(0x6f12, 0x0c0d), S5KGD2_PAIR(0x6f12, 0x0e0f),
	S5KGD2_PAIR(0x6f12, 0x2001), S5KGD2_PAIR(0x6f12, 0xf1b0), S5KGD2_PAIR(0x6f12, 0x2000),
	S5KGD2_PAIR(0x6f12, 0x3960), S5KGD2_PAIR(0x6f12, 0x2000), S5KGD2_PAIR(0x6f12, 0x8a80),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x38fd), S5KGD2_PAIR(0x6f12, 0x4cf2),
	S5KGD2_PAIR(0x6f12, 0xab5c), S5KGD2_PAIR(0x6f12, 0xc0f2), S5KGD2_PAIR(0x6f12, 0x020c),
	S5KGD2_PAIR(0x6f12, 0x6047), S5KGD2_PAIR(0x6f12, 0x44f2), S5KGD2_PAIR(0x6f12, 0x4d5c),
	S5KGD2_PAIR(0x6f12, 0xc0f2), S5KGD2_PAIR(0x6f12, 0x010c), S5KGD2_PAIR(0x6f12, 0x6047),
	S5KGD2_PAIR(0x6f12, 0x43f6), S5KGD2_PAIR(0x6f12, 0xfd0c), S5KGD2_PAIR(0x6f12, 0xc0f2),
	S5KGD2_PAIR(0x6f12, 0x000c), S5KGD2_PAIR(0x6f12, 0x6047), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x0842), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0001),
	S5KGD2_PAIR(0x6f12, 0xffff), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0001),
	S5KGD2_PAIR(0x6f12, 0x000c), S5KGD2_PAIR(0x6f12, 0x000d), S5KGD2_PAIR(0x6f12, 0x0010),
	S5KGD2_PAIR(0x6f12, 0x0011), S5KGD2_PAIR(0x6f12, 0x002a), S5KGD2_PAIR(0x6f12, 0x002b),
	S5KGD2_PAIR(0x6f12, 0x0036), S5KGD2_PAIR(0x6f12, 0x0037), S5KGD2_PAIR(0x6f12, 0x0a0b),
	S5KGD2_PAIR(0x6f12, 0x1617), S5KGD2_PAIR(0x6f12, 0x2c2d), S5KGD2_PAIR(0x6f12, 0x3031),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000),
};

/* Vendor 6560x4928 mode register table: 643 writes */
static const u32 s5kgd2_mode_0_regs[] = {
	S5KGD2_PAIR(0x6028, 0x2000), S5KGD2_PAIR(0x602a, 0x12fa), S5KGD2_PAIR(0x6f12, 0x1000),
	S5KGD2_PAIR(0x602a, 0x1310), S5KGD2_PAIR(0x6f12, 0x0f00), S5KGD2_PAIR(0x602a, 0x1346),
	S5KGD2_PAIR(0x6f12, 0x0018), S5KGD2_PAIR(0x602a, 0x134c), S5KGD2_PAIR(0x6f12, 0x0002),
	S5KGD2_PAIR(0x602a, 0x1370), S5KGD2_PAIR(0x6f12, 0x0400), S5KGD2_PAIR(0x602a, 0x1378),
	S5KGD2_PAIR(0x6f12, 0x0040), S5KGD2_PAIR(0x602a, 0x13be), S5KGD2_PAIR(0x6f12, 0x0200),
	S5KGD2_PAIR(0x602a, 0x1fc0), S5KGD2_PAIR(0x6f12, 0x0100), S5KGD2_PAIR(0x6f12, 0x005f),
	S5KGD2_PAIR(0x602a, 0x1fc6), S5KGD2_PAIR(0x6f12, 0x0060), S5KGD2_PAIR(0x602a, 0x1fcc),
	S5KGD2_PAIR(0x6f12, 0x1c80), S5KGD2_PAIR(0x6f12, 0x1c82), S5KGD2_PAIR(0x6f12, 0x4000),
	S5KGD2_PAIR(0x6f12, 0xf4b2), S5KGD2_PAIR(0x602a, 0x211e), S5KGD2_PAIR(0x6f12, 0x0a01),
	S5KGD2_PAIR(0x602a, 0x2134), S5KGD2_PAIR(0x6f12, 0x00c6), S5KGD2_PAIR(0x602a, 0x2186),
	S5KGD2_PAIR(0x6f12, 0x0100), S5KGD2_PAIR(0x6f12, 0x0650), S5KGD2_PAIR(0x602a, 0x218e),
	S5KGD2_PAIR(0x6f12, 0x0650), S5KGD2_PAIR(0x602a, 0x2194), S5KGD2_PAIR(0x6f12, 0x0100),
	S5KGD2_PAIR(0x602a, 0x219a), S5KGD2_PAIR(0x6f12, 0x6400), S5KGD2_PAIR(0x602a, 0x21f8),
	S5KGD2_PAIR(0x6f12, 0x1358), S5KGD2_PAIR(0x602a, 0x220e), S5KGD2_PAIR(0x6f12, 0x0009),
	S5KGD2_PAIR(0x6f12, 0x0009), S5KGD2_PAIR(0x602a, 0x221c), S5KGD2_PAIR(0x6f12, 0x0100),
	S5KGD2_PAIR(0x602a, 0x2308), S5KGD2_PAIR(0x6f12, 0x005b), S5KGD2_PAIR(0x602a, 0x2580),
	S5KGD2_PAIR(0x6f12, 0x000e), S5KGD2_PAIR(0x602a, 0x2584), S5KGD2_PAIR(0x6f12, 0x0226),
	S5KGD2_PAIR(0x602a, 0x29f2), S5KGD2_PAIR(0x6f12, 0x0305), S5KGD2_PAIR(0x602a, 0x29f8),
	S5KGD2_PAIR(0x6f12, 0x090f), S5KGD2_PAIR(0x6f12, 0x0203), S5KGD2_PAIR(0x602a, 0x2a00),
	S5KGD2_PAIR(0x6f12, 0x0100), S5KGD2_PAIR(0x6f12, 0x0480), S5KGD2_PAIR(0x6f12, 0x5608),
	S5KGD2_PAIR(0x602a, 0x2a08), S5KGD2_PAIR(0x6f12, 0x0002), S5KGD2_PAIR(0x6f12, 0x49f0),
	S5KGD2_PAIR(0x602a, 0x2a0e), S5KGD2_PAIR(0x6f12, 0x1fcd), S5KGD2_PAIR(0x602a, 0x2a18),
	S5KGD2_PAIR(0x6f12, 0x0801), S5KGD2_PAIR(0x602a, 0x2a1e), S5KGD2_PAIR(0x6f12, 0x0108),
	S5KGD2_PAIR(0x602a, 0x30b4), S5KGD2_PAIR(0x6f12, 0x44d2), S5KGD2_PAIR(0x6f12, 0x81af),
	S5KGD2_PAIR(0x6f12, 0xd020), S5KGD2_PAIR(0x602a, 0x30ce), S5KGD2_PAIR(0x6f12, 0x01e4),
	S5KGD2_PAIR(0x602a, 0x31c8), S5KGD2_PAIR(0x6f12, 0x0101), S5KGD2_PAIR(0x6f12, 0x000a),
	S5KGD2_PAIR(0x6f12, 0x0019), S5KGD2_PAIR(0x602a, 0x31d2), S5KGD2_PAIR(0x6f12, 0x0012),
	S5KGD2_PAIR(0x602a, 0x31ea), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x3450),
	S5KGD2_PAIR(0x6f12, 0x193c), S5KGD2_PAIR(0x602a, 0x345e), S5KGD2_PAIR(0x6f12, 0x1f38),
	S5KGD2_PAIR(0x6f12, 0x1f3f), S5KGD2_PAIR(0x602a, 0x3770), S5KGD2_PAIR(0x6f12, 0x0100),
	S5KGD2_PAIR(0x602a, 0x37ea), S5KGD2_PAIR(0x6f12, 0x0606), S5KGD2_PAIR(0x602a, 0x3812),
	S5KGD2_PAIR(0x6f12, 0x0003), S5KGD2_PAIR(0x602a, 0x381a), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x3fff), S5KGD2_PAIR(0x602a, 0x3822), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x1fff), S5KGD2_PAIR(0x602a, 0x3a9a), S5KGD2_PAIR(0x6f12, 0x0040),
	S5KGD2_PAIR(0x6f12, 0x0040), S5KGD2_PAIR(0x6f12, 0xffe0), S5KGD2_PAIR(0x6f12, 0xffe0),
	S5KGD2_PAIR(0x6f12, 0x0040), S5KGD2_PAIR(0x6f12, 0x0040), S5KGD2_PAIR(0x6f12, 0xffe0),
	S5KGD2_PAIR(0x6f12, 0xffe0), S5KGD2_PAIR(0x6f12, 0xffe0), S5KGD2_PAIR(0x6f12, 0xffe0),
	S5KGD2_PAIR(0x6f12, 0x0040), S5KGD2_PAIR(0x6f12, 0x0040), S5KGD2_PAIR(0x6f12, 0xffe0),
	S5KGD2_PAIR(0x6f12, 0xffe0), S5KGD2_PAIR(0x6f12, 0x0040), S5KGD2_PAIR(0x6f12, 0x0040),
	S5KGD2_PAIR(0x602a, 0x3b1a), S5KGD2_PAIR(0x6f12, 0x0009), S5KGD2_PAIR(0x6f12, 0x0009),
	S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x0009),
	S5KGD2_PAIR(0x6f12, 0x0009), S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a),
	S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x0009),
	S5KGD2_PAIR(0x6f12, 0x0009), S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a),
	S5KGD2_PAIR(0x6f12, 0x0009), S5KGD2_PAIR(0x6f12, 0x0009), S5KGD2_PAIR(0x602a, 0x4208),
	S5KGD2_PAIR(0x6f12, 0x0004), S5KGD2_PAIR(0x6f12, 0x0c8d), S5KGD2_PAIR(0x602a, 0x422a),
	S5KGD2_PAIR(0x6f12, 0x0008), S5KGD2_PAIR(0x6f12, 0x0808), S5KGD2_PAIR(0x6f12, 0x0808),
	S5KGD2_PAIR(0x6f12, 0x0808), S5KGD2_PAIR(0x6f12, 0x0801), S5KGD2_PAIR(0x602a, 0x43b0),
	S5KGD2_PAIR(0x6f12, 0x0101), S5KGD2_PAIR(0x602a, 0x43c8), S5KGD2_PAIR(0x6f12, 0x0014),
	S5KGD2_PAIR(0x6f12, 0x000e), S5KGD2_PAIR(0x6f12, 0x003a), S5KGD2_PAIR(0x6f12, 0x0033),
	S5KGD2_PAIR(0x6f12, 0x0003), S5KGD2_PAIR(0x6f12, 0x0004), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x0004), S5KGD2_PAIR(0x6f12, 0x13e8), S5KGD2_PAIR(0x6f12, 0x19a0),
	S5KGD2_PAIR(0x6f12, 0x1348), S5KGD2_PAIR(0x6f12, 0x0138), S5KGD2_PAIR(0x6f12, 0x0140),
	S5KGD2_PAIR(0x6f12, 0x0110), S5KGD2_PAIR(0x6f12, 0x011c), S5KGD2_PAIR(0x6f12, 0x012c),
	S5KGD2_PAIR(0x6f12, 0x013c), S5KGD2_PAIR(0x6f12, 0x0150), S5KGD2_PAIR(0x6f12, 0x0168),
	S5KGD2_PAIR(0x6f12, 0x0180), S5KGD2_PAIR(0x6f12, 0x019c), S5KGD2_PAIR(0x6f12, 0x01bc),
	S5KGD2_PAIR(0x6f12, 0x01e4), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x012c), S5KGD2_PAIR(0x6f12, 0x0144), S5KGD2_PAIR(0x6f12, 0x0160),
	S5KGD2_PAIR(0x6f12, 0x0180), S5KGD2_PAIR(0x6f12, 0x01a8), S5KGD2_PAIR(0x6f12, 0x0214),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x4bc8), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x4be4),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x4c00), S5KGD2_PAIR(0x6f12, 0x0100),
	S5KGD2_PAIR(0x602a, 0x5032), S5KGD2_PAIR(0x6f12, 0x0402), S5KGD2_PAIR(0x602a, 0x5038),
	S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x602a, 0x5090), S5KGD2_PAIR(0x6f12, 0x0e00),
	S5KGD2_PAIR(0x602a, 0x50a0), S5KGD2_PAIR(0x6f12, 0x0004), S5KGD2_PAIR(0x602a, 0x510a),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5140),
	S5KGD2_PAIR(0x6f12, 0x0101), S5KGD2_PAIR(0x6f12, 0x0484), S5KGD2_PAIR(0x602a, 0x5148),
	S5KGD2_PAIR(0x6f12, 0x0004), S5KGD2_PAIR(0x602a, 0x5530), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x5a40), S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x602a, 0x5a46),
	S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x602a, 0x5a4c), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x5a52), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5a58),
	S5KGD2_PAIR(0x6f12, 0x3e68), S5KGD2_PAIR(0x602a, 0x5a5e), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x5a64), S5KGD2_PAIR(0x6f12, 0x0004), S5KGD2_PAIR(0x602a, 0x5a6a),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5a70), S5KGD2_PAIR(0x6f12, 0x0001),
	S5KGD2_PAIR(0x602a, 0x5a76), S5KGD2_PAIR(0x6f12, 0x1ed7), S5KGD2_PAIR(0x602a, 0x5a7c),
	S5KGD2_PAIR(0x6f12, 0x0002), S5KGD2_PAIR(0x602a, 0x5a82), S5KGD2_PAIR(0x6f12, 0x3ffe),
	S5KGD2_PAIR(0x602a, 0x5a88), S5KGD2_PAIR(0x6f12, 0x03ff), S5KGD2_PAIR(0x602a, 0x5a8e),
	S5KGD2_PAIR(0x6f12, 0x01d7), S5KGD2_PAIR(0x602a, 0x5a94), S5KGD2_PAIR(0x6f12, 0x03ff),
	S5KGD2_PAIR(0x602a, 0x5a9a), S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x602a, 0x5aa0),
	S5KGD2_PAIR(0x6f12, 0x184f), S5KGD2_PAIR(0x602a, 0x5aa6), S5KGD2_PAIR(0x6f12, 0x3ffe),
	S5KGD2_PAIR(0x602a, 0x5aac), S5KGD2_PAIR(0x6f12, 0x00a2), S5KGD2_PAIR(0x602a, 0x5ab2),
	S5KGD2_PAIR(0x6f12, 0x0009), S5KGD2_PAIR(0x602a, 0x5ab8), S5KGD2_PAIR(0x6f12, 0x014c),
	S5KGD2_PAIR(0x602a, 0x5abe), S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x602a, 0x5ac4),
	S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x602a, 0x5aca), S5KGD2_PAIR(0x6f12, 0x0001),
	S5KGD2_PAIR(0x602a, 0x5ad0), S5KGD2_PAIR(0x6f12, 0x0035), S5KGD2_PAIR(0x602a, 0x5ad6),
	S5KGD2_PAIR(0x6f12, 0x1984), S5KGD2_PAIR(0x602a, 0x5adc), S5KGD2_PAIR(0x6f12, 0x3ffd),
	S5KGD2_PAIR(0x602a, 0x5ae2), S5KGD2_PAIR(0x6f12, 0x012c), S5KGD2_PAIR(0x602a, 0x5ae8),
	S5KGD2_PAIR(0x6f12, 0x03fc), S5KGD2_PAIR(0x602a, 0x5aee), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x5af4), S5KGD2_PAIR(0x6f12, 0x00fc), S5KGD2_PAIR(0x602a, 0x5afa),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5b00), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x5b06), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5b0c),
	S5KGD2_PAIR(0x6f12, 0x0333), S5KGD2_PAIR(0x602a, 0x5b12), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x5b18), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5b1e),
	S5KGD2_PAIR(0x6f12, 0x01b3), S5KGD2_PAIR(0x602a, 0x5b24), S5KGD2_PAIR(0x6f12, 0x0363),
	S5KGD2_PAIR(0x602a, 0x5b2a), S5KGD2_PAIR(0x6f12, 0x0007), S5KGD2_PAIR(0x602a, 0x5b30),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5b36), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x5b3c), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5b42),
	S5KGD2_PAIR(0x6f12, 0x012c), S5KGD2_PAIR(0x602a, 0x5b48), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x5b4e), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5b54),
	S5KGD2_PAIR(0x6f12, 0x0004), S5KGD2_PAIR(0x602a, 0x5b5a), S5KGD2_PAIR(0x6f12, 0x0003),
	S5KGD2_PAIR(0x602a, 0x5b60), S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x602a, 0x5b66),
	S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x602a, 0x5b6c), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x602a, 0x5b72), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5b78),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5b7e), S5KGD2_PAIR(0x6f12, 0x0001),
	S5KGD2_PAIR(0x602a, 0x5b84), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x5b8a),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x6ad6), S5KGD2_PAIR(0x6f12, 0x026c),
	S5KGD2_PAIR(0x6f12, 0x026c), S5KGD2_PAIR(0x6f12, 0x026c), S5KGD2_PAIR(0x6f12, 0x026c),
	S5KGD2_PAIR(0x6f12, 0x026c), S5KGD2_PAIR(0x6f12, 0x026c), S5KGD2_PAIR(0x602a, 0x6ae6),
	S5KGD2_PAIR(0x6f12, 0x1000), S5KGD2_PAIR(0x6f12, 0x1000), S5KGD2_PAIR(0x6f12, 0x1000),
	S5KGD2_PAIR(0x6f12, 0x1000), S5KGD2_PAIR(0x6f12, 0x1000), S5KGD2_PAIR(0x6f12, 0x1000),
	S5KGD2_PAIR(0x602a, 0x6af6), S5KGD2_PAIR(0x6f12, 0x0666), S5KGD2_PAIR(0x6f12, 0x0666),
	S5KGD2_PAIR(0x6f12, 0x0666), S5KGD2_PAIR(0x6f12, 0x0666), S5KGD2_PAIR(0x6f12, 0x0666),
	S5KGD2_PAIR(0x6f12, 0x0666), S5KGD2_PAIR(0x602a, 0x6b06), S5KGD2_PAIR(0x6f12, 0x0028),
	S5KGD2_PAIR(0x6f12, 0x0028), S5KGD2_PAIR(0x6f12, 0x0028), S5KGD2_PAIR(0x6f12, 0x0028),
	S5KGD2_PAIR(0x6f12, 0x0028), S5KGD2_PAIR(0x6f12, 0x0028), S5KGD2_PAIR(0x602a, 0x6b16),
	S5KGD2_PAIR(0x6f12, 0x0005), S5KGD2_PAIR(0x6f12, 0x0005), S5KGD2_PAIR(0x6f12, 0x0005),
	S5KGD2_PAIR(0x6f12, 0x0005), S5KGD2_PAIR(0x6f12, 0x0005), S5KGD2_PAIR(0x6f12, 0x0005),
	S5KGD2_PAIR(0x602a, 0x6b26), S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x6f12, 0x001e),
	S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x6f12, 0x001e),
	S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x602a, 0x6b36), S5KGD2_PAIR(0x6f12, 0x000f),
	S5KGD2_PAIR(0x6f12, 0x000f), S5KGD2_PAIR(0x6f12, 0x000f), S5KGD2_PAIR(0x6f12, 0x000f),
	S5KGD2_PAIR(0x6f12, 0x000f), S5KGD2_PAIR(0x6f12, 0x000f), S5KGD2_PAIR(0x602a, 0x6b46),
	S5KGD2_PAIR(0x6f12, 0x0146), S5KGD2_PAIR(0x6f12, 0x0146), S5KGD2_PAIR(0x6f12, 0x0146),
	S5KGD2_PAIR(0x6f12, 0x0146), S5KGD2_PAIR(0x6f12, 0x0146), S5KGD2_PAIR(0x6f12, 0x0146),
	S5KGD2_PAIR(0x602a, 0x6b56), S5KGD2_PAIR(0x6f12, 0x006d), S5KGD2_PAIR(0x6f12, 0x006d),
	S5KGD2_PAIR(0x6f12, 0x006d), S5KGD2_PAIR(0x6f12, 0x006d), S5KGD2_PAIR(0x6f12, 0x006d),
	S5KGD2_PAIR(0x6f12, 0x006d), S5KGD2_PAIR(0x602a, 0x6b66), S5KGD2_PAIR(0x6f12, 0x000a),
	S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a),
	S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x602a, 0x6b76),
	S5KGD2_PAIR(0x6f12, 0x0005), S5KGD2_PAIR(0x6f12, 0x0005), S5KGD2_PAIR(0x6f12, 0x0005),
	S5KGD2_PAIR(0x6f12, 0x0005), S5KGD2_PAIR(0x6f12, 0x0005), S5KGD2_PAIR(0x6f12, 0x0005),
	S5KGD2_PAIR(0x602a, 0x6b86), S5KGD2_PAIR(0x6f12, 0x0032), S5KGD2_PAIR(0x6f12, 0x0032),
	S5KGD2_PAIR(0x6f12, 0x0032), S5KGD2_PAIR(0x6f12, 0x0032), S5KGD2_PAIR(0x6f12, 0x0032),
	S5KGD2_PAIR(0x6f12, 0x0032), S5KGD2_PAIR(0x602a, 0x6b96), S5KGD2_PAIR(0x6f12, 0x000a),
	S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a),
	S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x6f12, 0x000a), S5KGD2_PAIR(0x602a, 0x6ba6),
	S5KGD2_PAIR(0x6f12, 0x0666), S5KGD2_PAIR(0x6f12, 0x0666), S5KGD2_PAIR(0x6f12, 0x0666),
	S5KGD2_PAIR(0x6f12, 0x0666), S5KGD2_PAIR(0x6f12, 0x0666), S5KGD2_PAIR(0x6f12, 0x0666),
	S5KGD2_PAIR(0x602a, 0x6bb6), S5KGD2_PAIR(0x6f12, 0x0400), S5KGD2_PAIR(0x6f12, 0x0400),
	S5KGD2_PAIR(0x6f12, 0x0400), S5KGD2_PAIR(0x6f12, 0x0400), S5KGD2_PAIR(0x6f12, 0x0400),
	S5KGD2_PAIR(0x6f12, 0x0400), S5KGD2_PAIR(0x602a, 0x6bc6), S5KGD2_PAIR(0x6f12, 0x001e),
	S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x6f12, 0x001e),
	S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x602a, 0x6bd6),
	S5KGD2_PAIR(0x6f12, 0x0014), S5KGD2_PAIR(0x6f12, 0x0014), S5KGD2_PAIR(0x6f12, 0x0014),
	S5KGD2_PAIR(0x6f12, 0x0014), S5KGD2_PAIR(0x6f12, 0x0014), S5KGD2_PAIR(0x6f12, 0x0014),
	S5KGD2_PAIR(0x602a, 0x6be6), S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x6f12, 0x001e),
	S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x6f12, 0x001e),
	S5KGD2_PAIR(0x6f12, 0x001e), S5KGD2_PAIR(0x602a, 0x6bf6), S5KGD2_PAIR(0x6f12, 0x000f),
	S5KGD2_PAIR(0x6f12, 0x000f), S5KGD2_PAIR(0x6f12, 0x000f), S5KGD2_PAIR(0x6f12, 0x000f),
	S5KGD2_PAIR(0x6f12, 0x000f), S5KGD2_PAIR(0x6f12, 0x000f), S5KGD2_PAIR(0x602a, 0x6c06),
	S5KGD2_PAIR(0x6f12, 0x035d), S5KGD2_PAIR(0x6f12, 0x035d), S5KGD2_PAIR(0x6f12, 0x035d),
	S5KGD2_PAIR(0x6f12, 0x035d), S5KGD2_PAIR(0x6f12, 0x035d), S5KGD2_PAIR(0x6f12, 0x035d),
	S5KGD2_PAIR(0x602a, 0x6c16), S5KGD2_PAIR(0x6f12, 0x03ec), S5KGD2_PAIR(0x6f12, 0x03ec),
	S5KGD2_PAIR(0x6f12, 0x03ec), S5KGD2_PAIR(0x6f12, 0x03ec), S5KGD2_PAIR(0x6f12, 0x03ec),
	S5KGD2_PAIR(0x6f12, 0x03ec), S5KGD2_PAIR(0x602a, 0x6c26), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x6c36),
	S5KGD2_PAIR(0x6f12, 0x0050), S5KGD2_PAIR(0x6f12, 0x0050), S5KGD2_PAIR(0x6f12, 0x0050),
	S5KGD2_PAIR(0x6f12, 0x0050), S5KGD2_PAIR(0x6f12, 0x0050), S5KGD2_PAIR(0x6f12, 0x0050),
	S5KGD2_PAIR(0x602a, 0x6c46), S5KGD2_PAIR(0x6f12, 0x0046), S5KGD2_PAIR(0x6f12, 0x0046),
	S5KGD2_PAIR(0x6f12, 0x0046), S5KGD2_PAIR(0x6f12, 0x0046), S5KGD2_PAIR(0x6f12, 0x0046),
	S5KGD2_PAIR(0x6f12, 0x0046), S5KGD2_PAIR(0x602a, 0x6c56), S5KGD2_PAIR(0x6f12, 0x0138),
	S5KGD2_PAIR(0x6f12, 0x0138), S5KGD2_PAIR(0x6f12, 0x0138), S5KGD2_PAIR(0x6f12, 0x0138),
	S5KGD2_PAIR(0x6f12, 0x0138), S5KGD2_PAIR(0x6f12, 0x0138), S5KGD2_PAIR(0x602a, 0x6c66),
	S5KGD2_PAIR(0x6f12, 0x02d4), S5KGD2_PAIR(0x6f12, 0x02d4), S5KGD2_PAIR(0x6f12, 0x02d4),
	S5KGD2_PAIR(0x6f12, 0x02d4), S5KGD2_PAIR(0x6f12, 0x02d4), S5KGD2_PAIR(0x6f12, 0x02d4),
	S5KGD2_PAIR(0x602a, 0x6c76), S5KGD2_PAIR(0x6f12, 0x04c8), S5KGD2_PAIR(0x6f12, 0x04c8),
	S5KGD2_PAIR(0x6f12, 0x04c8), S5KGD2_PAIR(0x6f12, 0x04c8), S5KGD2_PAIR(0x6f12, 0x04c8),
	S5KGD2_PAIR(0x6f12, 0x04c8), S5KGD2_PAIR(0x602a, 0x6c86), S5KGD2_PAIR(0x6f12, 0x039c),
	S5KGD2_PAIR(0x6f12, 0x039c), S5KGD2_PAIR(0x6f12, 0x039c), S5KGD2_PAIR(0x6f12, 0x039c),
	S5KGD2_PAIR(0x6f12, 0x039c), S5KGD2_PAIR(0x6f12, 0x039c), S5KGD2_PAIR(0x602a, 0x6c96),
	S5KGD2_PAIR(0x6f12, 0x0690), S5KGD2_PAIR(0x6f12, 0x0690), S5KGD2_PAIR(0x6f12, 0x0690),
	S5KGD2_PAIR(0x6f12, 0x0690), S5KGD2_PAIR(0x6f12, 0x0690), S5KGD2_PAIR(0x6f12, 0x0690),
	S5KGD2_PAIR(0x602a, 0x6ca6), S5KGD2_PAIR(0x6f12, 0x0096), S5KGD2_PAIR(0x6f12, 0x0096),
	S5KGD2_PAIR(0x6f12, 0x0096), S5KGD2_PAIR(0x6f12, 0x0096), S5KGD2_PAIR(0x6f12, 0x0096),
	S5KGD2_PAIR(0x6f12, 0x0096), S5KGD2_PAIR(0x602a, 0x7520), S5KGD2_PAIR(0x6f12, 0x0100),
	S5KGD2_PAIR(0x602a, 0x7550), S5KGD2_PAIR(0x6f12, 0x0100), S5KGD2_PAIR(0x602a, 0x7580),
	S5KGD2_PAIR(0x6f12, 0x0101), S5KGD2_PAIR(0x602a, 0x77e0), S5KGD2_PAIR(0x6f12, 0x0100),
	S5KGD2_PAIR(0x602a, 0x84fe), S5KGD2_PAIR(0x6f12, 0xffff), S5KGD2_PAIR(0x602a, 0x850a),
	S5KGD2_PAIR(0x6f12, 0xffff), S5KGD2_PAIR(0x602a, 0x8550), S5KGD2_PAIR(0x6f12, 0x0000),
	S5KGD2_PAIR(0x6f12, 0x5ac0), S5KGD2_PAIR(0x602a, 0x8a00), S5KGD2_PAIR(0x6f12, 0x0001),
	S5KGD2_PAIR(0x602a, 0x8a10), S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x602a, 0x8a1e),
	S5KGD2_PAIR(0x6f12, 0x0080), S5KGD2_PAIR(0x6f12, 0x0008), S5KGD2_PAIR(0x602a, 0x8a26),
	S5KGD2_PAIR(0x6f12, 0x0008), S5KGD2_PAIR(0x602a, 0x8a3e), S5KGD2_PAIR(0x6f12, 0x03ff),
	S5KGD2_PAIR(0x602a, 0x8a44), S5KGD2_PAIR(0x6f12, 0x0080), S5KGD2_PAIR(0x602a, 0x8a68),
	S5KGD2_PAIR(0x6f12, 0x0200), S5KGD2_PAIR(0x602a, 0x8a6e), S5KGD2_PAIR(0x6f12, 0x1f38),
	S5KGD2_PAIR(0x6f12, 0x1f3f), S5KGD2_PAIR(0x6028, 0x2001), S5KGD2_PAIR(0x602a, 0xeefa),
	S5KGD2_PAIR(0x6f12, 0x0000), S5KGD2_PAIR(0x6f12, 0x0101), S5KGD2_PAIR(0x602a, 0xf180),
	S5KGD2_PAIR(0x6f12, 0x0001), S5KGD2_PAIR(0x6f12, 0x4000), S5KGD2_PAIR(0x6f12, 0x4000),
	S5KGD2_PAIR(0x6f12, 0x4000), S5KGD2_PAIR(0x6f12, 0x4000), S5KGD2_PAIR(0x6f12, 0x4000),
	S5KGD2_PAIR(0x6f12, 0x4000), S5KGD2_PAIR(0x6f12, 0x4000), S5KGD2_PAIR(0x6f12, 0x4000),
	S5KGD2_PAIR(0x6f12, 0x0c0d), S5KGD2_PAIR(0x6f12, 0x1011), S5KGD2_PAIR(0x6f12, 0x2a2b),
	S5KGD2_PAIR(0x6f12, 0x3637), S5KGD2_PAIR(0x6f12, 0x0a0b), S5KGD2_PAIR(0x6f12, 0x1617),
	S5KGD2_PAIR(0x6f12, 0x2c2d), S5KGD2_PAIR(0x6f12, 0x3031), S5KGD2_PAIR(0x6028, 0x4000),
	S5KGD2_PAIR(0x001e, 0x0204), S5KGD2_PAIR(0x0114, 0x0301), S5KGD2_PAIR(0x0118, 0x0001),
	S5KGD2_PAIR(0x011a, 0x0000), S5KGD2_PAIR(0x011c, 0x0100), S5KGD2_PAIR(0x0202, 0x0100),
	S5KGD2_PAIR(0x021e, 0x0000), S5KGD2_PAIR(0x0226, 0x0100), S5KGD2_PAIR(0x022c, 0x0100),
	S5KGD2_PAIR(0x0300, 0x0007), S5KGD2_PAIR(0x0302, 0x0001), S5KGD2_PAIR(0x0304, 0x0002),
	S5KGD2_PAIR(0x0306, 0x0092), S5KGD2_PAIR(0x0308, 0x000b), S5KGD2_PAIR(0x030a, 0x0001),
	S5KGD2_PAIR(0x030c, 0x0002), S5KGD2_PAIR(0x030e, 0x0002), S5KGD2_PAIR(0x0310, 0x00b6),
	S5KGD2_PAIR(0x0312, 0x0001), S5KGD2_PAIR(0x0340, 0x14a4), S5KGD2_PAIR(0x0342, 0x2710),
	S5KGD2_PAIR(0x0344, 0x0008), S5KGD2_PAIR(0x0346, 0x0008), S5KGD2_PAIR(0x0348, 0x19a7),
	S5KGD2_PAIR(0x034a, 0x134f), S5KGD2_PAIR(0x034c, 0x19a0), S5KGD2_PAIR(0x034e, 0x1340),
	S5KGD2_PAIR(0x0350, 0x0000), S5KGD2_PAIR(0x0352, 0x0000), S5KGD2_PAIR(0x0380, 0x0001),
	S5KGD2_PAIR(0x0382, 0x0001), S5KGD2_PAIR(0x0384, 0x0001), S5KGD2_PAIR(0x0386, 0x0001),
	S5KGD2_PAIR(0x0400, 0x1010), S5KGD2_PAIR(0x0408, 0x0100), S5KGD2_PAIR(0x040a, 0x0100),
	S5KGD2_PAIR(0x040c, 0x0000), S5KGD2_PAIR(0x0900, 0x0011), S5KGD2_PAIR(0x0b00, 0x0080),
	S5KGD2_PAIR(0x0b08, 0x0101), S5KGD2_PAIR(0x0b0e, 0x0000), S5KGD2_PAIR(0x0d00, 0x0101),
	S5KGD2_PAIR(0x0d02, 0x0101), S5KGD2_PAIR(0x0d04, 0x0102), S5KGD2_PAIR(0x0fe8, 0x4180),
	S5KGD2_PAIR(0x0ff4, 0x0000), S5KGD2_PAIR(0x623c, 0x8080), S5KGD2_PAIR(0x623e, 0x830d),
	S5KGD2_PAIR(0x6240, 0x0000), S5KGD2_PAIR(0xb606, 0x0400), S5KGD2_PAIR(0xf418, 0x001f),
	S5KGD2_PAIR(0xf41c, 0x4916), S5KGD2_PAIR(0xf482, 0x800d), S5KGD2_PAIR(0xf484, 0x0080),
	S5KGD2_PAIR(0xf496, 0x0200), S5KGD2_PAIR(0xf498, 0x06a3), S5KGD2_PAIR(0xf4a6, 0x001d),
	S5KGD2_PAIR(0xf4b2, 0x1c82),
};

struct s5kgd2 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5KGD2_NUM_SUPPLIES];
	struct regulator *afvdd;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct s5kgd2_mode *mode;
};

static inline struct s5kgd2 *to_s5kgd2(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5kgd2, sd);
}

static u64 s5kgd2_to_pixel_rate(s64 link_freq)
{
	return div_u64((u64)link_freq * 2 * S5KGD2_DATA_LANES,
		       S5KGD2_RGB_DEPTH);
}

/*
 * Write a packed table of 16-bit address/data register pairs. The vendor
 * tables are kept as compact packed arrays instead of hundreds of individual
 * cci_reg_sequence lines.
 */
static int s5kgd2_write_table(struct s5kgd2 *s5kgd2, const u32 *regs,
			      size_t num_regs)
{
	size_t i;
	int ret;

	for (i = 0; i < num_regs; i++) {
		u16 addr = regs[i] >> 16;
		u16 val = regs[i] & 0xffff;

		ret = cci_write(s5kgd2->regmap, CCI_REG16(addr), val, NULL);
		if (ret)
			return ret;
	}

	return 0;
}

static int s5kgd2_write_init(struct s5kgd2 *s5kgd2)
{
	int ret;

	ret = s5kgd2_write_table(s5kgd2, s5kgd2_init_regs_1,
				 ARRAY_SIZE(s5kgd2_init_regs_1));
	if (ret)
		return ret;

	/* Settling delay mandated by the vendor initialisation sequence. */
	usleep_range(30000, 31000);

	return s5kgd2_write_table(s5kgd2, s5kgd2_init_regs_2,
				  ARRAY_SIZE(s5kgd2_init_regs_2));
}

static int s5kgd2_write_mode(struct s5kgd2 *s5kgd2,
			     const struct s5kgd2_mode *mode)
{
	if (mode != &s5kgd2_modes[0])
		return -EINVAL;

	return s5kgd2_write_table(s5kgd2, s5kgd2_mode_0_regs,
				  ARRAY_SIZE(s5kgd2_mode_0_regs));
}

static int s5kgd2_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5kgd2 *s5kgd2 =
		container_of(ctrl->handler, struct s5kgd2, ctrl_handler);
	const struct s5kgd2_mode *mode = s5kgd2->mode;
	s64 exposure_max;
	int ret;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Update max exposure while meeting expected vblanking */
		exposure_max = mode->height + ctrl->val - S5KGD2_EXPOSURE_MARGIN;
		ret = __v4l2_ctrl_modify_range(s5kgd2->exposure,
					       s5kgd2->exposure->minimum,
					       exposure_max,
					       s5kgd2->exposure->step,
					       s5kgd2->exposure->default_value);
		if (ret)
			return ret;
		break;
	}

	/* V4L2 controls are applied when sensor is powered up for streaming */
	if (!pm_runtime_get_if_active(s5kgd2->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5kgd2->regmap, S5KGD2_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5kgd2->regmap, S5KGD2_REG_AGAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5kgd2->regmap, S5KGD2_REG_VTS,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5kgd2->regmap, S5KGD2_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s5kgd2->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5kgd2_ctrl_ops = {
	.s_ctrl = s5kgd2_set_ctrl,
};

static int s5kgd2_init_controls(struct s5kgd2 *s5kgd2)
{
	const struct s5kgd2_mode *mode = s5kgd2->mode;
	struct v4l2_ctrl_handler *ctrl_hdlr = &s5kgd2->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	s64 pixel_rate, hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 8);

	s5kgd2->link_freq =
		v4l2_ctrl_new_int_menu(ctrl_hdlr, &s5kgd2_ctrl_ops,
				       V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(s5kgd2_link_freqs) - 1, 0,
				       s5kgd2_link_freqs);
	if (s5kgd2->link_freq)
		s5kgd2->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	pixel_rate = s5kgd2_to_pixel_rate(s5kgd2_link_freqs[0]);
	s5kgd2->pixel_rate =
		v4l2_ctrl_new_std(ctrl_hdlr, &s5kgd2_ctrl_ops,
				  V4L2_CID_PIXEL_RATE, 0, pixel_rate,
				  1, pixel_rate);

	hblank = mode->hts - mode->width;
	s5kgd2->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &s5kgd2_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank,
					   1, hblank);
	if (s5kgd2->hblank)
		s5kgd2->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	s5kgd2->vblank =
		v4l2_ctrl_new_std(ctrl_hdlr, &s5kgd2_ctrl_ops,
				  V4L2_CID_VBLANK, vblank,
				  S5KGD2_VTS_MAX - mode->height, 1, vblank);

	v4l2_ctrl_new_std(ctrl_hdlr, &s5kgd2_ctrl_ops,
			  V4L2_CID_ANALOGUE_GAIN, S5KGD2_AGAIN_MIN,
			  S5KGD2_AGAIN_MAX, 1, S5KGD2_AGAIN_DEFAULT);

	exposure_max = mode->vts - S5KGD2_EXPOSURE_MARGIN;
	s5kgd2->exposure =
		v4l2_ctrl_new_std(ctrl_hdlr, &s5kgd2_ctrl_ops,
				  V4L2_CID_EXPOSURE, S5KGD2_EXPOSURE_MIN,
				  exposure_max, 1,
				  S5KGD2_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &s5kgd2_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5kgd2_test_pattern_menu) - 1,
				     0, 0, s5kgd2_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(s5kgd2->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &s5kgd2_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}

	s5kgd2->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int s5kgd2_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5kgd2 *s5kgd2 = to_s5kgd2(sd);
	struct device *dev = s5kgd2->dev;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = s5kgd2_write_init(s5kgd2);
	if (ret)
		goto error;

	ret = s5kgd2_write_mode(s5kgd2, s5kgd2->mode);
	if (ret)
		goto error;

	ret = __v4l2_ctrl_handler_setup(&s5kgd2->ctrl_handler);
	if (ret)
		goto error;

	ret = cci_write(s5kgd2->regmap, S5KGD2_REG_PAGE_SELECT,
			S5KGD2_PAGE_4000, NULL);
	if (ret)
		goto error;

	ret = cci_write(s5kgd2->regmap, S5KGD2_REG_STREAMING,
			S5KGD2_STREAMING_ON, NULL);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(dev);

	return ret;
}

static int s5kgd2_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5kgd2 *s5kgd2 = to_s5kgd2(sd);
	struct device *dev = s5kgd2->dev;
	int ret = 0;

	cci_write(s5kgd2->regmap, S5KGD2_REG_PAGE_SELECT, S5KGD2_PAGE_4000,
		  &ret);
	cci_write(s5kgd2->regmap, S5KGD2_REG_STREAMING,
		  S5KGD2_STREAMING_OFF, &ret);
	if (ret)
		dev_err(dev, "failed to stop streaming: %d\n", ret);

	/* Vendor standby delay after disabling streaming. */
	usleep_range(30000, 31000);

	pm_runtime_put_autosuspend(dev);

	return ret;
}

static int s5kgd2_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;

	return 0;
}

static int s5kgd2_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5kgd2_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = s5kgd2_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5kgd2_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static void s5kgd2_fill_format(const struct s5kgd2_mode *mode,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5kgd2_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	const struct s5kgd2_mode *mode = &s5kgd2_modes[0];

	s5kgd2_fill_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int s5kgd2_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	if (sel->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5KGD2_WIDTH;
		sel->r.height = S5KGD2_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5kgd2_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	s5kgd2_fill_format(&s5kgd2_modes[0],
			   v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops s5kgd2_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5kgd2_pad_ops = {
	.set_fmt = s5kgd2_set_fmt,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5kgd2_get_selection,
	.enum_mbus_code = s5kgd2_enum_mbus_code,
	.enum_frame_size = s5kgd2_enum_frame_size,
	.enable_streams = s5kgd2_enable_streams,
	.disable_streams = s5kgd2_disable_streams,
};

static const struct v4l2_subdev_ops s5kgd2_subdev_ops = {
	.video = &s5kgd2_video_ops,
	.pad = &s5kgd2_pad_ops,
};

static int s5kgd2_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int s5kgd2_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops s5kgd2_internal_ops = {
	.open = s5kgd2_open,
	.close = s5kgd2_close,
	.init_state = s5kgd2_init_state,
};

static const struct media_entity_operations s5kgd2_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5kgd2_identify_sensor(struct s5kgd2 *s5kgd2)
{
	struct device *dev = s5kgd2->dev;
	u64 val;
	int ret;

	ret = cci_write(s5kgd2->regmap, S5KGD2_REG_TOP_PAGE, 0x4000, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to select page\n");

	ret = cci_write(s5kgd2->regmap, S5KGD2_REG_PAGE_SELECT,
			S5KGD2_PAGE_4000, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to select page\n");

	ret = cci_read(s5kgd2->regmap, S5KGD2_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip ID\n");

	if (val != S5KGD2_CHIP_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip ID 0x%04llx, expected 0x%04x\n",
				     val, S5KGD2_CHIP_ID);

	return 0;
}

static int s5kgd2_check_hwcfg(struct s5kgd2 *s5kgd2)
{
	struct device *dev = s5kgd2->dev;
	struct fwnode_handle *fwnode = dev_fwnode(dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus = {
			.mipi_csi2 = {
				.num_data_lanes = S5KGD2_DATA_LANES,
			},
		},
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5KGD2_DATA_LANES) {
		dev_err(dev, "invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5kgd2_link_freqs,
				       ARRAY_SIZE(s5kgd2_link_freqs),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5kgd2_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgd2 *s5kgd2 = to_s5kgd2(sd);
	int ret;

	ret = regulator_bulk_enable(S5KGD2_NUM_SUPPLIES, s5kgd2->supplies);
	if (ret)
		return ret;

	usleep_range(1000, 2000);

	if (s5kgd2->afvdd) {
		ret = regulator_enable(s5kgd2->afvdd);
		if (ret)
			goto disable_regulators;
	}

	ret = clk_prepare_enable(s5kgd2->mclk);
	if (ret)
		goto disable_afvdd;

	/* Vendor MCLK stabilisation delay before releasing reset. */
	usleep_range(5000, 6000);

	gpiod_set_value_cansleep(s5kgd2->reset_gpio, 0);
	usleep_range(10000, 12000);

	return 0;

disable_afvdd:
	if (s5kgd2->afvdd)
		regulator_disable(s5kgd2->afvdd);
disable_regulators:
	regulator_bulk_disable(S5KGD2_NUM_SUPPLIES, s5kgd2->supplies);

	return ret;
}

static int s5kgd2_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgd2 *s5kgd2 = to_s5kgd2(sd);

	gpiod_set_value_cansleep(s5kgd2->reset_gpio, 1);
	clk_disable_unprepare(s5kgd2->mclk);

	if (s5kgd2->afvdd)
		regulator_disable(s5kgd2->afvdd);

	regulator_bulk_disable(S5KGD2_NUM_SUPPLIES, s5kgd2->supplies);
	usleep_range(1000, 2000);

	return 0;
}

static int s5kgd2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5kgd2 *s5kgd2;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5kgd2 = devm_kzalloc(dev, sizeof(*s5kgd2), GFP_KERNEL);
	if (!s5kgd2)
		return -ENOMEM;

	s5kgd2->dev = dev;
	v4l2_i2c_subdev_init(&s5kgd2->sd, client, &s5kgd2_subdev_ops);

	s5kgd2->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5kgd2->regmap))
		return dev_err_probe(dev, PTR_ERR(s5kgd2->regmap),
				     "failed to init CCI regmap\n");

	s5kgd2->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s5kgd2->mclk))
		return dev_err_probe(dev, PTR_ERR(s5kgd2->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5kgd2->mclk);
	if (freq != S5KGD2_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "unsupported MCLK frequency %lu Hz, expected %u Hz\n",
				     freq, S5KGD2_MCLK_FREQ);

	ret = s5kgd2_check_hwcfg(s5kgd2);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to check HW configuration\n");

	s5kgd2->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(s5kgd2->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s5kgd2->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < S5KGD2_NUM_SUPPLIES; i++)
		s5kgd2->supplies[i].supply = s5kgd2_supply_names[i];

	ret = devm_regulator_bulk_get(dev, S5KGD2_NUM_SUPPLIES,
				      s5kgd2->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	s5kgd2->afvdd = devm_regulator_get_optional(dev, "afvdd");
	if (IS_ERR(s5kgd2->afvdd)) {
		ret = PTR_ERR(s5kgd2->afvdd);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret,
					     "failed to get afvdd regulator\n");
		s5kgd2->afvdd = NULL;
	}

	ret = s5kgd2_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = s5kgd2_identify_sensor(s5kgd2);
	if (ret)
		goto power_off;

	s5kgd2->mode = &s5kgd2_modes[0];
	ret = s5kgd2_init_controls(s5kgd2);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto power_off;
	}

	s5kgd2->sd.state_lock = s5kgd2->ctrl_handler.lock;
	s5kgd2->sd.internal_ops = &s5kgd2_internal_ops;
	s5kgd2->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5kgd2->sd.entity.ops = &s5kgd2_subdev_entity_ops;
	s5kgd2->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5kgd2->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5kgd2->sd.entity, 1, &s5kgd2->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init media entity pads\n");
		goto free_controls;
	}

	ret = v4l2_subdev_init_finalize(&s5kgd2->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init V4L2 subdev\n");
		goto cleanup_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s5kgd2->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register V4L2 subdev\n");
		goto disable_pm;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	dev_dbg(dev, "S5KGD2 sensor detected (chip ID 0x%04x)\n",
		S5KGD2_CHIP_ID);

	return 0;

disable_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&s5kgd2->sd);
cleanup_entity:
	media_entity_cleanup(&s5kgd2->sd.entity);
free_controls:
	v4l2_ctrl_handler_free(s5kgd2->sd.ctrl_handler);
power_off:
	s5kgd2_power_off(dev);

	return ret;
}

static void s5kgd2_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	media_entity_cleanup(&sd->entity);

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);

	if (!pm_runtime_status_suspended(dev)) {
		s5kgd2_power_off(dev);
		pm_runtime_set_suspended(dev);
	}
}

static const struct dev_pm_ops s5kgd2_pm_ops = {
	SET_RUNTIME_PM_OPS(s5kgd2_power_off, s5kgd2_power_on, NULL)
};

static const struct of_device_id s5kgd2_of_match[] = {
	{ .compatible = "samsung,s5kgd2" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5kgd2_of_match);

static struct i2c_driver s5kgd2_i2c_driver = {
	.driver = {
		.name = "s5kgd2",
		.pm = pm_ptr(&s5kgd2_pm_ops),
		.of_match_table = s5kgd2_of_match,
	},
	.probe = s5kgd2_probe,
	.remove = s5kgd2_remove,
};

module_i2c_driver(s5kgd2_i2c_driver);

MODULE_AUTHOR("Stanislav Zaikin <zstaseg@gmail.com>");
MODULE_DESCRIPTION("Samsung S5KGD2 32 MP 10-bit RAW MIPI CSI-2 sensor driver");
MODULE_LICENSE("GPL");
