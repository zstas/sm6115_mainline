// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5KHM2 108 MP 10-bit RAW MIPI CSI-2 sensor driver
 *
 * The sensor is controlled through a 16-bit address/data CCI interface.
 * It supports the 4000x3000 3x3-binned RAW10 mode and the full 12000x9000
 * RAW10 mode, output over a 3-lane MIPI C-PHY link.
 *
 * Register tables are extracted from the taoyao vendor sensor module
 * (com.qti.sensormodule.taoyao_ofilm_s5khm2_wide.bin). The vendor module
 * describes a 19.2 MHz MCLK, 3-lane C-PHY operation and OP PLL settings
 * giving 899.2 MHz for the binned mode and 1004.8 MHz for the full-
 * resolution mode.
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
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "s5khm2-regs.h"

#define S5KHM2_LINK_FREQ_BINNED		899200000LL
#define S5KHM2_LINK_FREQ_FULL		1004800000LL
#define S5KHM2_MCLK_FREQ		19200000
#define S5KHM2_DATA_LANES		3
#define S5KHM2_CPHY_CONST		7
#define S5KHM2_RGB_DEPTH		10

#define S5KHM2_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5KHM2_CHIP_ID			0x1ad2

#define S5KHM2_REG_STREAMING_ON		CCI_REG16(0x0100)
#define S5KHM2_STREAMING_ON		0x0103
#define S5KHM2_REG_STREAMING_OFF	CCI_REG8(0x0100)
#define S5KHM2_REG_FRAME_COUNT		CCI_REG8(0x0005)
#define S5KHM2_FRAME_COUNT_STANDBY	0xff
#define S5KHM2_STANDBY_POLL_ITERS	20

#define S5KHM2_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5KHM2_REG_AGAIN		CCI_REG16(0x0204)
#define S5KHM2_REG_VTS			CCI_REG16(0x0340)
#define S5KHM2_REG_HTS			CCI_REG16(0x0342)
#define S5KHM2_REG_TEST_PATTERN		CCI_REG16(0x0600)

/* Analogue gain: linear, register value = real gain * 32 (1x..40x) */
#define S5KHM2_AGAIN_MIN		0x0020
#define S5KHM2_AGAIN_MAX		0x0500
#define S5KHM2_AGAIN_DEFAULT		S5KHM2_AGAIN_MIN

#define S5KHM2_EXPOSURE_MIN		6
#define S5KHM2_EXPOSURE_MARGIN		8
#define S5KHM2_EXPOSURE_DEFAULT		0x0100
#define S5KHM2_VTS_MAX			0xffff

#define S5KHM2_NATIVE_WIDTH		12000
#define S5KHM2_NATIVE_HEIGHT		9000

#define S5KHM2_NUM_SUPPLIES		3

static const s64 s5khm2_link_freqs[] = {
	S5KHM2_LINK_FREQ_BINNED,
	S5KHM2_LINK_FREQ_FULL,
};

static const char * const s5khm2_supply_names[S5KHM2_NUM_SUPPLIES] = {
	"vddd",
	"vdda",
	"vddio",
};

static const char * const s5khm2_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Fade To Grey Color Bars",
	"PN9",
};

struct s5khm2_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 link_freq_index;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

static const struct s5khm2_mode s5khm2_modes[] = {
	{
		.width = 4000,
		.height = 3000,
		.hts = 14672,
		.vts = 3632,
		.link_freq_index = 0,
		.regs = s5khm2_binned_regs,
		.num_regs = ARRAY_SIZE(s5khm2_binned_regs),
	},
	{
		.width = S5KHM2_NATIVE_WIDTH,
		.height = S5KHM2_NATIVE_HEIGHT,
		.hts = 16632,
		.vts = 9620,
		.link_freq_index = 1,
		.regs = s5khm2_full_regs,
		.num_regs = ARRAY_SIZE(s5khm2_full_regs),
	},
};

struct s5khm2 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[S5KHM2_NUM_SUPPLIES];
	struct regulator *afvdd;

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct s5khm2_mode *mode;
};

static inline struct s5khm2 *to_s5khm2(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5khm2, sd);
}

/* MIPI CSI-2 C-PHY: pixel_rate = link_freq * 2 * lanes * 16 / (7 * bpp) */
static u64 s5khm2_to_pixel_rate(u32 f_index)
{
	u64 link_freq = s5khm2_link_freqs[f_index];

	return div_u64(link_freq * 2 * S5KHM2_DATA_LANES * 16,
		       S5KHM2_CPHY_CONST * S5KHM2_RGB_DEPTH);
}

static int s5khm2_write_init(struct s5khm2 *s5khm2)
{
	int ret;

	ret = cci_multi_reg_write(s5khm2->regmap, s5khm2_init_regs_1,
				  ARRAY_SIZE(s5khm2_init_regs_1), NULL);
	if (ret)
		return ret;

	usleep_range(8000, 9000);

	ret = cci_multi_reg_write(s5khm2->regmap, s5khm2_init_regs_2,
				  ARRAY_SIZE(s5khm2_init_regs_2), NULL);
	if (ret)
		return ret;

	usleep_range(10000, 11000);

	ret = cci_multi_reg_write(s5khm2->regmap, s5khm2_init_regs_3,
				  ARRAY_SIZE(s5khm2_init_regs_3), NULL);
	if (ret)
		return ret;

	usleep_range(10000, 11000);

	return cci_multi_reg_write(s5khm2->regmap, s5khm2_init_regs_4,
				   ARRAY_SIZE(s5khm2_init_regs_4), NULL);
}

static int s5khm2_write_mode(struct s5khm2 *s5khm2,
			     const struct s5khm2_mode *mode)
{
	return cci_multi_reg_write(s5khm2->regmap, mode->regs,
				   mode->num_regs, NULL);
}

static int s5khm2_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5khm2 *s5khm2 = to_s5khm2(sd);
	int ret;

	/*
	 * Vendor power-up order: RESET low, MCLK, VDIG, VANA, VIO,
	 * then release RESET after 13 ms.
	 */
	gpiod_set_value_cansleep(s5khm2->reset_gpio, 1);
	usleep_range(1000, 1500);

	ret = clk_prepare_enable(s5khm2->mclk);
	if (ret)
		return ret;
	usleep_range(1000, 1500);

	ret = regulator_enable(s5khm2->supplies[0].consumer);
	if (ret)
		goto err_clk;
	usleep_range(1000, 1500);

	ret = regulator_enable(s5khm2->supplies[1].consumer);
	if (ret)
		goto err_vddd;
	usleep_range(1000, 1500);

	ret = regulator_enable(s5khm2->supplies[2].consumer);
	if (ret)
		goto err_vdda;
	usleep_range(1000, 1500);

	/* The vendor sensor sequence leaves the actuator rail to the actuator. */
	if (s5khm2->afvdd) {
		ret = regulator_enable(s5khm2->afvdd);
		if (ret)
			goto err_vddio;
	}

	gpiod_set_value_cansleep(s5khm2->reset_gpio, 0);
	usleep_range(13000, 14000);

	return 0;

err_vddio:
	regulator_disable(s5khm2->supplies[2].consumer);
err_vdda:
	regulator_disable(s5khm2->supplies[1].consumer);
err_vddd:
	regulator_disable(s5khm2->supplies[0].consumer);
err_clk:
	clk_disable_unprepare(s5khm2->mclk);

	return ret;
}

static int s5khm2_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5khm2 *s5khm2 = to_s5khm2(sd);

	/* Vendor power-down order: MCLK, RESET, VIO, VANA, VDIG. */
	clk_disable_unprepare(s5khm2->mclk);
	usleep_range(1000, 1500);

	gpiod_set_value_cansleep(s5khm2->reset_gpio, 1);
	usleep_range(1000, 1500);

	if (s5khm2->afvdd)
		regulator_disable(s5khm2->afvdd);

	regulator_disable(s5khm2->supplies[2].consumer);
	usleep_range(1000, 1500);

	regulator_disable(s5khm2->supplies[1].consumer);
	usleep_range(1000, 1500);

	regulator_disable(s5khm2->supplies[0].consumer);
	usleep_range(1000, 1500);

	return 0;
}

static int s5khm2_identify_sensor(struct s5khm2 *s5khm2)
{
	u64 val;
	int ret;

	ret = cci_read(s5khm2->regmap, S5KHM2_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(s5khm2->dev, ret,
				     "failed to read chip ID\n");

	if (val != S5KHM2_CHIP_ID)
		return dev_err_probe(s5khm2->dev, -ENODEV,
				     "unexpected chip ID 0x%04llx, expected 0x%04x\n",
				     val, S5KHM2_CHIP_ID);

	return 0;
}

static int s5khm2_check_hwcfg(struct device *dev)
{
	struct fwnode_handle *fwnode = dev_fwnode(dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_CPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return dev_err_probe(dev, -EINVAL, "no endpoint found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse endpoint\n");

	if (bus_cfg.bus_type != V4L2_MBUS_CSI2_CPHY) {
		dev_err(dev, "unsupported bus type %u, expected C-PHY\n",
			bus_cfg.bus_type);
		ret = -EINVAL;
		goto out;
	}

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5KHM2_DATA_LANES) {
		dev_err(dev, "invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5khm2_link_freqs,
				       ARRAY_SIZE(s5khm2_link_freqs),
				       &freq_bitmap);

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int s5khm2_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5khm2 *s5khm2 =
		container_of(ctrl->handler, struct s5khm2, ctrl_handler);
	const struct s5khm2_mode *mode = s5khm2->mode;
	s64 exposure_max;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val -
			       S5KHM2_EXPOSURE_MARGIN;
		ret = __v4l2_ctrl_modify_range(s5khm2->exposure,
					       s5khm2->exposure->minimum,
					       exposure_max,
					       s5khm2->exposure->step,
					       s5khm2->exposure->default_value);
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(s5khm2->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5khm2->regmap, S5KHM2_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5khm2->regmap, S5KHM2_REG_AGAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5khm2->regmap, S5KHM2_REG_VTS,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(s5khm2->regmap, S5KHM2_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(s5khm2->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5khm2_ctrl_ops = {
	.s_ctrl = s5khm2_s_ctrl,
};

static int s5khm2_init_controls(struct s5khm2 *s5khm2)
{
	const struct s5khm2_mode *mode = s5khm2->mode;
	struct v4l2_ctrl_handler *hdlr = &s5khm2->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	s64 pixel_rate, hblank, vblank_min, vblank_def, vblank_max, exp_max;
	int ret;

	ret = v4l2_fwnode_device_parse(s5khm2->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdlr, 9);

	s5khm2->link_freq =
		v4l2_ctrl_new_int_menu(hdlr, NULL, V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(s5khm2_link_freqs) - 1, 0,
				       s5khm2_link_freqs);

	pixel_rate = s5khm2_to_pixel_rate(mode->link_freq_index);
	s5khm2->pixel_rate = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_PIXEL_RATE,
					      0, pixel_rate, 1, pixel_rate);

	hblank = mode->hts - mode->width;
	s5khm2->hblank = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);

	vblank_min = mode->vts - mode->height;
	vblank_def = vblank_min;
	vblank_max = S5KHM2_VTS_MAX - mode->height;
	s5khm2->vblank = v4l2_ctrl_new_std(hdlr, &s5khm2_ctrl_ops,
					   V4L2_CID_VBLANK, vblank_min,
					   vblank_max, 1, vblank_def);

	exp_max = mode->vts - S5KHM2_EXPOSURE_MARGIN;
	s5khm2->exposure = v4l2_ctrl_new_std(hdlr, &s5khm2_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5KHM2_EXPOSURE_MIN, exp_max, 1,
					     S5KHM2_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdlr, &s5khm2_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5KHM2_AGAIN_MIN, S5KHM2_AGAIN_MAX, 1,
			  S5KHM2_AGAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdlr, &s5khm2_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5khm2_test_pattern_menu) - 1,
				     0, 0, s5khm2_test_pattern_menu);

	ret = v4l2_ctrl_new_fwnode_properties(hdlr, &s5khm2_ctrl_ops, &props);
	if (ret) {
		v4l2_ctrl_handler_free(hdlr);
		return ret;
	}

	if (hdlr->error) {
		ret = hdlr->error;
		v4l2_ctrl_handler_free(hdlr);
		return ret;
	}

	if (s5khm2->link_freq)
		s5khm2->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	if (s5khm2->hblank)
		s5khm2->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5khm2->sd.ctrl_handler = hdlr;

	return 0;
}

static int s5khm2_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5khm2 *s5khm2 = to_s5khm2(sd);
	struct device *dev = s5khm2->dev;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	ret = s5khm2_write_init(s5khm2);
	if (ret)
		goto err_pm;

	ret = s5khm2_write_mode(s5khm2, s5khm2->mode);
	if (ret)
		goto err_pm;

	ret = __v4l2_ctrl_handler_setup(&s5khm2->ctrl_handler);
	if (ret)
		goto err_pm;

	ret = cci_write(s5khm2->regmap, S5KHM2_REG_STREAMING_ON,
			S5KHM2_STREAMING_ON, NULL);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	dev_err(dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(dev);

	return ret;
}

static int s5khm2_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5khm2 *s5khm2 = to_s5khm2(sd);
	struct device *dev = s5khm2->dev;
	u64 val;
	int ret;
	int i;

	ret = cci_write(s5khm2->regmap, S5KHM2_REG_STREAMING_OFF, 0, NULL);
	if (ret) {
		dev_err(dev, "failed to stop streaming: %d\n", ret);
		goto out;
	}

	for (i = 0; i < S5KHM2_STANDBY_POLL_ITERS; i++) {
		usleep_range(10000, 11000);
		ret = cci_read(s5khm2->regmap, S5KHM2_REG_FRAME_COUNT,
			       &val, NULL);
		if (!ret && val == S5KHM2_FRAME_COUNT_STANDBY)
			break;
	}

	if (i == S5KHM2_STANDBY_POLL_ITERS)
		dev_warn(dev, "timed out waiting for standby\n");

out:
	pm_runtime_put_autosuspend(dev);

	return ret;
}

static int s5khm2_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index != 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;

	return 0;
}

static int s5khm2_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->code != MEDIA_BUS_FMT_SGRBG10_1X10 ||
	    fse->index >= ARRAY_SIZE(s5khm2_modes))
		return -EINVAL;

	fse->min_width = s5khm2_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = s5khm2_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static void s5khm2_fill_format(const struct s5khm2_mode *mode,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5khm2_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct s5khm2 *s5khm2 = to_s5khm2(sd);
	const struct s5khm2_mode *mode = &s5khm2_modes[0];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(s5khm2_modes); i++) {
		if (fmt->format.width == s5khm2_modes[i].width &&
		    fmt->format.height == s5khm2_modes[i].height) {
			mode = &s5khm2_modes[i];
			break;
		}
	}

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		s64 pixel_rate = s5khm2_to_pixel_rate(mode->link_freq_index);
		s64 hblank = mode->hts - mode->width;
		s64 vblank_min = mode->vts - mode->height;
		s64 exp_max = mode->vts - S5KHM2_EXPOSURE_MARGIN;

		s5khm2->mode = mode;
		__v4l2_ctrl_s_ctrl(s5khm2->link_freq, mode->link_freq_index);
		__v4l2_ctrl_modify_range(s5khm2->pixel_rate, 0, pixel_rate, 1,
					 pixel_rate);
		__v4l2_ctrl_modify_range(s5khm2->hblank, hblank, hblank, 1,
					 hblank);
		__v4l2_ctrl_modify_range(s5khm2->vblank, vblank_min,
					 S5KHM2_VTS_MAX - mode->height, 1,
					 vblank_min);
		__v4l2_ctrl_modify_range(s5khm2->exposure,
					 S5KHM2_EXPOSURE_MIN, exp_max, 1,
					 S5KHM2_EXPOSURE_DEFAULT);
	}

	s5khm2_fill_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int s5khm2_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = S5KHM2_NATIVE_WIDTH;
		sel->r.height = S5KHM2_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5khm2_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	s5khm2_fill_format(&s5khm2_modes[0],
			   v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops s5khm2_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5khm2_pad_ops = {
	.enum_mbus_code = s5khm2_enum_mbus_code,
	.enum_frame_size = s5khm2_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5khm2_set_fmt,
	.get_selection = s5khm2_get_selection,
	.enable_streams = s5khm2_enable_streams,
	.disable_streams = s5khm2_disable_streams,
};

static const struct v4l2_subdev_ops s5khm2_subdev_ops = {
	.video = &s5khm2_video_ops,
	.pad = &s5khm2_pad_ops,
};

static int s5khm2_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int s5khm2_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops s5khm2_internal_ops = {
	.open = s5khm2_open,
	.close = s5khm2_close,
	.init_state = s5khm2_init_state,
};

static const struct media_entity_operations s5khm2_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5khm2_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5khm2 *s5khm2;
	unsigned long freq;
	unsigned int i;
	int ret;

	s5khm2 = devm_kzalloc(dev, sizeof(*s5khm2), GFP_KERNEL);
	if (!s5khm2)
		return -ENOMEM;

	s5khm2->dev = dev;
	v4l2_i2c_subdev_init(&s5khm2->sd, client, &s5khm2_subdev_ops);

	s5khm2->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5khm2->regmap))
		return dev_err_probe(dev, PTR_ERR(s5khm2->regmap),
				     "failed to init CCI regmap\n");

	s5khm2->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s5khm2->mclk))
		return dev_err_probe(dev, PTR_ERR(s5khm2->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(s5khm2->mclk);
	if (freq != S5KHM2_MCLK_FREQ)
		return dev_err_probe(dev, -EINVAL,
				     "unsupported MCLK frequency %lu Hz, expected %u Hz\n",
				     freq, S5KHM2_MCLK_FREQ);

	ret = s5khm2_check_hwcfg(dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to check HW configuration\n");

	s5khm2->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s5khm2->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s5khm2->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < S5KHM2_NUM_SUPPLIES; i++)
		s5khm2->supplies[i].supply = s5khm2_supply_names[i];

	ret = devm_regulator_bulk_get(dev, S5KHM2_NUM_SUPPLIES,
				      s5khm2->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	s5khm2->afvdd = devm_regulator_get_optional(dev, "afvdd");
	if (IS_ERR(s5khm2->afvdd)) {
		ret = PTR_ERR(s5khm2->afvdd);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret,
					     "failed to get afvdd regulator\n");
		s5khm2->afvdd = NULL;
	}

	ret = s5khm2_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = s5khm2_identify_sensor(s5khm2);
	if (ret)
		goto err_power_off;

	s5khm2->mode = &s5khm2_modes[0];
	ret = s5khm2_init_controls(s5khm2);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto err_power_off;
	}

	s5khm2->sd.state_lock = s5khm2->ctrl_handler.lock;
	s5khm2->sd.internal_ops = &s5khm2_internal_ops;
	s5khm2->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5khm2->sd.entity.ops = &s5khm2_subdev_entity_ops;
	s5khm2->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5khm2->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5khm2->sd.entity, 1, &s5khm2->pad);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init media entity pads\n");
		goto err_controls;
	}

	ret = v4l2_subdev_init_finalize(&s5khm2->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init V4L2 subdev\n");
		goto err_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s5khm2->sd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register V4L2 subdev\n");
		goto err_pm;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	dev_dbg(dev, "S5KHM2 sensor detected (chip ID 0x%04x)\n",
		S5KHM2_CHIP_ID);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
err_entity:
	media_entity_cleanup(&s5khm2->sd.entity);
err_controls:
	v4l2_ctrl_handler_free(&s5khm2->ctrl_handler);
err_power_off:
	s5khm2_power_off(dev);

	return ret;
}

static void s5khm2_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);

	if (!pm_runtime_status_suspended(dev)) {
		s5khm2_power_off(dev);
		pm_runtime_set_suspended(dev);
	}
}

static const struct dev_pm_ops s5khm2_pm_ops = {
	SET_RUNTIME_PM_OPS(s5khm2_power_off, s5khm2_power_on, NULL)
};

static const struct of_device_id s5khm2_of_match[] = {
	{ .compatible = "samsung,s5khm2" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5khm2_of_match);

static struct i2c_driver s5khm2_i2c_driver = {
	.driver = {
		.name = "s5khm2",
		.pm = pm_ptr(&s5khm2_pm_ops),
		.of_match_table = s5khm2_of_match,
	},
	.probe = s5khm2_probe,
	.remove = s5khm2_remove,
};

module_i2c_driver(s5khm2_i2c_driver);

MODULE_AUTHOR("Stanislav Zaikin <zstaseg@gmail.com>");
MODULE_DESCRIPTION("Samsung S5KHM2 108 MP 10-bit RAW sensor driver");
MODULE_LICENSE("GPL");
