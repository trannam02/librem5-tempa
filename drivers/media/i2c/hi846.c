// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2020 Purism SPC

#include <asm/unaligned.h>
#include <linux/acpi.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of_gpio.h>
#include <linux/of_graph.h>
#include <linux/regulator/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/pm.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define HI846_LINK_FREQ_437MHZ		437000000ULL
#define HI846_DATA_LANES		4
#define HI846_RGB_DEPTH			10

#define DEFAULT_FPS			15

#define HI846_REG_CHIP_ID_L		0x0f16
#define HI846_REG_CHIP_ID_H		0x0f17
#define HI846_CHIP_ID_L			0x46
#define HI846_CHIP_ID_H			0x08

/* Digital gain controls from sensor */
#define HI846_REG_MWB_GR_GAIN_H		0x0078
#define HI846_REG_MWB_GR_GAIN_L		0x0079
#define HI846_REG_MWB_GB_GAIN_H		0x007a
#define HI846_REG_MWB_GB_GAIN_L		0x007b
#define HI846_REG_MWB_R_GAIN_H		0x007c
#define HI846_REG_MWB_R_GAIN_L		0x007d
#define HI846_REG_MWB_B_GAIN_H		0x007e
#define HI846_REG_MWB_B_GAIN_L		0x007f
#define HI846_DGTL_GAIN_MIN		0
#define HI846_DGTL_GAIN_MAX		8191
#define HI846_DGTL_GAIN_STEP		1
#define HI846_DGTL_GAIN_DEFAULT		256

/* Analog gain controls from sensor */
#define HI846_REG_ANALOG_GAIN		0x0077 /* 0x0076 ? */
#define HI846_ANAL_GAIN_MIN		0
#define HI846_ANAL_GAIN_MAX		240
#define HI846_ANAL_GAIN_STEP		8

/* Test Pattern Control */
#define HI846_REG_ISP			0X0a05
#define HI846_REG_ISP_TPG_EN		0x01
#define HI846_REG_TEST_PATTERN		0x020a /* 1-9 */

/* ISP Common */
#define HI846_REG_MODE_SELECT		0x0a00
#define HI846_MODE_STANDBY		0x00
#define HI846_MODE_STREAMING		0x01


enum {
	HI846_LINK_FREQ_437MHZ_INDEX,
};

/* hi846_res */
struct hi846_mode {
	/* Frame width in pixels */
	u32 width;

	/* Frame height in pixels */
	u32 height;

	/* Link frequency needed for this resolution */
	u32 link_freq_index;
};

#define to_hi846(_sd) container_of(_sd, struct hi846, sd)

static const char * const hi846_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"100% Colour Bars",
	"Fade To Grey Colour Bars",
	"PN9",
	"Gradient Horizontal",
	"Gradient Vertical",
	"Check Board",
	"Slant Pattern",
	"Resolution Pattern",
};

static const s64 link_freq_menu_items[] = {
	HI846_LINK_FREQ_437MHZ,
};

/* hi846_valid_res */
static const struct hi846_mode supported_modes[] = {
	{
		.width = 1632,
		//.width = 3264,
		.height = 1224,
		//.height = 2448,
		.link_freq_index = HI846_LINK_FREQ_437MHZ_INDEX,
	}
};

struct hi846_gpio {
	int gpio;
	int level;
};

enum hi846_gpio_id {
	RST,
	NUM_GPIOS,
};

struct hi846_datafmt {
	u32 code;
	enum v4l2_colorspace colorspace;
};

struct hi846 {
	struct hi846_gpio gpios[NUM_GPIOS];
	struct regulator *vdd1_regulator;
	struct regulator *vdd_regulator;
	struct clk *clock;
	struct hi846_datafmt *fmt;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_pix_format pix;
	struct v4l2_captureparm streamcap;

	/* V4L2 Controls */
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;

	/* Current mode */
	const struct hi846_mode *cur_mode;

	/* To serialize asynchronus callbacks */
	struct mutex mutex;

	/* Streaming on/off */
	bool streaming;
};

static struct hi846_datafmt hi846_colour_fmts[] = {
	{MEDIA_BUS_FMT_UYVY8_2X8, V4L2_COLORSPACE_JPEG},
};

static struct hi846_datafmt *hi846_find_datafmt(u32 code)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(hi846_colour_fmts); i++)
		if (hi846_colour_fmts[i].code == code)
			return hi846_colour_fmts + i;

	return NULL;
}

static int get_capturemode(int width, int height)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
		if ((supported_modes[i].width == width) &&
		    (supported_modes[i].height == height))
			return i;
	}

	return -1;
}

static u64 to_pixel_rate(u32 f_index)
{
	u64 pixel_rate = link_freq_menu_items[f_index] * 2 * HI846_DATA_LANES;

	do_div(pixel_rate, HI846_RGB_DEPTH);

	return pixel_rate;
}

static int hi846_read_reg(struct hi846 *hi846, u16 reg, u8 *val)
{
	struct i2c_client *client = v4l2_get_subdevdata(&hi846->sd);
	struct i2c_msg msgs[2];
	u8 addr_buf[2];
	u8 data_buf[1] = {0};
	int ret;

	put_unaligned_be16(reg, addr_buf);
	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = sizeof(addr_buf);
	msgs[0].buf = addr_buf;
	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = 1;
	msgs[1].buf = &data_buf[0];

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs)) {
		dev_err(&client->dev, "i2c read error: %d\n", ret);
		return -EIO;
	}

	*val = data_buf[0];

	return 0;
}

static int hi846_write_reg(struct hi846 *hi846, u16 reg, u8 val)
{
	struct i2c_client *client = v4l2_get_subdevdata(&hi846->sd);
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	int ret;

	struct i2c_msg msg[] = {
		{ .addr = client->addr, .flags = 0,
		  .len = 3, .buf = buf },
	};

	ret = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
	if (ret != ARRAY_SIZE(msg)) {
		dev_err(&client->dev, "i2c write error\n");
		return -EIO;
	}

	return 0;
}

static int hi846_undoc_init_sequence_1(struct hi846 *hi846)
{
	struct i2c_client *client = v4l2_get_subdevdata(&hi846->sd);
	int i, ret;
	u8 seq[488] = { 0x98, 0x7a, 0x00, 0xff, 0x00, 0x47, 0x3f, 0xff,
		0x3f, 0xff, 0xc2, 0x16, 0x12, 0x92, 0xc0, 0x1a, /* 0x200e */
		0x40, 0x3d, 0x00, 0x0e, 0x40, 0x3e, 0x0b, 0x80, /* 0x2016 */
		0x40, 0x3f, 0x82, 0xae, 0x12, 0x92, 0xc0, 0x0c, /* 0x201e */
		0x41, 0x30, 0x43, 0xe2, 0x01, 0x80, 0x41, 0x30, /* 0x2026 */
		0x74, 0x00, 0x50, 0x00, 0x02, 0x53, 0x0a, 0xd1, /* 0x202e */
		0x23, 0x60, 0x00, 0x09, 0x50, 0x20, 0x00, 0x0b, /* 0x2036 */
		0x00, 0x02, 0x00, 0x44, 0x00, 0x16, 0x17, 0x92, /* 0x203e */
		0x70, 0x02, 0x15, 0x4f, 0x00, 0xd5, 0x00, 0x0b, /* 0x2046 */
		0x00, 0x19, 0x16, 0x98, 0x00, 0x0e, 0x09, 0x9a, /* 0x204e */
		0x00, 0x58, 0x70, 0x00, 0x17, 0x99, 0x03, 0x10, /* 0x2056 */
		0x03, 0xc3, 0x00, 0x4c, 0x06, 0x4a, 0x00, 0x01, /* 0x205e */
		0x00, 0x07, 0x0b, 0xc7, 0x00, 0x55, 0x70, 0x00, /* 0x2066 */
		0x15, 0x50, 0x15, 0x8a, 0x00, 0x04, 0x14, 0x88, /* 0x206e */
		0x70, 0x10, 0x15, 0x08, 0x00, 0x04, 0x00, 0x16, /* 0x2076 */
		0x03, 0xd5, 0x00, 0x55, 0x08, 0xca, 0x20, 0x19, /* 0x207e */
		0x00, 0x07, 0x70, 0x57, 0x0f, 0xc7, 0x50, 0x41, /* 0x2086 */
		0x12, 0xc8, 0x50, 0x60, 0x50, 0x80, 0x20, 0x84, /* 0x208e */
		0x12, 0xc8, 0x78, 0x00, 0x08, 0x02, 0x04, 0x0f, /* 0x2096 */
		0x10, 0x07, 0x08, 0x03, 0x08, 0x0b, 0x38, 0x03, /* 0x209e */
		0x08, 0x07, 0x04, 0x04, 0x04, 0x00, 0xff, 0xff, /* 0x20a6 */
		0xf0, 0xb2, 0xff, 0xef, 0x0a, 0x84, 0x12, 0x92, /* 0x20ae */
		0xc0, 0x2e, 0x41, 0x30, 0xf0, 0xb2, 0xff, 0xbf, /* 0x20b6 */
		0x20, 0x04, 0x40, 0x3f, 0x00, 0xc3, 0x4f, 0xe2, /* 0x20be */
		0x83, 0x18, 0x43, 0xcf, 0x00, 0x00, 0x93, 0x82, /* 0x20c6 */
		0xc3, 0x14, 0x20, 0x03, 0x12, 0xb0, 0xca, 0xb0, /* 0x20ce */
		0x41, 0x30, 0x12, 0xb0, 0xc9, 0x0a, 0x41, 0x30, /* 0x20d6 */
		0x42, 0xd2, 0x83, 0x18, 0x00, 0xc3, 0x93, 0x82, /* 0x20de */
		0xc3, 0x14, 0x20, 0x09, 0x12, 0x0b, 0x12, 0x0a, /* 0x20e6 */
		0x12, 0x09, 0x12, 0x08, 0x12, 0x07, 0x12, 0x06, /* 0x20ee */
		0x40, 0x30, 0xc1, 0x5e, 0x41, 0x30, 0x12, 0x92, /* 0x20f6 */
		0xc0, 0x08, 0x41, 0x30, 0x42, 0xd2, 0x82, 0xa1, /* 0x20fe */
		0x00, 0xc2, 0x12, 0x92, 0xc0, 0x40, 0x41, 0x30, /* 0x2106 */
		0x12, 0x92, 0xc0, 0x06, 0x42, 0xa2, 0x73, 0x24, /* 0x210e */
		0x93, 0x82, 0xc3, 0x14, 0x20, 0x11, 0x42, 0x5f, /* 0x2116 */
		0x82, 0xa1, 0xf2, 0x5f, 0x00, 0xc1, 0xf3, 0x5f, /* 0x211e */
		0x24, 0x06, 0x42, 0x5f, 0x00, 0xc0, 0xf3, 0x7f, /* 0x2126 */
		0x52, 0x2f, 0x4f, 0x82, 0x73, 0x24, 0x42, 0x5f, /* 0x212e */
		0x82, 0xd4, 0xf3, 0x5f, 0x4f, 0xc2, 0x01, 0xb3, /* 0x2136 */
		0x93, 0xc2, 0x82, 0x9f, 0x24, 0x21, 0x40, 0x3e, /* 0x213e */
		0xff, 0xfe, 0x40, 0xb2, 0xec, 0x78, 0x83, 0x1c, /* 0x2146 */
		0x40, 0xb2, 0xec, 0x78, 0x83, 0x1e, 0x40, 0xb2, /* 0x214e */
		0xec, 0x78, 0x83, 0x20, 0xb3, 0xd2, 0x00, 0x8c, /* 0x2156 */
		0x24, 0x05, 0x4e, 0x0f, 0x50, 0x3f, 0xff, 0xd8, /* 0x215e */
		0x4f, 0x82, 0x83, 0x1c, 0x90, 0xf2, 0x00, 0x03, /* 0x2166 */
		0x00, 0x8c, 0x24, 0x01, 0x41, 0x30, 0x42, 0x1f, /* 0x216e */
		0x83, 0x1c, 0x5e, 0x0f, 0x4f, 0x82, 0x83, 0x1e, /* 0x2176 */
		0x5e, 0x0f, 0x4f, 0x82, 0x83, 0x20, 0x3f, 0xf6, /* 0x217e */
		0x43, 0x2e, 0x3f, 0xdf, 0x42, 0x1f, 0x71, 0x00, /* 0x2186 */
		0x4f, 0x0e, 0x50, 0x3e, 0xff, 0xd8, 0x4e, 0x82, /* 0x218e */
		0x7a, 0x04, 0x42, 0x1e, 0x83, 0x1c, 0x5f, 0x0e, /* 0x2196 */
		0x4e, 0x82, 0x7a, 0x06, 0x0b, 0x00, 0x73, 0x04, /* 0x219e */
		0x00, 0x50, 0x40, 0xb2, 0xd0, 0x81, 0x0b, 0x88, /* 0x21a6 */
		0x42, 0x1e, 0x83, 0x1e, 0x5f, 0x0e, 0x4e, 0x82, /* 0x21ae */
		0x7a, 0x0e, 0x52, 0x1f, 0x83, 0x20, 0x4f, 0x82, /* 0x21b6 */
		0x7a, 0x10, 0x0b, 0x00, 0x73, 0x04, 0x00, 0x7a, /* 0x21be */
		0x40, 0xb2, 0x00, 0x81, 0x0b, 0x88, 0x43, 0x92, /* 0x21c6 */
		0x7a, 0x0a, 0x08, 0x00, 0x7a, 0x0c, 0x0b, 0x00, /* 0x21ce */
		0x73, 0x04, 0x02, 0x2b, 0x40, 0xb2, 0xd0, 0x81, /* 0x21d6 */
		0x0b, 0x88, 0x0b, 0x00, 0x73, 0x04, 0x02, 0x55, /* 0x21de */
		0x40, 0xb2, 0x00, 0x81, 0x0b, 0x88, 0x41, 0x30 /* 0x21e6 */
		};

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		ret = hi846_write_reg(hi846, i + 8192, seq[i]); /* i+0x2000 */
		if (ret) {
			dev_err(&client->dev, "init failed\n");
			return ret;
		}
	}

	return 0;
}

static int hi846_sensor_init(struct hi846 *hi846)
{
	int ret;

	ret = hi846_undoc_init_sequence_1(hi846);

	ret = hi846_write_reg(hi846, 0x23fe, 0xc0);
	ret = hi846_write_reg(hi846, 0x23ff, 0x56);
	ret = hi846_write_reg(hi846, 0x3232, 0xfc);
	ret = hi846_write_reg(hi846, 0x3233, 0x22);
	ret = hi846_write_reg(hi846, 0x3236, 0xfc);
	ret = hi846_write_reg(hi846, 0x3237, 0x22);
	ret = hi846_write_reg(hi846, 0x3238, 0xfc);
	ret = hi846_write_reg(hi846, 0x3239, 0xfc);
	ret = hi846_write_reg(hi846, 0x323a, 0xfd);
	ret = hi846_write_reg(hi846, 0x323b, 0x84);
	ret = hi846_write_reg(hi846, 0x323c, 0xfd);
	ret = hi846_write_reg(hi846, 0x323d, 0x08);
	ret = hi846_write_reg(hi846, 0x3246, 0xfc);
	ret = hi846_write_reg(hi846, 0x3247, 0xd8);
	ret = hi846_write_reg(hi846, 0x3248, 0xfc);
	ret = hi846_write_reg(hi846, 0x3249, 0xa8);
	ret = hi846_write_reg(hi846, 0x324e, 0xfc);
	ret = hi846_write_reg(hi846, 0x324f, 0xb4);
	ret = hi846_write_reg(hi846, 0x326a, 0x83);
	ret = hi846_write_reg(hi846, 0x326b, 0x02);
	ret = hi846_write_reg(hi846, 0x326c, 0x83);
	ret = hi846_write_reg(hi846, 0x326d, 0x0a);
	ret = hi846_write_reg(hi846, 0x326e, 0x00);
	ret = hi846_write_reg(hi846, 0x326f, 0x00);
/* 0x32ca .. < 0x3318 */
	ret = hi846_write_reg(hi846, 0x32ca, 0xfc);
	ret = hi846_write_reg(hi846, 0x32cb, 0x28);
	ret = hi846_write_reg(hi846, 0x32cc, 0xc3);
	ret = hi846_write_reg(hi846, 0x32cd, 0xbc);
	ret = hi846_write_reg(hi846, 0x32ce, 0xc3);
	ret = hi846_write_reg(hi846, 0x32cf, 0x4c);
	ret = hi846_write_reg(hi846, 0x32d0, 0xc3);
	ret = hi846_write_reg(hi846, 0x32d1, 0x5a);
	ret = hi846_write_reg(hi846, 0x32d2, 0xc3);
	ret = hi846_write_reg(hi846, 0x32d3, 0x68);
	ret = hi846_write_reg(hi846, 0x32d4, 0xc3);
	ret = hi846_write_reg(hi846, 0x32d5, 0x76);
	ret = hi846_write_reg(hi846, 0x32d6, 0xc3);
	ret = hi846_write_reg(hi846, 0x32d7, 0xc2);
	ret = hi846_write_reg(hi846, 0x32d8, 0xc3);
	ret = hi846_write_reg(hi846, 0x32d9, 0xe6);
	ret = hi846_write_reg(hi846, 0x32da, 0x00);
	ret = hi846_write_reg(hi846, 0x32db, 0x03);
	ret = hi846_write_reg(hi846, 0x32dc, 0x00);
	ret = hi846_write_reg(hi846, 0x32dd, 0x03);
	ret = hi846_write_reg(hi846, 0x32de, 0x00);
	ret = hi846_write_reg(hi846, 0x32df, 0xc7);
	ret = hi846_write_reg(hi846, 0x32e0, 0x00);
	ret = hi846_write_reg(hi846, 0x32e1, 0x31);
	ret = hi846_write_reg(hi846, 0x32e2, 0x00);
	ret = hi846_write_reg(hi846, 0x32e3, 0x31);
	ret = hi846_write_reg(hi846, 0x32e4, 0x00);
	ret = hi846_write_reg(hi846, 0x32e5, 0x31);
	ret = hi846_write_reg(hi846, 0x32e6, 0xfc);
	ret = hi846_write_reg(hi846, 0x32e7, 0x28);
	ret = hi846_write_reg(hi846, 0x32e8, 0xc3);
	ret = hi846_write_reg(hi846, 0x32e9, 0xbc);
	ret = hi846_write_reg(hi846, 0x32ea, 0xc3);
	ret = hi846_write_reg(hi846, 0x32eb, 0x84);
	ret = hi846_write_reg(hi846, 0x32ec, 0xc3);
	ret = hi846_write_reg(hi846, 0x32ed, 0x92);
	ret = hi846_write_reg(hi846, 0x32ee, 0xc3);
	ret = hi846_write_reg(hi846, 0x32ef, 0xa0);
	ret = hi846_write_reg(hi846, 0x32f0, 0xc3);
	ret = hi846_write_reg(hi846, 0x32f1, 0xae);
	ret = hi846_write_reg(hi846, 0x32f2, 0xc3);
	ret = hi846_write_reg(hi846, 0x32f3, 0xc4);
	ret = hi846_write_reg(hi846, 0x32f4, 0xc3);
	ret = hi846_write_reg(hi846, 0x32f5, 0xe6);
	ret = hi846_write_reg(hi846, 0x32f6, 0x00);
	ret = hi846_write_reg(hi846, 0x32f7, 0x03);
	ret = hi846_write_reg(hi846, 0x32f8, 0x00);
	ret = hi846_write_reg(hi846, 0x32f9, 0x03);
	ret = hi846_write_reg(hi846, 0x32fa, 0x00);
	ret = hi846_write_reg(hi846, 0x32fb, 0xc7);
	ret = hi846_write_reg(hi846, 0x32fc, 0x00);
	ret = hi846_write_reg(hi846, 0x32fd, 0x31);
	ret = hi846_write_reg(hi846, 0x32fe, 0x00);
	ret = hi846_write_reg(hi846, 0x32ff, 0x31);
	ret = hi846_write_reg(hi846, 0x3300, 0x00);
	ret = hi846_write_reg(hi846, 0x3301, 0x31);
	ret = hi846_write_reg(hi846, 0x3302, 0x82);
	ret = hi846_write_reg(hi846, 0x3303, 0xca);
	ret = hi846_write_reg(hi846, 0x3304, 0xc1);
	ret = hi846_write_reg(hi846, 0x3305, 0x64);
	ret = hi846_write_reg(hi846, 0x3306, 0x82);
	ret = hi846_write_reg(hi846, 0x3307, 0xe6);
	ret = hi846_write_reg(hi846, 0x3308, 0xc1);
	ret = hi846_write_reg(hi846, 0x3309, 0x9c);
	ret = hi846_write_reg(hi846, 0x330a, 0x00);
	ret = hi846_write_reg(hi846, 0x330b, 0x1f);
	ret = hi846_write_reg(hi846, 0x330c, 0x00);
	ret = hi846_write_reg(hi846, 0x330d, 0x1a);
	ret = hi846_write_reg(hi846, 0x330e, 0x00);
	ret = hi846_write_reg(hi846, 0x330f, 0x34);
	ret = hi846_write_reg(hi846, 0x3310, 0x00);
	ret = hi846_write_reg(hi846, 0x3311, 0x00);
	ret = hi846_write_reg(hi846, 0x3312, 0x00);
	ret = hi846_write_reg(hi846, 0x3313, 0x00);
	ret = hi846_write_reg(hi846, 0x3314, 0xfc);
	ret = hi846_write_reg(hi846, 0x3315, 0x94);
	ret = hi846_write_reg(hi846, 0x3316, 0xc3);
	ret = hi846_write_reg(hi846, 0x3317, 0xd8);

	ret = hi846_write_reg(hi846, HI846_REG_MODE_SELECT, 0x00);
	ret = hi846_write_reg(hi846, 0x0e05, 0x12);

	ret = hi846_write_reg(hi846, 0x005c, 0x21);

	ret = hi846_write_reg(hi846, 0x0007, 0xde);

	ret = hi846_write_reg(hi846, 0x000d, 0x22);

	ret = hi846_write_reg(hi846, 0x0a24, 0x00);

	ret = hi846_write_reg(hi846, 0x0074, 0x09);
	ret = hi846_write_reg(hi846, 0x0075, 0xd8);

	ret = hi846_write_reg(hi846, 0x051e, 0x00);

	ret = hi846_write_reg(hi846, 0x0200, 0x04);

	ret = hi846_write_reg(hi846, 0x0a0d, 0x10);

	ret = hi846_write_reg(hi846, 0x0a1f, 0xcf);

	ret = hi846_write_reg(hi846, 0x0403, 0x10);

	ret = hi846_write_reg(hi846, 0x0405, 0xf4);

	ret = hi846_write_reg(hi846, 0x0408, 0x00);
	ret = hi846_write_reg(hi846, 0x0409, 0x00);

	ret = hi846_write_reg(hi846, 0x0411, 0x8d);

	ret = hi846_write_reg(hi846, 0x0413, 0x1a);

	ret = hi846_write_reg(hi846, 0x0414, 0x86);
	ret = hi846_write_reg(hi846, 0x0415, 0x4c);

	return ret;
}

/*
 * Image size      : 3264x2448
 * MCLK/PCLK       : 24MHz /288Mhz
 * MIPI speed(Mbps): 720Mbps x 4Lane
 * Frame Length    : 2526
 * Line Length     : 3800
 * Max Fps         : 30.00fps
 * Pixel order     : Green 1st (=GB)
 * X/Y-flip        : X-flip
 */
static int hi846_capture_setting_normal_video(struct hi846 *hi846)
{
	int ret;

	/* add for OTP */
	ret = hi846_write_reg(hi846, 0x021d, 0x03);

	ret = hi846_write_reg(hi846, 0x0a05, 0x5a);

	ret = hi846_write_reg(hi846, 0x0b02, 0xe0);
	ret = hi846_write_reg(hi846, 0x0b03, 0x4d);

	ret = hi846_write_reg(hi846, 0x0b10, 0x68);
	ret = hi846_write_reg(hi846, 0x0b11, 0x21);

	ret = hi846_write_reg(hi846, 0x0b12, 0x01);
	ret = hi846_write_reg(hi846, 0x0b13, 0x20);

	ret = hi846_write_reg(hi846, 0x0b15, 0x01);

	ret = hi846_write_reg(hi846, 0x2008, 0x38);
	ret = hi846_write_reg(hi846, 0x2009, 0xfd);

	ret = hi846_write_reg(hi846, 0x326e, 0x00);
	ret = hi846_write_reg(hi846, 0x326f, 0x00);

	/* MIPI 4lane 720Mbps */
	ret = hi846_write_reg(hi846, 0x0900, 0x03);

	ret = hi846_write_reg(hi846, 0x0903, 0x19);

	ret = hi846_write_reg(hi846, 0x0918, 0x04);

	ret = hi846_write_reg(hi846, 0x090d, 0x27);

	ret = hi846_write_reg(hi846, 0x090f, 0x59);

	ret = hi846_write_reg(hi846, 0x0955, 0x89);

	ret = hi846_write_reg(hi846, 0x0958, 0xca);

	ret = hi846_write_reg(hi846, 0x095a, 0x92);
	ret = hi846_write_reg(hi846, 0x095b, 0x40);

	return ret;
}

/*
 * Image size	  : 3264x2448
 * MCLK/PCLK	  : 24MHz /288Mhz
 * MIPI speed(Mbps): 720Mbps x 4Lane
 * Frame Length	  : 5052
 * Line Length 	  : 3800
 * Max Fps 	  : 15.0fps
 * Pixel order 	  : Green 1st (=GB)
 * X/Y-flip        : X-flip
 * BLC offset	    : 64code
 */
static int hi846_capture_setting_normal_video_2(struct hi846 *hi846)
{
	int ret;

	ret = hi846_write_reg(hi846, 0x0006, 0x13);
	ret = hi846_write_reg(hi846, 0x0007, 0xbc);

	ret = hi846_write_reg(hi846, 0x000d, 0x22);
	ret = hi846_write_reg(hi846, 0x0a23, 0x00);

	ret = hi846_write_reg(hi846, 0x0074, 0x13);
	ret = hi846_write_reg(hi846, 0x0075, 0xb6);

	/* add for OTP */
	ret = hi846_write_reg(hi846, 0x021c, 0x00);
	ret = hi846_write_reg(hi846, 0x021d, 0x03);

	ret = hi846_write_reg(hi846, 0x0a05, 0x5a);

	ret = hi846_write_reg(hi846, 0x0b02, 0xe0);
	ret = hi846_write_reg(hi846, 0x0b03, 0x4d);
	ret = hi846_write_reg(hi846, 0x0b10, 0x68);
	ret = hi846_write_reg(hi846, 0x0b11, 0x21);
	ret = hi846_write_reg(hi846, 0x0b12, 0x01);
	ret = hi846_write_reg(hi846, 0x0b13, 0x20);
	ret = hi846_write_reg(hi846, 0x0b14, 0x00);
	ret = hi846_write_reg(hi846, 0x0b15, 0x01);
	ret = hi846_write_reg(hi846, 0x2008, 0x38);
	ret = hi846_write_reg(hi846, 0x2009, 0xfd);
	ret = hi846_write_reg(hi846, 0x326e, 0x00);
	ret = hi846_write_reg(hi846, 0x326f, 0x00);

	ret = hi846_write_reg(hi846, 0x090d, 0x27);
	ret = hi846_write_reg(hi846, 0x090f, 0x59);
	ret = hi846_write_reg(hi846, 0x0955, 0x89);
	ret = hi846_write_reg(hi846, 0x0958, 0xca);
	ret = hi846_write_reg(hi846, 0x095a, 0x92);
	ret = hi846_write_reg(hi846, 0x095b, 0x40);

	return ret;
}

/*
 * Image size	  : 2632x1224
 * MCLK/PCLK	  : 24MHz /288Mhz
 * MIPI speed(Mbps): 360Mbps x 4Lane
 * Frame Length	  : 2526
 * Line Length 	  : 3800
 * Max Fps 	  : 30.0fps
 * Pixel order 	  : Green 1st (=GB)
 * X/Y-flip        : X-flip
 * BLC offset	    : 64code
 */
static int hi846_capture_setting_preview_video(struct hi846 *hi846)
{
	int ret;

	/* ignoring defaults here */
	ret = hi846_write_reg(hi846, 0x002e, 0x33);
	ret = hi846_write_reg(hi846, 0x002f, 0x11);
	ret = hi846_write_reg(hi846, 0x0032, 0x33);
	ret = hi846_write_reg(hi846, 0x0033, 0x11);
	ret = hi846_write_reg(hi846, 0x0026, 0x00);
	ret = hi846_write_reg(hi846, 0x0027, 0x40);
	ret = hi846_write_reg(hi846, 0x002c, 0x09);
	ret = hi846_write_reg(hi846, 0x002d, 0xcf);
	ret = hi846_write_reg(hi846, 0x005c, 0x42);
	ret = hi846_write_reg(hi846, 0x005d, 0x02);
	ret = hi846_write_reg(hi846, 0x0006, 0x09);
	ret = hi846_write_reg(hi846, 0x0007, 0xde);
	ret = hi846_write_reg(hi846, 0x0008, 0x0e);
	ret = hi846_write_reg(hi846, 0x0009, 0xd8);
	ret = hi846_write_reg(hi846, 0x000c, 0x01);
	ret = hi846_write_reg(hi846, 0x000d, 0x22);
	ret = hi846_write_reg(hi846, 0x0a22, 0x01);
	ret = hi846_write_reg(hi846, 0x0a23, 0x00);
	ret = hi846_write_reg(hi846, 0x0a24, 0x00);
	ret = hi846_write_reg(hi846, 0x0a25, 0x00);
	ret = hi846_write_reg(hi846, 0x0804, 0x00);
	ret = hi846_write_reg(hi846, 0x0805, 0x00);
	ret = hi846_write_reg(hi846, 0x0a12, 0x06);
	ret = hi846_write_reg(hi846, 0x0a13, 0x60);
	ret = hi846_write_reg(hi846, 0x0a14, 0x04);
	ret = hi846_write_reg(hi846, 0x0a15, 0xc8);
	ret = hi846_write_reg(hi846, 0x0074, 0x09);
	ret = hi846_write_reg(hi846, 0x0075, 0xd8);
	ret = hi846_write_reg(hi846, 0x0a04, 0x01);
	ret = hi846_write_reg(hi846, 0x0a05, 0x00);
	/* add for OTP */
	ret = hi846_write_reg(hi846, 0x021c, 0x00);
	ret = hi846_write_reg(hi846, 0x021d, 0x03);
	ret = hi846_write_reg(hi846, 0x021e, 0x02);
	ret = hi846_write_reg(hi846, 0x021f, 0x35);
	/* add for OTP */
	ret = hi846_write_reg(hi846, 0x0418, 0x00);
	ret = hi846_write_reg(hi846, 0x0419, 0x00);
	ret = hi846_write_reg(hi846, 0x0b02, 0xe0);
	ret = hi846_write_reg(hi846, 0x0b03, 0x4d);
	ret = hi846_write_reg(hi846, 0x0b10, 0x6c);
	ret = hi846_write_reg(hi846, 0x0b11, 0x21);
	ret = hi846_write_reg(hi846, 0x0b12, 0x01);
	ret = hi846_write_reg(hi846, 0x0b13, 0x20);
	ret = hi846_write_reg(hi846, 0x0b14, 0x00);
	ret = hi846_write_reg(hi846, 0x0b15, 0x05);
	ret = hi846_write_reg(hi846, 0x2008, 0x38);
	ret = hi846_write_reg(hi846, 0x2009, 0xfd);
	ret = hi846_write_reg(hi846, 0x326e, 0x00);
	ret = hi846_write_reg(hi846, 0x326f, 0x00);
	/* mipi 4 lane 360 Mbps */
	ret = hi846_write_reg(hi846, 0x0900, 0x03);
	ret = hi846_write_reg(hi846, 0x0901, 0x00);
	ret = hi846_write_reg(hi846, 0x0902, 0xc3);
	ret = hi846_write_reg(hi846, 0x0903, 0x19);
	ret = hi846_write_reg(hi846, 0x0914, 0xc1);
	ret = hi846_write_reg(hi846, 0x0915, 0x05);
	ret = hi846_write_reg(hi846, 0x0916, 0x03);
	ret = hi846_write_reg(hi846, 0x0917, 0x0c);
	ret = hi846_write_reg(hi846, 0x0918, 0x03);
	ret = hi846_write_reg(hi846, 0x0919, 0x04);
	ret = hi846_write_reg(hi846, 0x091a, 0x07);
	ret = hi846_write_reg(hi846, 0x091b, 0x08);
	ret = hi846_write_reg(hi846, 0x091c, 0x0b);
	ret = hi846_write_reg(hi846, 0x091d, 0x04);
	ret = hi846_write_reg(hi846, 0x091e, 0x05);
	ret = hi846_write_reg(hi846, 0x091f, 0x00);
	ret = hi846_write_reg(hi846, 0x090c, 0x02);
	ret = hi846_write_reg(hi846, 0x090d, 0x08);
	ret = hi846_write_reg(hi846, 0x090e, 0x00);
	ret = hi846_write_reg(hi846, 0x090f, 0x1c);
	ret = hi846_write_reg(hi846, 0x0954, 0x00);
	ret = hi846_write_reg(hi846, 0x0955, 0x89);
	ret = hi846_write_reg(hi846, 0x0956, 0x00);
	ret = hi846_write_reg(hi846, 0x0957, 0x00);
	ret = hi846_write_reg(hi846, 0x0958, 0xca);
	ret = hi846_write_reg(hi846, 0x0959, 0x80);
	ret = hi846_write_reg(hi846, 0x095a, 0x92);
	ret = hi846_write_reg(hi846, 0x095b, 0x40);
	ret = hi846_write_reg(hi846, 0x0f2a, 0x49);
	ret = hi846_write_reg(hi846, 0x0f2b, 0x24);
	ret = hi846_write_reg(hi846, 0x004c, 0x01);
	ret = hi846_write_reg(hi846, 0x004d, 0x00);

	return ret;
}

static int hi846_update_digital_gain(struct hi846 *hi846, u16 d_gain)
{
	int ret;

	ret = hi846_write_reg(hi846, HI846_REG_MWB_GR_GAIN_H, d_gain >> 8);
	if (ret)
		return ret;
	ret = hi846_write_reg(hi846, HI846_REG_MWB_GR_GAIN_L, d_gain & 0xff);
	if (ret)
		return ret;

	ret = hi846_write_reg(hi846, HI846_REG_MWB_GB_GAIN_H, d_gain >> 8);
	if (ret)
		return ret;
	ret = hi846_write_reg(hi846, HI846_REG_MWB_GB_GAIN_L, d_gain & 0xff);
	if (ret)
		return ret;

	ret = hi846_write_reg(hi846, HI846_REG_MWB_R_GAIN_H, d_gain >> 8);
	if (ret)
		return ret;
	ret = hi846_write_reg(hi846, HI846_REG_MWB_R_GAIN_L, d_gain & 0xff);
	if (ret)
		return ret;

	ret = hi846_write_reg(hi846, HI846_REG_MWB_B_GAIN_H, d_gain >> 8);
	if (ret)
		return ret;
	return hi846_write_reg(hi846, HI846_REG_MWB_B_GAIN_L, d_gain & 0xff);
}

static int hi846_test_pattern(struct hi846 *hi846, u32 pattern)
{
	int ret;
	u8 val;

	if (pattern) {
		ret = hi846_read_reg(hi846, HI846_REG_ISP, &val);
		if (ret)
			return ret;

		ret = hi846_write_reg(hi846, HI846_REG_ISP,
				      val | HI846_REG_ISP_TPG_EN);
		if (ret)
			return ret;
	}

	return hi846_write_reg(hi846, HI846_REG_TEST_PATTERN, pattern);
}

static int hi846_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hi846 *hi846 = container_of(ctrl->handler,
					     struct hi846, ctrl_handler);
	struct i2c_client *client = v4l2_get_subdevdata(&hi846->sd);
	int ret = 0;

	/* V4L2 controls values will be applied only when power is already up */

	ret = pm_runtime_get_sync(&client->dev);
	if (ret < 0) {
		dev_err(&client->dev, "%s: pm_runtime_get failed: %d\n",
			__func__, ret);
		pm_runtime_put_noidle(&client->dev);
		return ret;
	}

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = hi846_write_reg(hi846, HI846_REG_ANALOG_GAIN, ctrl->val);
		break;

	case V4L2_CID_DIGITAL_GAIN:
		ret = hi846_update_digital_gain(hi846, ctrl->val);
		break;
#if 0
	case V4L2_CID_EXPOSURE:
		/* TODO integ_time registers */
		break;
#endif

	case V4L2_CID_TEST_PATTERN:
		ret = hi846_test_pattern(hi846, ctrl->val);
		break;

	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_mark_last_busy(&client->dev);
	pm_runtime_put_autosuspend(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops hi846_ctrl_ops = {
	.s_ctrl = hi846_set_ctrl,
};

static int hi846_init_controls(struct hi846 *hi846)
{
	struct v4l2_ctrl_handler *ctrl_hdlr;
	int ret;

	ctrl_hdlr = &hi846->ctrl_handler;
	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 8);
	if (ret)
		return ret;

	ctrl_hdlr->lock = &hi846->mutex;
	hi846->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &hi846_ctrl_ops,
						  V4L2_CID_LINK_FREQ,
					ARRAY_SIZE(link_freq_menu_items) - 1,
					0, link_freq_menu_items);
	if (hi846->link_freq)
		hi846->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hi846->pixel_rate = v4l2_ctrl_new_std
			    (ctrl_hdlr, &hi846_ctrl_ops,
			     V4L2_CID_PIXEL_RATE, 0,
			     to_pixel_rate(HI846_LINK_FREQ_437MHZ_INDEX),
			     1,
			     to_pixel_rate(HI846_LINK_FREQ_437MHZ_INDEX));
	v4l2_ctrl_new_std(ctrl_hdlr, &hi846_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  HI846_ANAL_GAIN_MIN, HI846_ANAL_GAIN_MAX,
			  HI846_ANAL_GAIN_STEP, HI846_ANAL_GAIN_MIN);
	v4l2_ctrl_new_std(ctrl_hdlr, &hi846_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  HI846_DGTL_GAIN_MIN, HI846_DGTL_GAIN_MAX,
			  HI846_DGTL_GAIN_STEP, HI846_DGTL_GAIN_DEFAULT);
	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &hi846_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(hi846_test_pattern_menu) - 1,
				     0, 0, hi846_test_pattern_menu);
	if (ctrl_hdlr->error)
		return ctrl_hdlr->error;

	hi846->sd.ctrl_handler = ctrl_hdlr;

	return 0;
}

static void hi846_assign_pad_format(const struct hi846_mode *mode,
				    struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	//fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->code = MEDIA_BUS_FMT_UYVY8_2X8;
	fmt->field = V4L2_FIELD_NONE;
}

static int hi846_start_streaming(struct hi846 *hi846)
{
	struct i2c_client *client = v4l2_get_subdevdata(&hi846->sd);
	//int link_freq_index;
	int ret;

#if 0
	link_freq_index = hi846->cur_mode->link_freq_index;
	reg_list = &link_freq_configs[link_freq_index].reg_list;
	ret = hi846_write_reg_list(hi846, reg_list);
	if (ret) {
		dev_err(&client->dev, "failed to set plls");
		return ret;
	}

	reg_list = &hi846->cur_mode->reg_list;
	ret = hi846_write_reg_list(hi846, reg_list);
	if (ret) {
		dev_err(&client->dev, "failed to set mode");
		return ret;
	}
#endif


	ret = __v4l2_ctrl_handler_setup(hi846->sd.ctrl_handler);
	if (ret)
		return ret;

	ret = hi846_write_reg(hi846, HI846_REG_MODE_SELECT,
			      HI846_MODE_STREAMING);
	if (ret) {
		dev_err(&client->dev, "failed to start stream");
		return ret;
	}

	mdelay(1);

dev_err(&client->dev, "%s: STARTED\n", __func__);
	return 0;
}

static void hi846_stop_streaming(struct hi846 *hi846)
{
	struct i2c_client *client = v4l2_get_subdevdata(&hi846->sd);

dev_err(&client->dev, "%s\n", __func__);

	if (hi846_write_reg(hi846, HI846_REG_MODE_SELECT, HI846_MODE_STANDBY))
		dev_err(&client->dev, "failed to stop stream");
}

static int hi846_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct hi846 *hi846 = to_hi846(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret = 0;

dev_err(&client->dev, "%s\n", __func__);

	if (hi846->streaming == enable)
		return 0;

	mutex_lock(&hi846->mutex);
	if (enable) {
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			mutex_unlock(&hi846->mutex);
			return ret;
		}

		ret = hi846_start_streaming(hi846);
		if (ret) {
			enable = 0;
			hi846_stop_streaming(hi846);
			pm_runtime_mark_last_busy(&client->dev);
			pm_runtime_put_autosuspend(&client->dev);
		}
	} else {
		hi846_stop_streaming(hi846);
		pm_runtime_mark_last_busy(&client->dev);
		pm_runtime_put_autosuspend(&client->dev);
	}

	hi846->streaming = enable;
	mutex_unlock(&hi846->mutex);

	return ret;
}

static int hi846_regulator_enable(struct hi846 *hi846)
{
	int ret = 0;

	ret = regulator_enable(hi846->vdd_regulator);
	if (ret)
		return ret;

	return regulator_enable(hi846->vdd1_regulator);
}

static int __maybe_unused hi846_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hi846 *hi846 = to_hi846(sd);

dev_err(dev, "%s\n", __func__);

	//mutex_lock(&hi846->mutex);
	if (hi846->streaming)
		hi846_stop_streaming(hi846);

	if (!IS_ERR(hi846->clock))
		clk_disable_unprepare(hi846->clock);

	regulator_disable(hi846->vdd1_regulator);
	regulator_disable(hi846->vdd_regulator);
	//mutex_unlock(&hi846->mutex);

	return 0;
}

static int __maybe_unused hi846_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hi846 *hi846 = to_hi846(sd);
	int ret;

dev_err(dev, "%s\n", __func__);

	ret = hi846_regulator_enable(hi846);
	if (ret) {
		dev_err(dev, "enable regulator failed\n");
		return ret;
	}

	ret = clk_prepare_enable(hi846->clock);
	if (ret < 0)
		goto error_regulator;

	msleep(500);

	//mutex_lock(&hi846->mutex);
	if (hi846->streaming) {
		ret = hi846_start_streaming(hi846);
		if (ret) {
			dev_err(dev, "%s: start streaming failed\n", __func__);
			goto error;
		}
	}

	//mutex_unlock(&hi846->mutex);

	return 0;

error:
	hi846_stop_streaming(hi846);
	dev_err(dev, "%s: stopped streaming\n", __func__);
	hi846->streaming = 0;
	//mutex_unlock(&hi846->mutex);

error_regulator:
	regulator_disable(hi846->vdd1_regulator);
	regulator_disable(hi846->vdd_regulator);
	return ret;
}

static int hi846_set_frame_interval(struct v4l2_subdev *sd,
				    struct v4l2_subdev_frame_interval *f_interval)
{
	struct hi846 *hi846 = to_hi846(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct v4l2_fract *timeperframe = &f_interval->interval;

dev_err(&client->dev, "starting %s\n", __func__);

	if ((timeperframe->numerator == 0) ||
	    (timeperframe->denominator == 0)) {
		timeperframe->denominator = DEFAULT_FPS;
		timeperframe->numerator = 1;
	}

	hi846->streamcap.timeperframe = f_interval->interval;

	return 0;
}

static int hi846_get_frame_interval(struct v4l2_subdev *sd,
				    struct v4l2_subdev_frame_interval *f_interval)
{
	struct hi846 *hi846 = to_hi846(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);

dev_err(&client->dev, "starting %s\n", __func__);

	memset(f_interval, 0, sizeof(*f_interval));
	f_interval->interval = hi846->streamcap.timeperframe;

	return 0;
}

static int hi846_set_format(struct v4l2_subdev *sd,
			    struct v4l2_subdev_pad_config *cfg,
			    struct v4l2_subdev_format *format)
{
	struct hi846 *hi846 = to_hi846(sd);
	const struct hi846_mode *mode;
	struct v4l2_mbus_framefmt *mf = &format->format;
	struct v4l2_fract *timeperframe = &hi846->streamcap.timeperframe;
	s32 vblank_def, h_blank;
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct hi846_datafmt *fmt = hi846_find_datafmt(mf->code);
	int capturemode;
	u32 tgt_fps;
	int ret;

	dev_err(&client->dev, "starting %s\n", __func__);
	if (!fmt) {
		mf->code = hi846_colour_fmts[0].code;
		mf->colorspace = hi846_colour_fmts[0].colorspace;
		fmt = &hi846_colour_fmts[0];
	}

	mf->field = V4L2_FIELD_NONE;

	if (format->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	hi846->fmt = fmt;

	capturemode = get_capturemode(mf->width, mf->height);
	dev_err(&client->dev, "%s: found mode %d: %dx%d\n", __func__, capturemode, mf->width, mf->height);

	if (capturemode < 0) {
		dev_err(&client->dev, "%s: capturemode: %d wrong\n", __func__, capturemode);
		return -EINVAL;
	}

	tgt_fps = timeperframe->denominator / timeperframe->numerator;
	dev_err(&client->dev, "%s: target fps: %d\n", __func__, tgt_fps);

#if 0
	mode = v4l2_find_nearest_size(supported_modes,
				      ARRAY_SIZE(supported_modes), width,
				      height, fmt->format.width,
				      fmt->format.height);

	mutex_lock(&hi846->mutex);
	hi846_assign_pad_format(mode, &fmt->format);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		*v4l2_subdev_get_try_format(sd, cfg, fmt->pad) = fmt->format;
	} else {
		hi846->cur_mode = mode;
		__v4l2_ctrl_s_ctrl(hi846->link_freq, mode->link_freq_index);
		__v4l2_ctrl_s_ctrl_int64(hi846->pixel_rate,
					 to_pixel_rate(mode->link_freq_index));
	}

	mutex_unlock(&hi846->mutex);
#endif

	ret = pm_runtime_get_sync(&client->dev);
	if (ret < 0) {
		dev_err(&client->dev, "%s: pm_runtime_get failed: %d\n",
			__func__, ret);
		pm_runtime_put_noidle(&client->dev);
		return ret;
	}

	hi846_capture_setting_preview_video(hi846);
#if 0
	if (tgt_fps == 15)
		hi846_capture_setting_normal_video_2(hi846);
	else if (tgt_fps == 30)
		hi846_capture_setting_normal_video(hi846);
	else {
		dev_err(&client->dev, "frame rate %d not supported\n", tgt_fps);
		return -EINVAL;
	}
#endif

	hi846->streamcap.capturemode = capturemode;
	hi846->pix.width = mf->width;
	hi846->pix.height = mf->height;
	dev_err(&client->dev, "Set format w=%d h=%d mode=%d code=0x%x colorspace=0x%x\n",
		mf->width, mf->height, capturemode,
		fmt->code, fmt->colorspace);

	pm_runtime_mark_last_busy(&client->dev);
	pm_runtime_put_autosuspend(&client->dev);

	return 0;
}

static int hi846_get_format(struct v4l2_subdev *sd,
			    struct v4l2_subdev_pad_config *cfg,
			    struct v4l2_subdev_format *format)
{
	struct hi846 *hi846 = to_hi846(sd);
	struct v4l2_mbus_framefmt *mf = &format->format;

	if (format->pad)
		return -EINVAL;

pr_err("hi846: starting %s\n", __func__);

	mutex_lock(&hi846->mutex);
	mf->code        = MEDIA_BUS_FMT_UYVY8_2X8;
	mf->colorspace  = V4L2_COLORSPACE_JPEG;
	mf->field       = V4L2_FIELD_NONE;
	mf->width       = hi846->cur_mode->width;
	mf->height      = hi846->cur_mode->height;
	mutex_unlock(&hi846->mutex);
pr_err("Get format w=%d h=%d code=0x%x colorspace=0x%x\n",
                        mf->width, mf->height,
                        mf->code, mf->colorspace);

	return 0;
}

static int hi846_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_pad_config *cfg,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index >= ARRAY_SIZE(hi846_colour_fmts))
                return -EINVAL;

	code->code = hi846_colour_fmts[code->index].code;
	return 0;
}

static int hi846_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_pad_config *cfg,
				 struct v4l2_subdev_frame_size_enum *fse)
{
pr_err("hi846: starting: %s\n", __func__);
	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	//if (fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
	if (fse->code != MEDIA_BUS_FMT_UYVY8_2X8)
		return -EINVAL;

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

pr_err("hi846: %s: max width: %d max height: %d\n", __func__,
	fse->max_width, fse->max_height);

	return 0;
}

static int hi846_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct hi846 *hi846 = to_hi846(sd);

pr_err("hi846: %s\n", __func__);

	mutex_lock(&hi846->mutex);

	hi846_assign_pad_format(&supported_modes[0],
				v4l2_subdev_get_try_format(sd, fh->pad, 0));
	mutex_unlock(&hi846->mutex);

	return 0;
}

static int hi846_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
pr_err("hi846: %s\n", __func__);

	return 0;
}

static const struct v4l2_subdev_video_ops hi846_video_ops = {
	.s_stream = hi846_set_stream,
	.s_frame_interval = hi846_set_frame_interval,
	.g_frame_interval = hi846_get_frame_interval,
};

static const struct v4l2_subdev_pad_ops hi846_pad_ops = {
	.set_fmt = hi846_set_format,
	.get_fmt = hi846_get_format,
	.enum_mbus_code = hi846_enum_mbus_code,
	.enum_frame_size = hi846_enum_frame_size,
};

static const struct v4l2_subdev_ops hi846_subdev_ops = {
	.video = &hi846_video_ops,
	.pad = &hi846_pad_ops,
};

static const struct media_entity_operations hi846_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static const struct v4l2_subdev_internal_ops hi846_internal_ops = {
	.open = hi846_open,
	.close = hi846_close,
};

static void hi846_gpio_assert(struct hi846 *hi846, int id)
{
	struct hi846_gpio *gpio = &hi846->gpios[id];
	if (gpio == 0)
		return;

	gpio_set_value(gpio->gpio, gpio->level);
}

static void hi846_gpio_deassert(struct hi846 *hi846, int id)
{
	struct hi846_gpio *gpio = &hi846->gpios[id];
	if (gpio == 0)
		return;

	gpio_set_value(gpio->gpio, !gpio->level);
}

static int hi846_parse_gpios(struct hi846_gpio *gpios, struct device *dev)
{
	static const char * const names[] = {
		"rst-gpios",
	};
	struct device_node *node = dev->of_node;
	enum of_gpio_flags flags;
	int ret, i;

	for (i = 0; i < NUM_GPIOS; ++i) {
		ret = of_get_named_gpio_flags(node, names[i], 0, &flags);
		if (ret < 0) {
			dev_err(dev, "no %s GPIO pin provided\n", names[i]);
			return ret;
		}
		gpios[i].gpio = ret;
		gpios[i].level = !(flags & OF_GPIO_ACTIVE_LOW);
	}

	return 0;
}

static int hi846_identify_module(struct hi846 *hi846)
{
	struct i2c_client *client = v4l2_get_subdevdata(&hi846->sd);
	int ret;
	u8 val;

	ret = hi846_read_reg(hi846, HI846_REG_CHIP_ID_L, &val);
	if (ret)
		return ret;

	if (val != HI846_CHIP_ID_L) {
		dev_err(&client->dev, "wrong chip id low byte: %x", val);
		return -ENXIO;
	} else {
		dev_info(&client->dev, "chip id low byte correct: %X\n", val);
	}

	ret = hi846_read_reg(hi846, HI846_REG_CHIP_ID_H, &val);
	if (ret)
		return ret;

	if (val != HI846_CHIP_ID_H) {
		dev_err(&client->dev, "wrong chip id high byte: %x", val);
		return -ENXIO;
	} else {
		dev_info(&client->dev, "chip id high byte correct: %X\n", val);
	}

	return 0;
}

static int hi846_check_hwcfg(struct device *dev)
{
	struct fwnode_handle *ep;
	struct fwnode_handle *fwnode = dev_fwnode(dev);
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY
	};
	int ret = 0;
	unsigned int i, j;

	if (!fwnode)
		return -ENXIO;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -ENXIO;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 4) {
		dev_err(dev, "number of CSI2 data lanes %d is not supported",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto check_hwcfg_error;
	}

	if (!bus_cfg.nr_of_link_frequencies) {
		dev_err(dev, "no link frequencies defined");
		ret = -EINVAL;
		goto check_hwcfg_error;
	}

	for (i = 0; i < ARRAY_SIZE(link_freq_menu_items); i++) {
		for (j = 0; j < bus_cfg.nr_of_link_frequencies; j++) {
			if (link_freq_menu_items[i] ==
				bus_cfg.link_frequencies[j])
				break;
		}

		if (j == bus_cfg.nr_of_link_frequencies) {
			dev_err(dev, "no link frequency %lld supported",
				link_freq_menu_items[i]);
			ret = -EINVAL;
			goto check_hwcfg_error;
		}
	}

check_hwcfg_error:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int hi846_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hi846 *hi846 = to_hi846(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	pm_runtime_put_noidle(&client->dev);
	mutex_destroy(&hi846->mutex);
	regulator_disable(hi846->vdd1_regulator);
	regulator_disable(hi846->vdd_regulator);

	return 0;
}

static int hi846_probe(struct i2c_client *client)
{
	struct hi846 *hi846;
	int ret;

	ret = hi846_check_hwcfg(&client->dev);
	if (ret) {
		dev_err(&client->dev, "failed to check HW configuration: %d",
			ret);
		return ret;
	}

	hi846 = devm_kzalloc(&client->dev, sizeof(*hi846), GFP_KERNEL);
	if (!hi846)
		return -ENOMEM;

	v4l2_i2c_subdev_init(&hi846->sd, client, &hi846_subdev_ops);

	ret = hi846_parse_gpios(hi846->gpios, &client->dev);
	if (ret < 0) {
		dev_err(&client->dev, "parse gpios failed\n");
		return ret;
	}

	hi846->vdd_regulator = devm_regulator_get(&client->dev, "vdd");
	if (IS_ERR(hi846->vdd_regulator))
		dev_warn(&client->dev, "cannot get voltage regulator\n");

	hi846->vdd1_regulator = devm_regulator_get(&client->dev, "vdd1");
	if (IS_ERR(hi846->vdd1_regulator))
		dev_warn(&client->dev, "cannot get voltage regulator\n");

	ret = hi846_regulator_enable(hi846);
	if (ret) {
		dev_err(&client->dev, "regulator enable failed: %d\n", ret);
		return ret;
	}

	hi846->clock = devm_clk_get(hi846->sd.dev, "mclk");
	if (IS_ERR(hi846->clock)) {
		dev_err(&client->dev, "get clk failed\n");
		ret = -EPROBE_DEFER;
		goto probe_error_regulator;
	}

	ret = clk_prepare_enable(hi846->clock);
	if (ret < 0)
		goto probe_error_regulator;

	msleep(500);

	hi846->pix.pixelformat = V4L2_PIX_FMT_UYVY;
	hi846->pix.width = 1632;
	//hi846->pix.width = 3264;
	hi846->pix.height = 1224;
	//hi846->pix.height = 2448;
	hi846->streamcap.capability = V4L2_MODE_HIGHQUALITY |
					V4L2_CAP_TIMEPERFRAME;
	hi846->streamcap.capturemode = 0;
	hi846->streamcap.timeperframe.denominator = DEFAULT_FPS;
	hi846->streamcap.timeperframe.numerator = 1;

	hi846_gpio_assert(hi846, RST);

	ret = hi846_identify_module(hi846);
	if (ret) {
		dev_err(&client->dev, "failed to find sensor: %d", ret);
		goto probe_error_regulator;
	}

	mutex_init(&hi846->mutex);

	hi846->cur_mode = &supported_modes[0];
	ret = hi846_init_controls(hi846);
	if (ret) {
		dev_err(&client->dev, "failed to init controls: %d", ret);
		goto probe_error_v4l2_ctrl_handler_free;
	}

	hi846->sd.internal_ops = &hi846_internal_ops;
	hi846->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	hi846->sd.entity.ops = &hi846_subdev_entity_ops;
	hi846->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	hi846->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&hi846->sd.entity, 1, &hi846->pad);
	if (ret) {
		dev_err(&client->dev, "failed to init entity pads: %d", ret);
		goto probe_error_v4l2_ctrl_handler_free;
	}

	ret = v4l2_async_register_subdev_sensor_common(&hi846->sd);
	if (ret < 0) {
		dev_err(&client->dev, "failed to register V4L2 subdev: %d",
			ret);
		goto probe_error_media_entity_cleanup;
	}

	dev_err(&client->dev, "init:\n");
	hi846_sensor_init(hi846);

	dev_err(&client->dev, "video setting now\n");
	//hi846_capture_setting_normal_video_2(hi846);
	hi846_capture_setting_preview_video(hi846);

	pm_runtime_set_active(&client->dev);
	pm_runtime_enable(&client->dev);

	pm_runtime_set_autosuspend_delay(&client->dev, 3000);
	pm_runtime_use_autosuspend(&client->dev);

	return 0;

probe_error_media_entity_cleanup:
	media_entity_cleanup(&hi846->sd.entity);

probe_error_v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(hi846->sd.ctrl_handler);
	mutex_destroy(&hi846->mutex);

probe_error_regulator:
	regulator_disable(hi846->vdd1_regulator);
	regulator_disable(hi846->vdd_regulator);

	return ret;
}

UNIVERSAL_DEV_PM_OPS(hi846_pm_ops, hi846_suspend, hi846_resume, NULL);

static const struct of_device_id hi846_of_match[] = {
	{ .compatible = "hynix,hi846", },
	{},
};
MODULE_DEVICE_TABLE(of, hi846_of_match);

static struct i2c_driver hi846_i2c_driver = {
	.driver = {
		.name = "hi846",
		.pm = &hi846_pm_ops,
		.acpi_match_table = ACPI_PTR(hi846_acpi_ids),
		.of_match_table = of_match_ptr(hi846_of_match),
	},
	.probe_new = hi846_probe,
	.remove = hi846_remove,
};

module_i2c_driver(hi846_i2c_driver);

MODULE_AUTHOR("Angus Ainslie <angus@akkea.ca>");
MODULE_DESCRIPTION("Hynix HI846 sensor driver");
MODULE_LICENSE("GPL v2");
