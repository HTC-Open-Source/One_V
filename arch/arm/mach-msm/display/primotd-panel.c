/* linux/arch/arm/mach-msm/board-primotd-panel.c
 *
 * Copyright (C) 2008 HTC Corporation.
 * Author: Jay Tu <jay_tu@htc.com>
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/leds.h>
#include <linux/i2c.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/gpio.h>

#include <asm/io.h>
#include <asm/mach-types.h>
#include <mach/msm_fb-7x30.h>
#include <mach/msm_iomap.h>
#include <mach/vreg.h>
#include <mach/panel_id.h>

#include "../board-primotd.h"
#include "../devices.h"
#include "../proc_comm.h"

#include <linux/wakelock.h>

#if 1
#define LCMDBG(s...) printk(s)
#else
#define LCMDBG(s...) do {} while (0)
#endif
static const char *PanelVendor ;
static const char *PanelNAME ;
static const char *PanelSize ;

static void (*primotd_set_brightness)(struct led_classdev *led_cdev,
				enum led_brightness val);

#define LCM_GPIO_CFG(gpio, func) \
PCOM_GPIO_CFG(gpio, func, GPIO_OUTPUT, GPIO_NO_PULL, GPIO_4MA)

#define LCM_GPIO_CFG_OFF(gpio, func) \
PCOM_GPIO_CFG(gpio, func, GPIO_OUTPUT, GPIO_PULL_DOWN, GPIO_4MA)

static struct wake_lock panel_idle_lock;
static DEFINE_MUTEX(panel_lock);

static struct vreg *V_LCMIO_1V8;
static struct vreg *V_LCMIO_3V;

static int lgwvga_panel_blank(struct msm_lcdc_panel_ops *panel_data);
static int lgwvga_panel_unblank(struct msm_lcdc_panel_ops *panel_data);
static int lgwvga_panel_init(struct msm_lcdc_panel_ops *ops);
static int sharpwvga_panel_blank(struct msm_lcdc_panel_ops *panel_data);
static int sharpwvga_panel_unblank(struct msm_lcdc_panel_ops *panel_data);
static int sharpwvga_panel_init(struct msm_lcdc_panel_ops *ops);
static int hitachiwvga_panel_init(struct msm_lcdc_panel_ops *ops);
static int hitachiwvga_panel_blank(struct msm_lcdc_panel_ops *panel_data);
static int gpio_spi_send_cmd(u16 * dat, u32 size, u32 bit_len);

void mdp_color_enhancement(const struct mdp_reg *reg_seq, int size);

/*  [DISPLAY]: color enhancement */
static struct mdp_reg primodd_color_v105[] = {
       {0x93400, 0x0211, 0x0},
       {0x93404, 0xFFF2, 0x0},
       {0x93408, 0xFFFF, 0x0},
       {0x9340C, 0xFFF8, 0x0},
       {0x93410, 0x0209, 0x0},
       {0x93414, 0xFFFC, 0x0},
       {0x93418, 0xFFF8, 0x0},
       {0x9341C, 0xFFF4, 0x0},
       {0x93420, 0x0217, 0x0},
       {0x93600, 0x0000, 0x0},
       {0x93604, 0x00FF, 0x0},
       {0x93608, 0x0000, 0x0},
       {0x9360C, 0x00FF, 0x0},
       {0x93610, 0x0000, 0x0},
       {0x93614, 0x00FF, 0x0},
       {0x93680, 0x0000, 0x0},
       {0x93684, 0x00FF, 0x0},
       {0x93688, 0x0000, 0x0},
       {0x9368C, 0x00FF, 0x0},
       {0x93690, 0x0000, 0x0},
       {0x93694, 0x00FF, 0x0},
       {0x90070, 0xCD298008, 0x0}
};

static int primotd_mdp_color_enhance(void)
{
       mdp_color_enhancement(primodd_color_v105, ARRAY_SIZE(primodd_color_v105));

       return 0;
}

/*Hitachi init command*/

static u16 hitachi_spi_exit_sleep_mode[] = {
// set address mode
	0x0036,	0x0100,
// set pixel format
	0x003a,	0x0177,
// exit sleep mode
	0x0011,
};

static u16 hitachi_spi_enter_sleep_mode[] = {
	0x0010,
};

static u16 hitachi_spi_display_on[] = {
	// manufacturer command
	0x00b0,	0x0104,
	// panel driving setting 2
	0x00c1,	0x0143,	0x0131,	0x0100,
	// manufacturer command
	0x00b0,	0x0103,
	//set display on
	0x0029,
};

static u16 hitachi_spi_display_off[] = {
	0x0028,	// panel off
};

static u16 hitachi_spi_adjust_bright[] = {
	//Manufacture Command Access Protect Command
	0x00B0,	0x0104,
	//Back Light Control(2) Command
	0x00B9,	0x0100,	0x01FF,
	//Manufacture Command Access Protect Command
	0x00B0,	0x0103,
};

static u16 hitachi_spi_set_bright[] = {
	//Manufacture Command Access Protect Command
	0x00B0,	0x0104,
	//Back Light Control(1) Command
	0x00B8,	0x0101, //BLCM,BLCON
	0x0103, 0x0103, //THREW0 THREW1
	0x01FF, 0x01FF, //ULMTW0 ULMTW1
	0x01ED, 0x01ED, //LLMTW0 LLMTW1
	0x0102, 0x0118, //PITCHW CGAPW
	0x0110, 0x0110, //LNCOM0,COEFK0 LNCOM1,COEFK1
	0x0137, 0x015A, //TBL3 TBL4
	0x0187, 0x01BE, //TBL5 TBL6
	0x01FF, //TBL7
	0x0100,	0x0100,	0x0100,	0x0100,
	//Back Light Control(2) Command
	0x00B9,	0x0100,	0x01FF,	0x0102,	0x0108,
	//Manufacture Command Access Protect Command
	0x00B0,	0x0103,
};

/*lg init command*/
static u16 lg_spi_sleep_out[] = {
	0x0011,
};

static u16 lg_spi_display_on[] = {
	0x0029,						//panel on
};

static u16 lg_spi_sleep_in[] = {
	0x0010,
};

static u16 lg_spi_display_off[] = {
	0x0028,						// panel off
};
#if 0
static u16 lg_spi_deep_standby_in[] = {
	0x00c1,
};
#endif

static u16 lg_spi_set_bright[] = {
/*Set backlight Control*/
	0x00c8,	0x0111,	0x0103,
/*Write Display Brightness*/
	0x0051,	0x0100,
/*write contrl display*/
	0x0053,	0x0124,
};

static u16 lg_spi_adjust_bright[] = {
/*Write Display Brightness*/
	0x0051,	0x01FF,
};

static u16 lg_spi_disp_mode_setting[] = {
/*Display inversion*/
	0x0020,
/*Memory access control*/
	0x0036,	0x0100,
/*Interface pixel format*/
	0x003a,	0x0170,
/*RGB Interface Setting*/
	0x00b1,	0x0100,
	0x011f,	0x011c,
/*Panel Chaacteristics setting*/
	0x00b2,	0x0120,
	0x01c8,
/*Panel Driver setting*/
	0x00b3,	0x0100,
/*Display Mode control*/
	0x00b4,	0x0104,
/*Display control 1*/
	0x00b5,	0x0120,0x0110,0x0110,0x0100,0x0100,
/*Display control 2*/
	0x00b6,	0x0103,	0x010f,	0x0102,	0x0140,	0x0110,	0x01e8,
};

static u16 lg_spi_power_setting[] = {
/*Internal Oscillator Setting*/
	0x00c0,	0x0101,	0x0118,
/*Power Control 1*/
	0x00c1,	0x0108,
/*Power Control 2*/
	0x00c2,	0x0100,
/*Power Control 3*/
	0x00c3,	0x0107,	0x0105,	0x0105,	0x0105,	0x0107,
/*Power Control 4*/
	0x00c4,	0x0112,	0x0124,	0x0112,	0x0112,	0x0105,	0x014c,
/*Default Vcom*/
	0x00f9, 0x0140,
/*Power Contorl 6*/
	0x00c6, 0x0141, 0x0163, 0x0103,
};

#if 0
static u16 lg_spi_cabc_setting[] = {
/*Write CABC Minimum Brightness*/
	0x005e,	0x01b3,
/*Backlight Control*/
	0x00c8, 0x0111, 0x0103,
/*Write Brightness*/
	0x0051, 0x01ff,
/*Write Control Display*/
	0x0053, 0x012c,
/*Write content adaptive brightness control*/
	0x0055, 0x0101,
};
#endif

static u16 lg_spi_gamma_setting[] = {
/*Set Positive Gamma Curve for Red*/
	0x00d0,	0x0103,	0x0110,	0x0173,	0x0107,	0x0100,	0x0101,	0x0150,	0x0113,	0x0102,
/*Set Negative Gamma Curve for Red*/
	0x00d1,	0x0103,	0x0110,	0x0173,	0x0107,	0x0100,	0x0102,	0x0150,	0x0113,	0x0102,
/*Set Positive Gamma Curve for Green*/
	0x00d2,	0x0103,	0x0110,	0x0173,	0x0107,	0x0100,	0x0101,	0x0150,	0x0113,	0x0102,
/*Set Negative Gamma Curve for Green*/
	0x00d3,	0x0103,	0x0110,	0x0173,	0x0107,	0x0100,	0x0102,	0x0150,	0x0113,	0x0102,
/*Set Positive Gamma Curve for Blue*/
	0x00d4,	0x0103,	0x0110,	0x0173,	0x0107,	0x0100,	0x0101,	0x0150,	0x0113,	0x0102,
/*Set Negative Gamma Curve for Blue*/
	0x00d5,	0x0103,	0x0110,	0x0173,	0x0107,	0x0100,	0x0102,	0x0150,	0x0113,	0x0102,
};

static u16 sharp_spi_sleep_in[] = {
	0x2010,	 0x0000,
};

static u16 sharp_spi_display_off[] = {
	0x2028,  0x0000,
};

static u16 sharp_spi_adjust_brightness[] = {
	0x2051,  0x0000, 0x40f0,
};

static u16 sharp_spi_enable_bright[] = {
       0x2051,  0x0000, 0x4000,
       0x2053,  0x0000, 0x402c,
};

static u16 sharp_spi_exit_sleep[] = {
	0x2011,	 0x0000,
};

static u16 sharp_spi_display_on[] = {
	0x2029,  0x0000,
};

static u16 sharp_spi_cabc_enable[] = {
       0x2055,  0x0000, 0x4001,
};

static u16 sharp_spi_enable_access_command_2_code[] = {
	0x20ff, 0x0000, 0x4080,
	0x20ff, 0x0001, 0x4009,
	0x20ff, 0x0002, 0x4001,
	0x20ff, 0x0003, 0x4001,
	0x20ff, 0x0080, 0x4080,
	0x20ff, 0x0081, 0x4009,
};

static u16 sharp_spi_panel_goa_settings[] = {
	0x20ce, 0x0097, 0x4026,
	0x20ce, 0x009a, 0x4027,
	0x20cf, 0x00c7, 0x4088,
};

static u16 sharp_spi_gamma_setting[] = {
	0x20E1, 0x0000, 0x4000,
	0x20E1, 0x0001, 0x400A,
	0x20E1, 0x0002, 0x4011,
	0x20E1, 0x0003, 0x400F,
	0x20E1, 0x0004, 0x4009,
	0x20E1, 0x0005, 0x4011,
	0x20E1, 0x0006, 0x400D,
	0x20E1, 0x0007, 0x400B,
	0x20E1, 0x0008, 0x4002,
	0x20E1, 0x0009, 0x4006,
	0x20E1, 0x000A, 0x4006,
	0x20E1, 0x000B, 0x4003,
	0x20E1, 0x000C, 0x4010,
	0x20E1, 0x000D, 0x4014,
	0x20E1, 0x000E, 0x4010,
	0x20E1, 0x000F, 0x4006,
//sharp_spi_gamma_setting_negative
	0x20E2, 0x0000, 0x4000,
	0x20E2, 0x0001, 0x400A,
	0x20E2, 0x0002, 0x4011,
	0x20E2, 0x0003, 0x400F,
	0x20E2, 0x0004, 0x4009,
	0x20E2, 0x0005, 0x4011,
	0x20E2, 0x0006, 0x400D,
	0x20E2, 0x0007, 0x400B,
	0x20E2, 0x0008, 0x4002,
	0x20E2, 0x0009, 0x4006,
	0x20E2, 0x000A, 0x4006,
	0x20E2, 0x000B, 0x4003,
	0x20E2, 0x000C, 0x4010,
	0x20E2, 0x000D, 0x4014,
	0x20E2, 0x000E, 0x4010,
	0x20E2, 0x000F, 0x4006,
//sharp_spi_gamma_setting_red
	0x20EC, 0x0000, 0x4030,
	0x20EC, 0x0001, 0x4053,
	0x20EC, 0x0002, 0x4053,
	0x20EC, 0x0003, 0x4055,
	0x20EC, 0x0004, 0x4034,
	0x20EC, 0x0005, 0x4033,
	0x20EC, 0x0006, 0x4043,
	0x20EC, 0x0007, 0x4044,
	0x20EC, 0x0008, 0x4044,
	0x20EC, 0x0009, 0x4044,
	0x20EC, 0x000A, 0x4044,
	0x20EC, 0x000B, 0x4044,
	0x20EC, 0x000C, 0x4044,
	0x20EC, 0x000D, 0x4044,
	0x20EC, 0x000E, 0x4044,
	0x20EC, 0x000F, 0x4044,
	0x20EC, 0x0010, 0x4044,
	0x20EC, 0x0011, 0x4034,
	0x20EC, 0x0012, 0x4044,
	0x20EC, 0x0013, 0x4034,
	0x20EC, 0x0014, 0x4044,
	0x20EC, 0x0015, 0x4043,
	0x20EC, 0x0016, 0x4054,
	0x20EC, 0x0017, 0x4044,
	0x20EC, 0x0018, 0x4033,
	0x20EC, 0x0019, 0x4043,
	0x20EC, 0x001A, 0x4033,
	0x20EC, 0x001B, 0x4044,
	0x20EC, 0x001C, 0x4054,
	0x20EC, 0x001D, 0x4055,
	0x20EC, 0x001E, 0x4034,
	0x20EC, 0x001F, 0x4044,
	0x20EC, 0x0020, 0x4044,
//sharp_spi_gamma_setting_green
	0x20ED, 0x0000, 0x4040,
	0x20ED, 0x0001, 0x4044,
	0x20ED, 0x0002, 0x4054,
	0x20ED, 0x0003, 0x4055,
	0x20ED, 0x0004, 0x4044,
	0x20ED, 0x0005, 0x4033,
	0x20ED, 0x0006, 0x4044,
	0x20ED, 0x0007, 0x4044,
	0x20ED, 0x0008, 0x4044,
	0x20ED, 0x0009, 0x4044,
	0x20ED, 0x000A, 0x4044,
	0x20ED, 0x000B, 0x4044,
	0x20ED, 0x000C, 0x4044,
	0x20ED, 0x000D, 0x4044,
	0x20ED, 0x000E, 0x4044,
	0x20ED, 0x000F, 0x4044,
	0x20ED, 0x0010, 0x4044,
	0x20ED, 0x0011, 0x4044,
	0x20ED, 0x0012, 0x4044,
	0x20ED, 0x0013, 0x4043,
	0x20ED, 0x0014, 0x4044,
	0x20ED, 0x0015, 0x4044,
	0x20ED, 0x0016, 0x4044,
	0x20ED, 0x0017, 0x4044,
	0x20ED, 0x0018, 0x4034,
	0x20ED, 0x0019, 0x4044,
	0x20ED, 0x001A, 0x4044,
	0x20ED, 0x001B, 0x4034,
	0x20ED, 0x001C, 0x4055,
	0x20ED, 0x001D, 0x4044,
	0x20ED, 0x001E, 0x4044,
	0x20ED, 0x001F, 0x4044,
	0x20ED, 0x0020, 0x4044,
//sharp_spi_gamma_setting_blue
	0x20EE, 0x0000, 0x4030,
	0x20EE, 0x0001, 0x4053,
	0x20EE, 0x0002, 0x4055,
	0x20EE, 0x0003, 0x4054,
	0x20EE, 0x0004, 0x4044,
	0x20EE, 0x0005, 0x4033,
	0x20EE, 0x0006, 0x4043,
	0x20EE, 0x0007, 0x4044,
	0x20EE, 0x0008, 0x4054,
	0x20EE, 0x0009, 0x4044,
	0x20EE, 0x000A, 0x4044,
	0x20EE, 0x000B, 0x4044,
	0x20EE, 0x000C, 0x4044,
	0x20EE, 0x000D, 0x4044,
	0x20EE, 0x000E, 0x4044,
	0x20EE, 0x000F, 0x4044,
	0x20EE, 0x0010, 0x4044,
	0x20EE, 0x0011, 0x4044,
	0x20EE, 0x0012, 0x4044,
	0x20EE, 0x0013, 0x4043,
	0x20EE, 0x0014, 0x4043,
	0x20EE, 0x0015, 0x4044,
	0x20EE, 0x0016, 0x4045,
	0x20EE, 0x0017, 0x4043,
	0x20EE, 0x0018, 0x4044,
	0x20EE, 0x0019, 0x4044,
	0x20EE, 0x001A, 0x4044,
	0x20EE, 0x001B, 0x4043,
	0x20EE, 0x001C, 0x4055,
	0x20EE, 0x001D, 0x4044,
	0x20EE, 0x001E, 0x4044,
	0x20EE, 0x001F, 0x4034,
	0x20EE, 0x0020, 0x4044,
};

#define DEFAULT_BRIGHTNESS      PWM_USER_DEF

#define PWM_USER_DEF	 	143
#define PWM_USER_MIN		30
#define PWM_USER_DIM		11
#define PWM_USER_MAX		255

#define PWM_LG_DEF		166
#define PWM_LG_MIN		11
#define PWM_LG_MAX		242

#define PWM_SHARP_DEF		175
#define PWM_SHARP_MIN		8
#define PWM_SHARP_MAX		255

enum led_brightness brightness_value = DEFAULT_BRIGHTNESS;

static struct cabc_t {
	struct led_classdev lcd_backlight;
	struct msm_mddi_client_data *client_data;
	struct mutex lock;
	unsigned long status;
	int last_shrink_br;
} cabc;

enum {
	GATE_ON = 1 << 0,
};

unsigned int g_unblank_stage = 0;
extern unsigned long msm_fb_base;

static int
primotd_shrink_pwm(int brightness, int user_def,
		int user_min, int user_max, int panel_def,
		int panel_min, int panel_max)
{
	if (brightness < PWM_USER_DIM)
		return 0;

	if (brightness < user_min)
		return panel_min;

	if (brightness > user_def) {
		brightness = (panel_max - panel_def) *
			(brightness - user_def) /
			(user_max - user_def) +
			panel_def;
	} else {
			brightness = (panel_def - panel_min) *
			(brightness - user_min) /
			(user_def - user_min) +
			panel_min;
	}
	return brightness;
}

static void
lg_set_brightness(struct led_classdev *led_cdev,
				enum led_brightness val)
{

	unsigned int shrink_br = val;

	if (test_bit(GATE_ON, &cabc.status) == 0)
		return;

	shrink_br = primotd_shrink_pwm(val, PWM_USER_DEF,
				PWM_USER_MIN, PWM_USER_MAX, PWM_LG_DEF,
				PWM_LG_MIN, PWM_LG_MAX);

	if (cabc.last_shrink_br == shrink_br) {
		pr_info("[BKL] identical shrink_br");
		return;
	}
	mutex_lock(&cabc.lock);
	lg_spi_adjust_bright[1] = 0x0100 | shrink_br;
	gpio_spi_send_cmd(lg_spi_adjust_bright, ARRAY_SIZE(lg_spi_adjust_bright), 9);

	/* Update the last brightness */
	cabc.last_shrink_br = shrink_br;
	brightness_value = val;
	mutex_unlock(&cabc.lock);
}


static void
hitachi_set_brightness(struct led_classdev *led_cdev,
				enum led_brightness val)
{

	unsigned int shrink_br = val;

	if (test_bit(GATE_ON, &cabc.status) == 0)
		return;
	shrink_br = primotd_shrink_pwm(val, PWM_USER_DEF,
				PWM_USER_MIN, PWM_USER_MAX, PWM_LG_DEF,
				PWM_LG_MIN, PWM_LG_MAX);

	if (cabc.last_shrink_br == shrink_br) {
		pr_info("[BKL] identical shrink_br");
		return;
	}
	mutex_lock(&cabc.lock);
	hitachi_spi_adjust_bright[4] = 0x0100 | shrink_br;

	gpio_spi_send_cmd(hitachi_spi_adjust_bright, ARRAY_SIZE(hitachi_spi_adjust_bright), 9);

	/* Update the last brightness */
	cabc.last_shrink_br = shrink_br;
	brightness_value = val;
	mutex_unlock(&cabc.lock);
}

static void
sharp_set_brightness(struct led_classdev *led_cdev,
				enum led_brightness val)
{
	unsigned int shrink_br = val;

	if (test_bit(GATE_ON, &cabc.status) == 0)
		return;

	shrink_br = primotd_shrink_pwm(val, PWM_USER_DEF,
				PWM_USER_MIN, PWM_USER_MAX, PWM_SHARP_DEF,
				PWM_SHARP_MIN, PWM_SHARP_MAX);

	if (cabc.last_shrink_br == shrink_br) {
		pr_info("[BKL] identical shrink_br");
		return;
	}
	mutex_lock(&cabc.lock);

	sharp_spi_adjust_brightness[2] = 0x4000 | shrink_br;

	gpio_spi_send_cmd(sharp_spi_adjust_brightness, ARRAY_SIZE(sharp_spi_adjust_brightness), 16);

	/* Update the last brightness */
	cabc.last_shrink_br = shrink_br;
	brightness_value = val;
	mutex_unlock(&cabc.lock);
}

static enum led_brightness
primotd_get_brightness(struct led_classdev *led_cdev)
{

	return brightness_value;
}

static void
primotd_backlight_switch(int on)
{
	enum led_brightness val;

	if (on) {
		printk(KERN_DEBUG "[DISP]turn on backlight\n");
		set_bit(GATE_ON, &cabc.status);
		val = cabc.lcd_backlight.brightness;
		/*LED core uses get_brightness for default value
		If the physical layer is not ready, we should not count on it*/
		if (val == 0)
			val = brightness_value;
		primotd_set_brightness(&cabc.lcd_backlight, val);

	} else {
		primotd_set_brightness(&cabc.lcd_backlight, 0);
		clear_bit(GATE_ON, &cabc.status);
	}

}

static int
primotd_backlight_probe(struct platform_device *pdev)
{
	int err = -EIO;
	LCMDBG(KERN_DEBUG "[DISP]%s(%d)\n", __func__, __LINE__);

	mutex_init(&cabc.lock);
	cabc.last_shrink_br = 0;
	cabc.client_data = pdev->dev.platform_data;
	cabc.lcd_backlight.name = "lcd-backlight";
	cabc.lcd_backlight.brightness_set = primotd_set_brightness;
	cabc.lcd_backlight.brightness_get = primotd_get_brightness;
	err = led_classdev_register(&pdev->dev, &cabc.lcd_backlight);
	if (err)
		goto err_register_lcd_bl;

	return 0;

err_register_lcd_bl:
	led_classdev_unregister(&cabc.lcd_backlight);
	return err;
}

/*-------------------------Platform data--------------------*/

/*-------------------------SHARP Panel -----------------------*/
static struct msm_lcdc_timing sharpwvga_lcdc_timing = {
	.clk_rate		= 26628480,	 //56 FPS
	.hsync_pulse_width	= 2,
	.hsync_back_porch	= 20,
	.hsync_front_porch	= 20,
	.hsync_skew		= 0,
	.vsync_pulse_width	= 1,
	.vsync_back_porch	= 16,
	.vsync_front_porch	= 15,
	.vsync_act_low		= 1,
	.hsync_act_low		= 1,
	.den_act_low		= 0,
};

static struct msm_fb_data sharpwvga_lcdc_fb_data = {
	.xres		= 480,
	.yres		= 800,
	.width		= 48,
	.height		= 80,
	.output_format	= 0,
};

/*-------------------------LG Panel -----------------------*/
static struct msm_lcdc_timing lgwvga_lcdc_timing = {
	.clk_rate		= 26640000,
	.hsync_pulse_width	= 8,
	.hsync_back_porch	= 40,
	.hsync_front_porch	= 8,
	.hsync_skew		= 0,
	.vsync_pulse_width	= 8,
	.vsync_back_porch	= 12,
	.vsync_front_porch	= 8,
	.vsync_act_low		= 1,
	.hsync_act_low		= 1,
	.den_act_low		= 0,
};

static struct msm_fb_data lgwvga_lcdc_fb_data = {
	.xres		= 480,
	.yres		= 800,
	.width		= 48,
	.height		= 80,
	.output_format	= 0,
};

/*-------------------------Hitachi Panel -----------------------*/
static struct msm_lcdc_timing hitachiwvga_lcdc_timing = {
		.clk_rate		= 28700000,
		//.clk_rate		= 26798125,
		.hsync_pulse_width	= 2,
		.hsync_back_porch	= 2,
		.hsync_front_porch	= 100,
		.hsync_skew 	= 0,
		.vsync_pulse_width	= 2,
		.vsync_back_porch	= 10,
		.vsync_front_porch	= 8,
		.vsync_act_low		= 1,
		.hsync_act_low		= 1,
		.den_act_low		= 0,
	};

static struct msm_fb_data hitachiwvga_lcdc_fb_data = {
		.xres		= 480,
		.yres		= 800,
		.width		= 48,
		.height 	= 80,
		.output_format	= 0,
	};

/*--------------------------Lcdc-----------------------------*/
static struct msm_lcdc_panel_ops sharpwvga_lcdc_panel_ops = {
	.init = sharpwvga_panel_init,
	.blank = sharpwvga_panel_blank,
	.unblank = sharpwvga_panel_unblank,
	.mdp_color_enhance = primotd_mdp_color_enhance,
};

static struct msm_lcdc_panel_ops lgwvga_lcdc_panel_ops = {
	.init = lgwvga_panel_init,
	.blank = lgwvga_panel_blank,
	.unblank = lgwvga_panel_unblank,
	.mdp_color_enhance = primotd_mdp_color_enhance,
};

static struct msm_lcdc_panel_ops hitachiwvga_lcdc_panel_ops = {
	.init = hitachiwvga_panel_init,
	.blank = hitachiwvga_panel_blank,
	.unblank = hitachiwvga_panel_init,
};

static struct resource resources_msm_fb[] = {
	{
		.start = MSM_FB_BASE,
		.end = MSM_FB_BASE + MSM_FB_SIZE - 1,
		.flags = IORESOURCE_MEM,
	},
};

static struct msm_lcdc_platform_data sharpwvga_lcdc_platform_data = {
	.panel_ops	= &sharpwvga_lcdc_panel_ops,
	.fb_id		= 0,
	.fb_resource = &resources_msm_fb[0],
	.timing = &sharpwvga_lcdc_timing,
	.fb_data = &sharpwvga_lcdc_fb_data,
};

static struct msm_lcdc_platform_data lgwvga_lcdc_platform_data = {
	.panel_ops	= &lgwvga_lcdc_panel_ops,
	.fb_id		= 0,
	.fb_resource = &resources_msm_fb[0],
	.timing = &lgwvga_lcdc_timing,
	.fb_data = &lgwvga_lcdc_fb_data,
};

static struct msm_lcdc_platform_data hitachiwvga_lcdc_platform_data = {
	.panel_ops	= &hitachiwvga_lcdc_panel_ops,
	.fb_id		= 0,
	.fb_resource = &resources_msm_fb[0],
	.timing = &hitachiwvga_lcdc_timing,
	.fb_data = &hitachiwvga_lcdc_fb_data,
};

static struct platform_device wvga_lcdc_device = {
		.name	= "msm_mdp_lcdc",
		.id = -1,
		.dev	= {
			.platform_data = NULL,
		},
};


/*------------------------Backlight -----------------------*/
static struct platform_device panel_backlight = {
		.name = "priotd-backlight",
};

static struct platform_driver wvga_backlight_driver = {
		.probe		= primotd_backlight_probe,
		.driver 	= {
			.name	= "priotd-backlight",
			.owner	= THIS_MODULE,
		},
};

static void config_gpio_table(uint32_t *table, int len)
{
	int n, rc;
	for (n = 0; n < len; n++) {
		rc = gpio_tlmm_config(table[n], GPIO_CFG_ENABLE);
		if (rc) {
			pr_err("[DISP]%s: gpio_tlmm_config(%#x)=%d\n",
				__func__, table[n], rc);
			break;
		}
	}

}

/* ----------------------------DISP GPIO-------------------------------- */
static unsigned int  display_on_gpio_table[] = {
	LCM_GPIO_CFG(PRIMOTD_LCD_PCLK, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_DE, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_VSYNC, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_HSYNC, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_G0, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_G1, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_G2, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_G3, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_G4, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_G5, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_G6, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_G7, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_B0, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_B1, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_B2, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_B3, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_B4, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_B5, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_B6, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_B7, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_R0, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_R1, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_R2, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_R3, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_R4, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_R5, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_R6, 1),
	LCM_GPIO_CFG(PRIMOTD_LCD_R7, 1),
	PCOM_GPIO_CFG(PRIMOTD_LCD_RST_ID1, 0, GPIO_OUTPUT, GPIO_NO_PULL, GPIO_2MA),
	PCOM_GPIO_CFG(PRIMOTD_LCD_ID0, 0, GPIO_INPUT, GPIO_NO_PULL, GPIO_2MA),
	PCOM_GPIO_CFG(PRIMOTD_LCD_SPI_DIN, 0, GPIO_OUTPUT, GPIO_NO_PULL, GPIO_2MA),
	PCOM_GPIO_CFG(PRIMOTD_LCD_SPI_CS1, 0, GPIO_OUTPUT, GPIO_NO_PULL, GPIO_2MA),
	PCOM_GPIO_CFG(PRIMOTD_LCD_SPI_CLK, 0, GPIO_OUTPUT, GPIO_NO_PULL, GPIO_2MA),
	PCOM_GPIO_CFG(PRIMOTD_LCD_SPI_DOUT,0, GPIO_OUTPUT, GPIO_NO_PULL, GPIO_2MA),
};

static unsigned int display_off_gpio_table[] = {
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_PCLK, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_DE, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_VSYNC, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_HSYNC, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_G0, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_G1, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_G2, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_G3, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_G4, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_G5, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_G6, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_G7, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_B0, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_B1, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_B2, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_B3, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_B4, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_B5, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_B6, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_B7, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_R0, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_R1, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_R2, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_R3, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_R4, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_R5, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_R6, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_R7, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_RST_ID1, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_ID0, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_SPI_DIN, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_SPI_CS1, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_SPI_CLK, 0),
	LCM_GPIO_CFG_OFF(PRIMOTD_LCD_SPI_DOUT, 0),
};

static int panel_gpio_switch(int on)
{
	config_gpio_table(
		!!on ? display_on_gpio_table : display_off_gpio_table,
		!!on ? ARRAY_SIZE(display_on_gpio_table) : ARRAY_SIZE(display_off_gpio_table));

	return 0;
}

static int panel_power(int on)
{
	int rc = 0;

	printk(KERN_INFO "[DISP]%s: %d\n", __func__, on);

	if (on) {
		rc = vreg_enable(V_LCMIO_1V8);
		rc = vreg_set_level(V_LCMIO_1V8, 1800);
	}
	if (rc) {
		pr_err("%s: LDO19 vreg enable failed (%d)\n",
		__func__, rc);
		return -1;
	}

	if (on){
		rc = vreg_enable(V_LCMIO_3V);
		rc = vreg_set_level(V_LCMIO_3V, 3000);
	}
	if (rc) {
		pr_err("%s: LDO20 vreg enable failed (%d)\n",
			__func__, rc);
		return -1;
	}

	if(!on) {
		rc = vreg_disable(V_LCMIO_1V8);
		rc = vreg_disable(V_LCMIO_3V);
	}

	if (rc) {
		pr_err("%s: LDO19, 20 vreg disable failed (%d)\n",
		__func__, rc);
		return -1;
	}

	return 0;
}

static int primotd_detect_panel(void)
{
	int panel_id = PANEL_ID_PRITD_LG; /*set primary source to default*/
	printk("[DISP]panel_type = %d \n",panel_type);

	if(panel_type == PANEL_ID_PRITD_SHARP){
		panel_id = PANEL_ID_PRITD_SHARP;
		PanelVendor = "SHARP";
		PanelNAME = "LH400WV5-SD02";
		PanelSize = "wvga";
		printk("[DISP]Panle ID = %d type = PROTD_SHARP\n", panel_id);
		return panel_id;
	}
	else if (panel_type == PANEL_ID_PRITD_LG){
		panel_id = PANEL_ID_PRITD_LG;
		PanelVendor = "LG";
		PanelNAME = "LH400WV5-SD02";
		PanelSize = "wvga";
		printk("[DISP]Panle ID = %d type = PROTD_LG\n", panel_id);
		}
	else if (panel_type == PANEL_ID_PRITD_HITACHI){
		panel_id = PANEL_ID_PRITD_HITACHI;
		PanelVendor = "HITACHI";
		PanelNAME = "TX10D130VM0AAA";
		PanelSize = "wvga";
		printk("[DISP]Panle ID = %d type = PROTD_HITACHI\n", panel_id);
		}

	return panel_id;
}

static int gpio_spi_send_cmd(u16 * dat, u32 size, u32 bit_len)
{
	u32 bit_cnt = bit_len;
	u16 *val = dat;

	gpio_set_value(PRIMOTD_LCD_SPI_CS1, 1);
	udelay(1);

	for (; size; size--)
	{
		bit_cnt = bit_len;
		gpio_set_value(PRIMOTD_LCD_SPI_CS1, 0);
		udelay(1);
		while (bit_cnt)
		{
			bit_cnt--;
			if ((*val >> bit_cnt) & 1)
			{
				  gpio_set_value(PRIMOTD_LCD_SPI_DOUT, 1);
			} else
			{
				  gpio_set_value(PRIMOTD_LCD_SPI_DOUT, 0);
			}

			udelay(1);
			gpio_set_value(PRIMOTD_LCD_SPI_CLK, 0);

			udelay(1);
			gpio_set_value(PRIMOTD_LCD_SPI_CLK, 1);
			udelay(1);
		}
		val++;
		udelay(1);

		gpio_set_value(PRIMOTD_LCD_SPI_CS1, 1);
	}

	gpio_set_value(PRIMOTD_LCD_SPI_DOUT,0);
	gpio_set_value(PRIMOTD_LCD_SPI_CLK, 0);
	gpio_set_value(PRIMOTD_LCD_SPI_CS1, 0);
	return 0;
}


static int hitachiwvga_panel_blank(struct msm_lcdc_panel_ops *panel_data)
{
		int ret;
		LCMDBG("[DISP]%s\n", __func__);

		mutex_lock(&panel_lock);

		ret = gpio_spi_send_cmd(hitachi_spi_display_off,ARRAY_SIZE(hitachi_spi_display_off),9);
		hr_msleep(130);

		ret = gpio_spi_send_cmd(hitachi_spi_enter_sleep_mode,ARRAY_SIZE(hitachi_spi_enter_sleep_mode),9);
		hr_msleep(80);

		if (ret)
			goto err_blank_panel;

		gpio_set_value(PRIMOTD_LCD_RST_ID1, 0);
		hr_msleep(120);

		ret = panel_power(0);
		if (ret)
			return ret;

		ret = panel_gpio_switch(0);
		if (ret)
			return ret;

		primotd_backlight_switch(LED_OFF);

		mutex_unlock(&panel_lock);

		return 0;

err_blank_panel:
	pr_err("%s: blank_panel failed\n", __func__);
	return ret;
}

static int lgwvga_panel_blank(struct msm_lcdc_panel_ops *panel_data)
{
		int ret;
		LCMDBG("[DISP]%s\n", __func__);
		mutex_lock(&panel_lock);

		ret = gpio_spi_send_cmd(lg_spi_display_off,ARRAY_SIZE(lg_spi_display_off),9);
		ret = gpio_spi_send_cmd(lg_spi_sleep_in,ARRAY_SIZE(lg_spi_sleep_in),9);
		hr_msleep(100);

		if (ret)
			goto err_blank_panel;

		gpio_set_value(PRIMOTD_LCD_RST_ID1, 0);
		hr_msleep(120);

		ret = panel_power(0);
		if (ret)
			return ret;

		ret = panel_gpio_switch(0);
		if (ret)
			return ret;

		primotd_backlight_switch(LED_OFF);

		mutex_unlock(&panel_lock);

		return 0;
err_blank_panel:
	pr_err("%s: blank_panel failed\n", __func__);

	return ret;
}

static int lgwvga_panel_unblank(struct msm_lcdc_panel_ops *ops)
{
		LCMDBG("%s()\n", __func__);

		wake_lock(&panel_idle_lock);
		mutex_lock(&panel_lock);

		//ret = gpio_spi_send_cmd(lg_spi_cabc_setting, ARRAY_SIZE(lg_spi_cabc_setting), 9);
		hr_msleep(5);

		primotd_backlight_switch(LED_FULL);

		LCMDBG("%s() DONE\n", __func__);

		mutex_unlock(&panel_lock);
		wake_unlock(&panel_idle_lock);

		return 0;
}

static int lgwvga_panel_init(struct msm_lcdc_panel_ops *ops)
{
		int ret;

		LCMDBG("[DISP]%s()\n", __func__);

		wake_lock(&panel_idle_lock);
		mutex_lock(&panel_lock);

		ret = panel_gpio_switch(1);
		if (ret)
			return ret;

		hr_msleep(10);

		ret = panel_power(1);
		if (ret)
			return ret;

		hr_msleep(10);

		gpio_set_value(PRIMOTD_LCD_RST_ID1, 0);
		hr_msleep(1);
		gpio_set_value(PRIMOTD_LCD_RST_ID1, 1);
		hr_msleep(10);

		ret = gpio_spi_send_cmd(lg_spi_disp_mode_setting,ARRAY_SIZE(lg_spi_disp_mode_setting), 9);

		ret = gpio_spi_send_cmd(lg_spi_power_setting,ARRAY_SIZE(lg_spi_power_setting), 9);

		ret = gpio_spi_send_cmd(lg_spi_gamma_setting,ARRAY_SIZE(lg_spi_gamma_setting), 9);
		ret = gpio_spi_send_cmd(lg_spi_set_bright, ARRAY_SIZE(lg_spi_set_bright), 9);

		ret = gpio_spi_send_cmd(lg_spi_sleep_out, ARRAY_SIZE(lg_spi_sleep_out), 9);
		hr_msleep(130);

		ret = gpio_spi_send_cmd(lg_spi_display_on, ARRAY_SIZE(lg_spi_display_on), 9);

		LCMDBG("[DISP]%s: Init DONE\n", __func__);

		mutex_unlock(&panel_lock);
		wake_unlock(&panel_idle_lock);

		return 0;
}

static int hitachiwvga_panel_init(struct msm_lcdc_panel_ops *ops)
{
		int ret;

		LCMDBG("[DISP]%s()\n", __func__);

		wake_lock(&panel_idle_lock);
		mutex_lock(&panel_lock);

		ret = panel_gpio_switch(1);
		if (ret)
			return ret;

		hr_msleep(10);

		ret = panel_power(1);
		if (ret)
			return ret;

		hr_msleep(10);

		gpio_set_value(PRIMOTD_LCD_RST_ID1, 0);
		hr_msleep(2);
		gpio_set_value(PRIMOTD_LCD_RST_ID1, 1);
		hr_msleep(10);

		hr_msleep(50);

		ret = gpio_spi_send_cmd(hitachi_spi_exit_sleep_mode,ARRAY_SIZE(hitachi_spi_exit_sleep_mode),9);
		hr_msleep(130);

		ret = gpio_spi_send_cmd(hitachi_spi_display_on,ARRAY_SIZE(hitachi_spi_display_on),9);
		hr_msleep(5);

		ret = gpio_spi_send_cmd(hitachi_spi_set_bright,ARRAY_SIZE(hitachi_spi_set_bright),9);
		hr_msleep(5);

		primotd_backlight_switch(LED_FULL);

		LCMDBG("[DISP]%s: Init DONE\n", __func__);

		mutex_unlock(&panel_lock);
		wake_unlock(&panel_idle_lock);

		return 0;
}

static int sharpwvga_panel_blank(struct msm_lcdc_panel_ops *panel_data)
{
		int ret;
		LCMDBG("[DISP]%s\n", __func__);
		mutex_lock(&panel_lock);

		ret = gpio_spi_send_cmd(sharp_spi_display_off,ARRAY_SIZE(sharp_spi_display_off),9);

		ret = gpio_spi_send_cmd(sharp_spi_sleep_in,ARRAY_SIZE(sharp_spi_sleep_in),9);
		hr_msleep(100);

		if (ret)
			goto err_blank_panel;

		gpio_set_value(PRIMOTD_LCD_RST_ID1, 0);
		hr_msleep(120);

		ret = panel_power(0);
		if (ret)
			return ret;

		ret = panel_gpio_switch(0);
		if (ret)
			return ret;

		primotd_backlight_switch(LED_OFF);

		mutex_unlock(&panel_lock);

		return 0;
err_blank_panel:
	pr_err("%s: blank_panel failed\n", __func__);

	return ret;
}

static int sharpwvga_panel_unblank(struct msm_lcdc_panel_ops *ops)
{
		LCMDBG("%s()\n", __func__);

		wake_lock(&panel_idle_lock);
		mutex_lock(&panel_lock);

		primotd_backlight_switch(LED_FULL);

		LCMDBG("%s() DONE\n", __func__);

		mutex_unlock(&panel_lock);
		wake_unlock(&panel_idle_lock);

		return 0;
}


static int sharpwvga_panel_init(struct msm_lcdc_panel_ops *ops)
{
		int ret;

		LCMDBG("[DISP]%s()\n", __func__);

		wake_lock(&panel_idle_lock);
		mutex_lock(&panel_lock);

		ret = panel_gpio_switch(1);
		if (ret)
			return ret;

		hr_msleep(10);

		ret = panel_power(1);
		if (ret)
			return ret;

		hr_msleep(10);

		gpio_set_value(PRIMOTD_LCD_RST_ID1, 0);
		hr_msleep(1);
		gpio_set_value(PRIMOTD_LCD_RST_ID1, 1);
		hr_msleep(20);

		ret = gpio_spi_send_cmd(sharp_spi_exit_sleep,ARRAY_SIZE(sharp_spi_exit_sleep),16);
		hr_msleep(120);

		ret = gpio_spi_send_cmd(sharp_spi_enable_access_command_2_code,ARRAY_SIZE(sharp_spi_enable_access_command_2_code),16);

		ret = gpio_spi_send_cmd(sharp_spi_panel_goa_settings,ARRAY_SIZE(sharp_spi_panel_goa_settings),16);

		ret = gpio_spi_send_cmd(sharp_spi_gamma_setting,ARRAY_SIZE(sharp_spi_gamma_setting),16);

		ret = gpio_spi_send_cmd(sharp_spi_enable_bright,ARRAY_SIZE(sharp_spi_enable_bright),16);

		ret = gpio_spi_send_cmd(sharp_spi_cabc_enable,ARRAY_SIZE(sharp_spi_cabc_enable),16);

		ret = gpio_spi_send_cmd(sharp_spi_display_on,ARRAY_SIZE(sharp_spi_display_on),16);

		LCMDBG("[DISP]%s: Init DONE\n", __func__);

		mutex_unlock(&panel_lock);
		wake_unlock(&panel_idle_lock);

		return 0;
}
/*-----------------------mdp----------------------*/

static struct msm_mdp_platform_data mdp_pdata = {
	.overrides = 0,
	.color_format = MSM_MDP_OUT_IF_FMT_RGB888,
};

static ssize_t panel_vendor_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	ssize_t ret = 0;

	sprintf(buf, "%s %s %s\n", PanelVendor, PanelNAME, PanelSize);
	ret = strlen(buf) + 1;

	return ret;
}

static DEVICE_ATTR(panel, 0444, panel_vendor_show, NULL);
static struct kobject *android_display;

static int display_sysfs_init(void)
{
	int ret ;
	printk(KERN_INFO "display_sysfs_init : kobject_create_and_add\n");
	android_display = kobject_create_and_add("android_display", NULL);
	if (android_display == NULL) {
		printk(KERN_INFO "display_sysfs_init: subsystem_register " \
		"failed\n");
		ret = -ENOMEM;
		return ret ;
	}
	printk(KERN_INFO "display_sysfs_init : sysfs_create_file\n");
	ret = sysfs_create_file(android_display, &dev_attr_panel.attr);
	if (ret) {
		printk(KERN_INFO "display_sysfs_init : sysfs_create_file " \
		"failed\n");
		kobject_del(android_display);
	}

	return 0 ;
}
static void lcdc_platform_data_load(void)
{
	int panel_id;

	panel_id = primotd_detect_panel();

	if(PANEL_ID_PRITD_LG == panel_id){
		wvga_lcdc_device.dev.platform_data = &lgwvga_lcdc_platform_data;
		primotd_set_brightness = lg_set_brightness;
		printk(KERN_INFO "[DISP] LG platform data loaded\n");
		}
	else if(PANEL_ID_PRITD_HITACHI== panel_id){
		wvga_lcdc_device.dev.platform_data = &hitachiwvga_lcdc_platform_data;
		primotd_set_brightness = hitachi_set_brightness;
		printk(KERN_INFO "[DISP] HITACHI platform data loaded\n");
		}
	else if(PANEL_ID_PRITD_SHARP== panel_id){
		wvga_lcdc_device.dev.platform_data = &sharpwvga_lcdc_platform_data;
		primotd_set_brightness = sharp_set_brightness;
		printk(KERN_INFO "[DISP] SHARP platform data loaded\n");
		}
}

int __init primotd_init_panel(void)
{

	int rc;

	LCMDBG(KERN_INFO "[DISP]%s: enter.\n", __func__);

	/* lcd panel power */
	V_LCMIO_1V8 = vreg_get(NULL, "wlan2");

	if (IS_ERR(V_LCMIO_1V8)) {
		pr_err("%s: LCMIO_1V8 get failed (%ld)\n",
		       __func__, PTR_ERR(V_LCMIO_1V8));
		return -1;
	}

	V_LCMIO_3V = vreg_get(NULL, "gp13");

	if (IS_ERR(V_LCMIO_3V)) {
		pr_err("%s: LCMIO_3V get failed (%ld)\n",
		       __func__, PTR_ERR(V_LCMIO_3V));
		return -1;
	}

	msm_device_mdp.dev.platform_data = &mdp_pdata;
	rc = platform_device_register(&msm_device_mdp);  //register mdp driver
	if (rc)
		return rc;

	panel_gpio_switch(1);

	lcdc_platform_data_load();

	rc = platform_device_register(&wvga_lcdc_device); //regsiter lcdc driver
	if (rc)
		return rc;
	wake_lock_init(&panel_idle_lock, WAKE_LOCK_SUSPEND, "backlight_present");

	rc = platform_device_register(&panel_backlight);
	if (rc)
		return rc;

	display_sysfs_init();

	return 0;
}

static int __init backlight_prio_td_init(void)
{
	return platform_driver_register(&wvga_backlight_driver);
}

module_init(backlight_prio_td_init);

