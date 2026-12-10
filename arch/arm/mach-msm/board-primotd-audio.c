/* linux/arch/arm/mach-msm/board-primotd-audio.c
 *
 * Copyright (C) 2010-2011 HTC Corporation.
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

#include <linux/android_pmem.h>
#include <linux/mfd/pmic8058.h>
#include <linux/mfd/marimba.h>
#include <linux/delay.h>
#include <mach/tpa2051d3.h>
#include <mach/gpio.h>
#include <mach/pmic.h>
#include <mach/dal.h>
#include "board-primotd.h"
#include <mach/qdsp5v2_2x/snddev_icodec.h>
#include <mach/qdsp5v2_2x/snddev_ecodec.h>
#include <mach/qdsp5v2_2x/audio_def.h>
#include <mach/qdsp5v2_2x/voice.h>
#include <mach/htc_acoustic_7x30.h>
#include <mach/htc_acdb_7x30.h>
#include <linux/spi/spi_aic3254.h>
#include "htc_audio_power.h"

static struct mutex bt_sco_lock;

extern void aic3008_exmic_bias_enable(int en);


#define BIT_SPEAKER	(1 << 0)
#define BIT_HEADSET	(1 << 1)
#define BIT_RECEIVER	(1 << 2)
#define BIT_FM_SPK	(1 << 3)
#define BIT_FM_HS	(1 << 4)
#define PMGPIO(x) (x-1)
#define PRIMOTD_ACDB_SMEM_SIZE        (0xE000)
#define PRIMOTD_ACDB_RADIO_BUFFER_SIZE (1024 * 3072)

struct aic3008_power aic3008_power;

static void aic3008_powerinit(void)
{
	return;
}

static void aic3008_resume(void)
{
	return;
}

static void aic3008_suspend(void)
{
	return;
}

static void aic3008_mic_powerup(void)
{
	/* No Need to Mic PowerUp */
	return;
}

static void aic3008_mic_powerdown(void)
{
	/* No Need to Mic PowerDown */
	return;
}

static void aic3008_amp_powerup(int type)
{
	pr_aud_info("%s type: %d\n", __func__, type);
	switch (type) {
	case HEADSET_AMP:
		break;
	case SPEAKER_AMP:
		gpio_set_value(PM8058_GPIO_PM_TO_SYS(PRIMOTD_AUD_SPK_SD), 1);
		break;
	case DOCK_AMP:
		break;
	}
	return;
}

static void aic3008_amp_powerdown(int type)
{
	pr_aud_info("%s type: %d\n", __func__, type);
	switch (type) {
	case HEADSET_AMP:
		break;
	case SPEAKER_AMP:
		gpio_set_value(PM8058_GPIO_PM_TO_SYS(PRIMOTD_AUD_SPK_SD), 0);
		break;
	case DOCK_AMP:
		break;
	}
	return;
}


void primotd_snddev_poweramp_on(int en)
{
	pr_aud_info("%s %d\n", __func__, en);
}

void primotd_snddev_hsed_pamp_on(int en)
{
	pr_aud_info("%s %d\n", __func__, en);
}

void primotd_snddev_hs_spk_pamp_on(int en)
{
}

void primotd_snddev_bt_sco_pamp_on(int en)
{
}

void primotd_snddev_receiver_pamp_on(int en)
{
	pr_aud_info("%s %d\n", __func__, en);

}

void primotd_snddev_usb_headset_on(int en)
{
}

void primotd_snddev_imic_pamp_on(int en)
{
	pr_aud_info("%s: %d\n", __func__, en);

}

void primotd_snddev_emic_pamp_on(int en)
{
	pr_aud_info("%s %d\n", __func__, en);
}

int primotd_get_rx_vol(uint8_t hw, int network, int level)
{
	return 0;
}

void primotd_mic_bias_enable(int en, int shift)
{
	pr_aud_info("%s: %d\n", __func__, en);
	aic3008_exmic_bias_enable(en);
}

uint32_t primotd_get_smem_size(void)
{
	return PRIMOTD_ACDB_SMEM_SIZE;
}

uint32_t primotd_get_acdb_radio_buffer_size(void)
{
	return PRIMOTD_ACDB_RADIO_BUFFER_SIZE;
}

int primotd_support_aic3254(void)
{
	return 0;
}

int primotd_support_adie(void)
{
	return 1;
}

int primotd_support_back_mic(void)
{
	return 0;
}

int primotd_support_aic3008(void)
{
	return 1;
}

static struct q5v2audio_icodec_ops iops = {
	.support_aic3254 = primotd_support_aic3254,
	.support_adie = primotd_support_adie,
};

static struct acdb_ops acdb = {
	.get_acdb_radio_buffer_size = primotd_get_acdb_radio_buffer_size,
};

static struct q5v2audio_analog_ops ops = {
	.speaker_enable	= primotd_snddev_poweramp_on,
	.headset_enable	= primotd_snddev_hsed_pamp_on,
	.handset_enable	= primotd_snddev_receiver_pamp_on,
	.bt_sco_enable = primotd_snddev_bt_sco_pamp_on,
	.headset_speaker_enable = primotd_snddev_hs_spk_pamp_on,
	.usb_headset_enable = primotd_snddev_usb_headset_on,
	.int_mic_enable = primotd_snddev_imic_pamp_on,
	.ext_mic_enable = primotd_snddev_emic_pamp_on,
	.fm_headset_enable = primotd_snddev_hsed_pamp_on,
	.fm_speaker_enable = primotd_snddev_poweramp_on,
};

static struct q5v2audio_ecodec_ops eops = {
	.bt_sco_enable  = primotd_snddev_bt_sco_pamp_on,
};

static struct q5v2voice_ops vops = {
	.get_rx_vol = primotd_get_rx_vol,
};

static struct acoustic_ops acoustic = {
	.enable_mic_bias = primotd_mic_bias_enable,
	.support_aic3254 = primotd_support_aic3254,
	.support_back_mic = primotd_support_back_mic,
	.support_aic3008 = primotd_support_aic3008
};

struct aic3008_power aic3008_power = {
	.mic_switch = false,
	.amp_switch = true,
	.powerinit = aic3008_powerinit,
	.resume = aic3008_resume,
	.suspend = aic3008_suspend,
	.mic_powerup = aic3008_mic_powerup,
	.mic_powerdown = aic3008_mic_powerdown,
	.amp_powerup = aic3008_amp_powerup,
	.amp_powerdown = aic3008_amp_powerdown,
};
struct aic3008_power *aic3008_power_ctl = &aic3008_power;
EXPORT_SYMBOL_GPL(aic3008_power_ctl);


void __init primotd_audio_init(void)
{

	mutex_init(&bt_sco_lock);

#ifdef CONFIG_MSM7KV2_AUDIO
	htc_7x30_register_analog_ops(&ops);
	htc_7x30_register_icodec_ops(&iops);
	htc_7x30_register_ecodec_ops(&eops);
	htc_7x30_register_voice_ops(&vops);
	acoustic_register_ops(&acoustic);
	acdb_register_ops(&acdb);
#endif

}
