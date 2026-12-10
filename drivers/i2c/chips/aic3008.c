/*
 * TLV320AIC3008 codec driver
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
 * This program is modified according to sound/soc/codecs/tlv320aic3008.c in endeavor_u project
 * Some labels are change:
 * 	tlv320aic3008.c				this_program
 *
 *	CODEC_SPI_CMD		-->		aic3008_cmd
 *	CODEC_SPI_CMD_PARAM	-->		aic3008_cmd_param
 *	AIC3008_PARAM		-->		aic3008_param
 *	CODEC_CFG		-->		aic3008_cfg
 *	codec_clk->idlelock	-->		aic3008_idlelock
 *	codec_clk->wakelock	-->		aic3008_wakelock
 *	
 * basic function change:
 *	aic3008.c				this_program
 *
 *	codec_spi_read		-->		aic3008_i2c_read_byte
 *	codec_spi_write		-->		aic3008_i2c_write_byte
 *	spi_write_list		-->		aic3008_write_table
 *	spi_read_list		-->		aic3008_read_table
 *
 * Owner: Octagram Sun (octagram_sun@htc.com) HTCC_SSD3 Audio_Team
 * Version: alpha 1
 */

#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/miscdevice.h>
#include <asm/uaccess.h>
#include <linux/input.h>
#include <asm/mach-types.h>
#include <linux/i2c/aic3008.h>
#include <linux/i2c/aic3008_reg.h>
#include <asm/gpio.h>
#include <linux/wakelock.h>
#include <linux/delay.h>
#include <linux/proc_fs.h>
#include <mach/vreg.h>
#include <linux/string.h>
#include <linux/ctype.h>

#include <../../../arch/arm/mach-msm/htc_audio_power.h>

extern struct aic3008_power *aic3008_power_ctl;

/* temp workaround to power consumption */
#include <linux/clk.h>
static struct clk *rx_mclk;
static struct clk *rx_sclk;
static struct clk *tx_mclk;
static struct clk *tx_sclk;

/* for quattro --- */
int64_t pwr_up_time;
int64_t drv_up_time;

/* max numb of i2c_msg required is for read =2 */
static struct i2c_msg aic3008_i2c_msg[2];
/* To lock access to msg because debug interface */
static struct mutex aic3008_i2c_mutex;

static struct i2c_client *aic3008_i2c_client = NULL;
static struct mutex aic3008_mutex;
static struct wake_lock aic3008_idlelock;
static struct wake_lock aic3008_wakelock;

static int clkcount = 0;
static int isClkEnable = 0;
static int aic3008_opened;
static struct aic3008_cmd **aic3008_uplink;
static struct aic3008_cmd **aic3008_downlink;
static struct aic3008_cmd **aic3008_minidsp;
static int aic3008_rx_mode;
static int aic3008_tx_mode;
static int aic3008_dsp_mode;
static bool first_boot_path = false;

static int aic3008_set_config(int config_tbl, int idx, int en);
static void aic3008_powerdown(void);
static void aic3008_clk_disable(void);
static void aic3008_clk_enable(void);
static void aic3008_prevent_sleep(void);
static void aic3008_allow_sleep(void);

static int aic3008_i2c_write(uint8_t *buf, uint8_t num)
{
	int ret;

	mutex_lock(&aic3008_i2c_mutex);

	aic3008_i2c_msg[0].len = num;
	aic3008_i2c_msg[0].flags = 0;
	aic3008_i2c_msg[0].buf = buf;
	ret = i2c_transfer(aic3008_i2c_client->adapter, aic3008_i2c_msg, 1);
	mutex_unlock(&aic3008_i2c_mutex);

	if (ret >= 0)
		return 0;
	else {
		pr_aud_err("%s: failed, ret %d\n", __func__, ret);
		return -EIO;
	}
}

static inline int aic3008_i2c_write_byte(uint8_t reg, uint8_t data)
{
	uint8_t buf[2];
	buf[0] = reg;
	buf[1] = data;

	return aic3008_i2c_write(buf, 2);
}

static int aic3008_i2c_read(uint8_t reg, uint8_t *buf, uint8_t num)
{
	int ret;
	uint8_t index;

	mutex_lock(&(aic3008_i2c_mutex));
	index = reg;
	aic3008_i2c_msg[0].len = 1;
	aic3008_i2c_msg[0].flags = 0;
	aic3008_i2c_msg[0].buf = &index;
	aic3008_i2c_msg[1].flags = I2C_M_RD;
	aic3008_i2c_msg[1].len = num;
	aic3008_i2c_msg[1].buf = buf;
	ret = i2c_transfer(aic3008_i2c_client->adapter, aic3008_i2c_msg, 2);
	mutex_unlock(&(aic3008_i2c_mutex));

	if (ret >= 0)
		return 0;
	else {
		pr_aud_err("%s: failed, ret %d\n", __func__, ret);
		return -EIO;
	}
}

static inline int aic3008_i2c_read_byte(uint8_t reg, uint8_t *buf)
{
	return aic3008_i2c_read(reg, buf, 1);
}

static int32_t aic3008_write_table(struct aic3008_cmd *cmds, int num)
{
	int i;
	uint8_t *tx;
	int ret = 0, idx = 0;
	uint8_t prev_index = 0x00;

	pr_aud_info("%s, num %d\n", __func__, num);

	tx = kcalloc(num << 1, sizeof(uint8_t), GFP_KERNEL);

	if (!tx) {
		pr_aud_err("%s: Error allocating memory\n", __func__);
		return -1;
	}

	for (i = 0; i < num ; i++) {
		if (idx == 0) {
			tx[idx] = cmds[i].reg;
			tx[++idx] = cmds[i].data;
			prev_index = cmds[i].reg;
		} else {
			if (cmds[i].reg - prev_index == 1) {
				tx[++idx] = cmds[i].data;
				prev_index = cmds[i].reg;
			} else {
				ret = aic3008_i2c_write(tx, idx + 1);
				idx = 0;
				tx[idx] = cmds[i].reg;
				tx[++idx] = cmds[i].data;
				prev_index = cmds[i].reg;
			}
		}
	}
	if (idx > 0)
		ret = aic3008_i2c_write(tx, idx + 1);

	kfree(tx);
	return ret;
}

static int32_t aic3008_read_table(struct aic3008_cmd *cmds, int num)
{
	int i;
	int rc;
	unsigned char page = 0;
	unsigned char result;

	for (i = 0; i < num; i++) {
		udelay(20);
		/* if writing page, then don't read its value */
		if(i == 2)
		{
			pr_aud_info("Skip software reset cmd when dump i2c! %02X\n",
				cmds[i].reg);
			continue;
		}
		if (cmds[i].reg == 0) {
			rc = aic3008_i2c_write_byte(cmds[i].reg, cmds[i].data);
			if (rc < 0)
				return rc;
			pr_aud_info("====== write page %02X ======", cmds[i].data);
			page = cmds[i].data;
		} else if (cmds[i].reg == 127 && page == 0) {
			rc = aic3008_i2c_write_byte(cmds[i].reg, cmds[i].data);
			if (rc < 0)
				return rc;
			pr_aud_info("====== write book %02X ======", cmds[i].data);
		} else {
			rc = aic3008_i2c_read_byte(cmds[i].reg, &result);
			if (rc < 0)
				return rc;
			pr_aud_info("read: reg: 0x%02X , data: 0x%02X\n",
				cmds[i].reg, result);
		}
	}
	return 0;
}

void aic3008_amp_enable(int idx, int on)
{
	/* speaker amplifier */
	if (idx == CALL_DOWNLINK_IMIC_SPEAKER ||
	    idx == CALL_DOWNLINK_IMIC_SPEAKER_DUALMIC ||
	    idx == PLAYBACK_SPEAKER ||
	    idx == RING_HEADPHONE_SPEAKER ||
	    idx == PLAYBACK_SPEAKER_ALT ||
	    idx == FM_OUT_SPEAKER ||
	    idx == PLAYBACK_SPEAKER_BEATS ||
	    idx == VOIP_DOWNLINK_IMIC_SPEAKER ||
	    idx == CALL_DOWNLINK_IMIC_SPEAKER_DUALMIC_WB ||
	    idx == MFG_PLAYBACK_L_SPEAKER ||
	    idx == MFG_PLAYBACK_R_SPEAKER ||
	    idx == PLAYBACK_SPEAKER_FULLDELPX) {
		if (on) {
			mdelay(50);
			aic3008_power_ctl->amp_powerup(SPEAKER_AMP);
			pr_aud_info("%s: idx %d, on %d\n", __func__, idx, on);
		} else {
			aic3008_power_ctl->amp_powerdown(SPEAKER_AMP);
			pr_aud_info("%s: idx %d, on %d\n", __func__, idx, on);
		}
	}
}

/* Access function pointed by ctl_ops to call control operations */
static int aic3008_config(struct aic3008_cmd *cmds, int size)
{
	int i, retry, ret;
	unsigned char data;

	if (!aic3008_i2c_client) {
		pr_aud_err("%s: no i2c device\n", __func__);
		return -EFAULT;
	}

	if (cmds == NULL) {
		pr_aud_err("%s: invalid i2c parameters\n", __func__);
		return -EINVAL;
	}

	pr_aud_info("%s: size = %d\n", __func__, size);
	/* large dsp image use bulk mode to transfer */
	/* avoid to bulk transfer on spi use ext_gpio_cs project */
	if (size < 1024) {
		for (i = 0; i < size; i++) {
			switch (cmds[i].act) {
			case 'w':
				aic3008_i2c_write_byte(cmds[i].reg, cmds[i].data);
				break;
			case 'r':
				for (retry = AIC3008_MAX_RETRY; retry > 0; retry--) {
					ret = aic3008_i2c_read_byte(cmds[i].reg, &data);
					if (ret < 0)
						pr_aud_err("%s: read fail %d, retry\n",
							__func__, ret);
					else if (data == cmds[i].data)
						break;
						hr_msleep(1);
				}
				if (retry <= 0)
					pr_aud_info("3008 power down procedure"
						" ,flag 0x%02X=0x%02X(0x%02X)\n",
						cmds[i].reg,
						ret, cmds[i].data);
				break;
			case 'd':
				hr_msleep(cmds[i].data);
				break;
			default:
				break;
			}
		}
	} else {
		/* use bulk to transfer large data */
		aic3008_write_table(cmds, size);
	}
	return 0;
}

static void aic3008_tx_config(int mode)
{
	/* mode = 0 for initialisation */

	/* use default setting when tx table doesn't be updated*/
	if (aic3008_uplink == NULL) {
		/* TODO: check why not config here? */
		pr_aud_err("%s: config tx mode ignored\n", __func__);
		return;
	}

	/* if not uplink off or power off */
	if (mode != UPLINK_PATH_OFF && mode != POWER_OFF) {
		/* uplink_Wakeup */
		aic3008_config(&aic3008_uplink[UPLINK_WAKEUP][1],
				aic3008_uplink[UPLINK_WAKEUP][0].data - 1);
	}
	/* route tx device */
	aic3008_config(&aic3008_uplink[mode][1],
			aic3008_uplink[mode][0].data - 1);
}

static void aic3008_rx_config(int mode)
{
	/* use default setting when rx table doesn't be updated*/
	if (aic3008_downlink == NULL) {
		/* TODO: check why not config here? */
		pr_aud_err("%s: config rx mode ignored\n", __func__);
		return;
	}

	if (mode != DOWNLINK_PATH_OFF) {
		/* Downlink Wakeup */
		pr_aud_info("downlink wakeup len(%d)\n",
			(aic3008_downlink[DOWNLINK_WAKEUP][0].data-1));
		aic3008_config(&aic3008_downlink[DOWNLINK_WAKEUP][1],
				aic3008_downlink[DOWNLINK_WAKEUP][0].data - 1);
	}
	/* route rx device */
	aic3008_config(&aic3008_downlink[mode][1],
			aic3008_downlink[mode][0].data - 1);
}
static void aic3008_clk_disable(void)
{
	clkcount--;
	if (clkcount == 0 && isClkEnable) {
		clk_disable(rx_mclk);
		clk_disable(rx_sclk);
		clk_disable(tx_mclk);
		clk_disable(tx_sclk);
		isClkEnable = 0;
	}
	pr_aud_info("%s: enable count %d\n", __func__, clkcount);
}
EXPORT_SYMBOL_GPL(aic3008_clk_disable);
static void aic3008_clk_enable(void)
{
	clkcount++;
	if (!isClkEnable) {
		clk_enable(rx_mclk);
		clk_enable(rx_sclk);
		clk_enable(tx_mclk);
		clk_enable(tx_sclk);
		isClkEnable = 1;
	}
	pr_aud_info("%s: enable count %d\n", __func__, clkcount);
}
EXPORT_SYMBOL_GPL(aic3008_clk_enable);

static void aic3008_powerdown(void)
{
	int64_t t1, t2;
	t1 = ktime_to_ms(ktime_get());

	/* TODO: why not check current rx/tx mode */
	aic3008_prevent_sleep();
	if (aic3008_uplink != NULL) {
		pr_aud_info("power off AIC3008 len(%d)++\n",
			(aic3008_uplink[POWER_OFF][0].data-1));
		aic3008_config(&aic3008_uplink[POWER_OFF][1],
				aic3008_uplink[POWER_OFF][0].data - 1);
	} else {
		pr_aud_info("power off AIC3008 len(%d)++\n",
			(ARRAY_SIZE(CODEC_POWER_OFF)));
		aic3008_config(CODEC_POWER_OFF, ARRAY_SIZE(CODEC_POWER_OFF));
	}

	aic3008_allow_sleep();

	t2 = ktime_to_ms(ktime_get()) - t1;
	pr_aud_info("power off AIC3008 %lldms --\n", t2);
	return;
}

static void aic3008_set_loopback(int mode)
{
}

void aic3008_exmic_bias_enable(int en)
{
	uint8_t disable_ext_mic_bias[5][2] = {
		{0x00,0x00},
		{0x7f,0x00},
		{0x00,0x01},
		{0x32,0x00},
		{0x33,0x32}
	};
	uint8_t enable_ext_mic_bias[5][2] = {
		{0x00,0x00},
		{0x7f,0x00},
		{0x00,0x01},
		{0x32,0x02},
		{0x33,0x32}
	};
	uint8_t i = 0;
	if (en) {
		if(0 == clkcount) {
			aic3008_clk_enable();
			for (i = 0; i < 5; i++)
				aic3008_i2c_write_byte(
					enable_ext_mic_bias[i][0],
					enable_ext_mic_bias[i][1]);
			aic3008_clk_disable();
		} else {
			for (i = 0; i < 5; i++)
				aic3008_i2c_write_byte(
					enable_ext_mic_bias[i][0],
					enable_ext_mic_bias[i][1]);
		}
	} else {
		if(0 == clkcount) {
			aic3008_clk_enable();
			for (i = 0; i < 5; i++)
				aic3008_i2c_write_byte(
					disable_ext_mic_bias[i][0],
					disable_ext_mic_bias[i][1]);
			aic3008_clk_disable();
		} else {
			for (i = 0; i < 5; i++)
				aic3008_i2c_write_byte(
					disable_ext_mic_bias[i][0],
					disable_ext_mic_bias[i][1]);
		}
	}
}

EXPORT_SYMBOL(aic3008_exmic_bias_enable);

static int aic3008_set_config(int config_tbl, int idx, int en)
{
	int rc = 0, len = 0;
	int64_t t1, t2;

	mutex_lock(&aic3008_mutex);
	aic3008_prevent_sleep();

	switch (config_tbl) {
	case AIC3008_CONFIG_TX:
		/* TX */
		if(0 == clkcount) {
			pr_aud_err("%s: should not enter here\n", __func__);
			break;
		}

		if (en) {
			aic3008_tx_config(idx);
			aic3008_tx_mode = idx;
		} else {
			aic3008_tx_config(UPLINK_PATH_OFF);
			aic3008_tx_mode = UPLINK_PATH_OFF;
		}
		pr_aud_info("%s: set tx mode to %d\n",
				__func__, aic3008_tx_mode);

		/* TODO: check why need this */
		if ((aic3008_tx_mode == UPLINK_PATH_OFF) &&
		    (aic3008_rx_mode == DOWNLINK_PATH_OFF)) {
			pr_aud_info("%s: power down aic3008\n", __func__);
			aic3008_powerdown();
			aic3008_clk_disable();
		}
		break;

	case AIC3008_CONFIG_RX:
		/* RX */
		pr_aud_info("%s: enable rx\n", __func__);
		aic3008_amp_enable(aic3008_rx_mode, 0); /* TODO: check */
		if(!first_boot_path && idx == 10) {
			pr_aud_info("%s: first RX config, set to downlink off\n",
				__func__);
			idx = DOWNLINK_PATH_OFF;
			aic3008_rx_mode = DOWNLINK_PATH_OFF;
			first_boot_path = true;
		}
		if (en) {
			aic3008_rx_config(idx);
			aic3008_rx_mode = idx;
			aic3008_amp_enable(idx, 1);
		} else {
			aic3008_rx_config(DOWNLINK_PATH_OFF);
			aic3008_rx_mode = DOWNLINK_PATH_OFF;
		}
		pr_aud_info("%s: set rx mode to %d\n",
				__func__, aic3008_rx_mode);

		/* TODO: check why need this */
		if ((aic3008_tx_mode == UPLINK_PATH_OFF) &&
		    (aic3008_rx_mode == DOWNLINK_PATH_OFF)) {
			pr_aud_info("%s: power down aic3008\n", __func__);
			aic3008_powerdown();
			aic3008_clk_disable();
		}
		break;
	case AIC3008_CONFIG_MEDIA:
		pr_aud_info("%s: AIC3008_CONFIG_MEDIA, idx %d\n", __func__, idx);

		if (idx == 20 || idx == 50) {
			if(0 == clkcount)
				aic3008_clk_enable();
			break;
		}
		if (0 == clkcount) {
			pr_aud_err("%s: should not enter here, re-enable clk\n", __func__);
			aic3008_clk_enable();
		}


		if (aic3008_minidsp == NULL) {
			rc = -EFAULT;
			break;
		}
		/* we use this value to dump dsp. */
		aic3008_dsp_mode = idx;

		len = (aic3008_minidsp[idx][0].reg << 8)
			| aic3008_minidsp[idx][0].data;

		pr_aud_info("%s: configure miniDSP index(%d) len = %d ++\n",
			__func__, idx, len);
		pr_aud_info("%s: rx mode %d, tx mode %d\n",
			__func__, aic3008_rx_mode, aic3008_tx_mode);

		t1 = ktime_to_ms(ktime_get());

		/* step 1: path off first */
		if (aic3008_rx_mode != DOWNLINK_PATH_OFF)
			aic3008_rx_config(DOWNLINK_PATH_OFF);

		/* step 2: config DSP */
		aic3008_config(&aic3008_minidsp[idx][1], len - 1);

		/* TODO: check why don't need path restore? */
		t2 = ktime_to_ms(ktime_get()) - t1;

		pr_aud_info("%s: configure miniDSP index(%d) time: %lldms --\n",
			__func__, idx, (t2));
		break;
	}

	aic3008_allow_sleep();
	mutex_unlock(&aic3008_mutex);
	return rc;
}

static int aic3008_open(struct inode *inode, struct file *pfile)
{
	int ret = 0;

	mutex_lock(&aic3008_mutex);
	if (aic3008_opened) {
		pr_aud_err("%s: busy\n", __func__);
		ret = -EBUSY;
	} else
		aic3008_opened = 1;
	mutex_unlock(&aic3008_mutex);

	return ret;
}
static int aic3008_release(struct inode *inode, struct file *pfile)
{
	mutex_lock(&aic3008_mutex);
	aic3008_opened = 0;
	mutex_unlock(&aic3008_mutex);

	return 0;
}

static long aic3008_ioctl(struct file *file, unsigned int cmd,
		unsigned long argc)
{
	struct aic3008_param para;
	void *table;
	int ret = 0, i = 0, mem_size, volume = 0, len = 0;
	struct aic3008_cmd reg[4];
	unsigned char data;
	int table_num;

	if(0 == clkcount)
		aic3008_clk_enable();

	if (aic3008_uplink == NULL ||
	    aic3008_downlink == NULL ||
	    aic3008_minidsp == NULL) {
		pr_aud_err("%s: cmd 0x%x, invalid pointers\n", __func__, cmd);
		return -EFAULT;
	}

	switch (cmd) {
	case AIC3008_WRITE_ARRAY:
		if (*((char *)argc) == 'A') {
			table_num = (int) simple_strtoul(((char *)argc)+1, NULL, 10);
			pr_aud_info("write uplink[%d]\n", table_num);
			aic3008_config(&aic3008_uplink[table_num][1],
					aic3008_uplink[table_num][0].data - 1);
		} else if (*((char *)argc) == 'B') {			
			table_num = (int) simple_strtoul(((char *)argc)+1, NULL, 10);
			pr_aud_info("write downlink[%d]\n", table_num);
			aic3008_config(&aic3008_downlink[table_num][1],
					aic3008_downlink[table_num][0].data - 1);
		} else {
			pr_aud_err("bad table num : %s", (char *)argc);
			return -EFAULT;
		}
		break;

	/* first IO command from HAL */
	case AIC3008_SET_TX_PARAM:
	/* second IO command from HAL */
	case AIC3008_SET_RX_PARAM:
		if (copy_from_user(&para, (void *) argc, sizeof(para))) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}

		pr_aud_info("%s: parameters(%d, %d, %p)\n", __func__,
			para.row_num, para.col_num, para.cmd_data);

		if (cmd == AIC3008_SET_TX_PARAM)
			table = aic3008_uplink[0];
		else
			table = aic3008_downlink[0];

		/* confirm indicated size doesn't exceed the allocated one */
		if (para.row_num > IO_CTL_ROW_MAX
				|| para.col_num != IO_CTL_COL_MAX) {
			pr_aud_err("%s: data size mismatch with allocated"
					" memory (%d,%d)\n", __func__,
				IO_CTL_ROW_MAX, IO_CTL_COL_MAX);
			return -EFAULT;
		}

		mem_size = para.row_num * para.col_num * sizeof(struct aic3008_cmd);
		if (copy_from_user(table, para.cmd_data, mem_size)) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}

		pr_aud_info("%s: update table(%d,%d) successfully\n",
				__func__, para.row_num, para.col_num);
		break;

	/* third io command from HAL */
	case AIC3008_SET_DSP_PARAM:
		if (copy_from_user(&para, (void *) argc, sizeof(para))) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}

		pr_aud_info("%s: parameters(%d, %d, %p)\n", __func__,
				para.row_num, para.col_num, para.cmd_data);

		table = aic3008_minidsp[0];

		/* confirm indicated size doesn't exceed the allocated one */
		if (para.row_num > MINIDSP_ROW_MAX
				|| para.col_num != MINIDSP_COL_MAX) {
			pr_aud_err("%s: data size mismatch with allocated"
					" memory (%d,%d)\n", __func__,
					MINIDSP_ROW_MAX, MINIDSP_COL_MAX);
			return -EFAULT;
		}

		mem_size = para.row_num * para.col_num * sizeof(struct aic3008_cmd);
		if (copy_from_user(table, para.cmd_data, mem_size)) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}

		pr_aud_info("%s: update table(%d,%d) successfully\n",
				__func__, para.row_num, para.col_num);
		break;

	/* these IO commands are called to set path */
	case AIC3008_CONFIG_MEDIA:
	case AIC3008_CONFIG_TX:
	case AIC3008_CONFIG_RX:
		if (copy_from_user(&i, (void *) argc, sizeof(int))) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}
		ret = aic3008_set_config(cmd, i, 1);
		if (ret < 0)
			pr_aud_err("%s: configure(%d) error %d\n",
				__func__, i, ret);
		break;

	case AIC3008_CONFIG_VOLUME_L:
		if (copy_from_user(&volume, (void *) argc, sizeof(int))) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}

		if (volume < -127 || volume > 48) {
			pr_aud_err("%s: volume out of range\n", __func__);
			return -EFAULT;
		}

		pr_aud_info("%s: AIC3008 config left volume %d\n",
				__func__, volume);

		CODEC_SET_VOLUME_L[1].data = volume;

		aic3008_config(CODEC_SET_VOLUME_L, ARRAY_SIZE(CODEC_SET_VOLUME_L));
		break;

	case AIC3008_CONFIG_VOLUME_R:
		if (copy_from_user(&volume, (void *) argc, sizeof(int))) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}

		if (volume < -127 || volume > 48) {
			pr_aud_err("%s: volume out of range\n", __func__);
			return -EFAULT;
		}

		pr_aud_info("%s: AIC3008 config right volume %d\n",
				__func__, volume);

		CODEC_SET_VOLUME_R[1].data = volume;

		aic3008_config(CODEC_SET_VOLUME_R, ARRAY_SIZE(CODEC_SET_VOLUME_R));
		break;

	/* dump specific audio codec page */
	case AIC3008_DUMP_PAGES:
		if (copy_from_user(&i, (void *) argc, sizeof(int))) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}
		if (i > AIC3008_MAX_PAGES) {
			pr_aud_err("%s: invalid page number %d\n", __func__, i);
			return -EINVAL;
		}

		pr_aud_info("========== %s: dump page %d ==========\n",
				__func__, i);
		/* indicated page number of AIC3008 */
		aic3008_i2c_write_byte(0x00, i);
		for (i = 0; i < AIC3008_MAX_REGS; i++) {
			ret = aic3008_i2c_read_byte(i, &data);
			if (ret < 0)
				pr_aud_err("read fail on register 0x%X\n", i);
			else
				pr_aud_info("(0x%02X, 0x%02X)\n", i, data);
		}
		pr_aud_info("=============================================\n");
		break;
	case AIC3008_DUMP_DSP:
		pr_aud_info("========== %s: dump dsp %d ==========\n",
				__func__, aic3008_dsp_mode);

		/* indicated dsp number of AIC3008 */
		len = (aic3008_minidsp[aic3008_dsp_mode][0].reg << 8) |
		       aic3008_minidsp[aic3008_dsp_mode][0].data;
		pr_aud_info("len = %d", len);
		aic3008_read_table(&aic3008_minidsp[aic3008_dsp_mode][1], len);
		pr_aud_info("=============================================\n");
		break;

	/* write specific audio codec register */
	case AIC3008_WRITE_REG:
		if (copy_from_user(&reg, (void *) argc,
					sizeof(struct aic3008_cmd) * 4)) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}
		pr_aud_info("%s: command list (%c,%02X,%02X) (%c,%02X,%02X) "
				"(%c,%02X,%02X) (%c,%02X,%02X)\n", __func__,
				reg[0].act, reg[0].reg,reg[0].data,
				reg[1].act, reg[1].reg, reg[1].data,
				reg[2].act, reg[2].reg, reg[2].data,
				reg[3].act, reg[3].reg, reg[3].data);
		aic3008_config(reg, 4);
		break;

	/* read specific audio codec register */
	case AIC3008_READ_REG:
		if (copy_from_user(&reg, (void *) argc, sizeof(struct aic3008_cmd) * 4)) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}
		for (i = 0; i < 4; i++) {
			if (reg[i].act == 'r' || reg[i].act == 'R')
				aic3008_i2c_read_byte(reg[i].reg, &reg[i].data);
			else if (reg[i].act == 'w' || reg[i].act == 'W')
				aic3008_i2c_write_byte(reg[i].reg, reg[i].data);
			else
				return -EINVAL;
		}
		if (copy_to_user((void *) argc, &reg, sizeof(struct aic3008_cmd) * 2)) {
			pr_aud_err("%s: failed on copy_to_user\n", __func__);
			return -EFAULT;
		}
		break;
	case AIC3008_POWERDOWN:
		mutex_lock(&aic3008_mutex);
		aic3008_powerdown();
		aic3008_clk_disable(); /* TODO: check! */
		mutex_unlock(&aic3008_mutex);
		break;
	case AIC3008_LOOPBACK:
		if (copy_from_user(&i, (void *) argc, sizeof(int))) {
			pr_aud_err("%s: failed on copy_from_user\n", __func__);
			return -EFAULT;
		}
		pr_aud_info("%s: index %d for LOOPBACK\n", __func__, i);
		aic3008_set_loopback(i);
		break;
	default:
		pr_aud_err("%s: invalid command %d\n", __func__, _IOC_NR(cmd));
		ret = -EINVAL;
	}
	return ret;
}

static const struct file_operations aic3008_fops = {
	.owner = THIS_MODULE,
	.open = aic3008_open,
	.release = aic3008_release,
	.unlocked_ioctl = aic3008_ioctl,
};

static struct miscdevice aic3008_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "codec_aic3008",
	.fops = &aic3008_fops,
};

static struct aic3008_cmd **init_2d_array(int row_sz, int col_sz)
{
	struct aic3008_cmd *table = NULL;
	struct aic3008_cmd **table_ptr = NULL;
	int i = 0;

	table_ptr = kzalloc(row_sz * sizeof(struct aic3008_cmd *), GFP_KERNEL);
	table = kzalloc(row_sz * col_sz * sizeof(struct aic3008_cmd), GFP_KERNEL);
	if (table_ptr == NULL || table == NULL) {
		pr_aud_err("%s: out of memory\n", __func__);
		kfree(table);
		kfree(table_ptr);
	} else
		for (i = 0; i < row_sz; i++)
			table_ptr[i] = (struct aic3008_cmd *) table + i * col_sz;

	return table_ptr;
}

static int aic3008_i2c_probe(struct i2c_client *client, const struct i2c_device_id *id)
{
	pr_aud_info("%s\n", __func__);

	aic3008_i2c_client = client;
	aic3008_i2c_msg[0].addr = aic3008_i2c_msg[1].addr = aic3008_i2c_client->addr;

	aic3008_tx_mode = UPLINK_PATH_OFF;
	aic3008_rx_mode = DOWNLINK_PATH_OFF;

	aic3008_uplink = init_2d_array(IO_CTL_ROW_MAX, IO_CTL_COL_MAX);
	aic3008_downlink = init_2d_array(IO_CTL_ROW_MAX, IO_CTL_COL_MAX);
	aic3008_minidsp = init_2d_array(MINIDSP_ROW_MAX, MINIDSP_COL_MAX);

	return 0;
}

static int aic3008_i2c_remove(struct i2c_client *client)
{
	pr_aud_info("%s\n", __func__);
	
	if (aic3008_uplink != NULL) {
		kfree(*aic3008_uplink);
		kfree(aic3008_uplink);
		aic3008_uplink = NULL;
	}
	if (aic3008_downlink != NULL) {
		kfree(*aic3008_downlink);
		kfree(aic3008_downlink);
		aic3008_downlink = NULL;
	}
	if (aic3008_minidsp != NULL) {
		kfree(*aic3008_minidsp);
		kfree(aic3008_minidsp);
		aic3008_minidsp = NULL;
	}

	return 0;
}


static void aic3008_prevent_sleep(void)
{
	wake_lock(&aic3008_idlelock);
	wake_lock(&aic3008_wakelock);
}

static void aic3008_allow_sleep(void)
{
	wake_unlock(&aic3008_wakelock);
	wake_unlock(&aic3008_idlelock);
}

static const struct i2c_device_id aic3008_id[] = {
	{ AIC3008_I2C_NAME, 0 },
	{ }
};

static struct i2c_driver aic3008_i2c_driver = {
	.driver = {
		.name = AIC3008_I2C_NAME,
		.owner = THIS_MODULE, /* TODO: check!*/
	},
	.probe = aic3008_i2c_probe,
  	.remove = aic3008_i2c_remove,
 	.id_table = aic3008_id,
};

static int __init aic3008_init(void)
{
	int ret = 0;
	pr_aud_info("%s\n", __func__);

	/* Get driver startup time */
	drv_up_time = ktime_to_ms(ktime_get());
	
	mutex_init(&aic3008_mutex);
	mutex_init(&(aic3008_i2c_mutex));

	ret = i2c_add_driver(&aic3008_i2c_driver);
	if (ret < 0) {
		pr_aud_err("%s:failed to add i2c driver(%d)\n", __func__, ret);
		return ret;
	}
	ret = misc_register(&aic3008_misc);
	if (ret < 0) {
		pr_aud_err("%s:failed to register misc device\n", __func__);
		i2c_del_driver(&aic3008_i2c_driver);
		return ret;
	}

	rx_mclk = clk_get(NULL, "mi2s_codec_rx_m_clk");
	rx_sclk = clk_get(NULL, "mi2s_codec_rx_s_clk");
	tx_mclk = clk_get(NULL, "mi2s_codec_tx_m_clk");
	tx_sclk = clk_get(NULL, "mi2s_codec_tx_s_clk");
	if (IS_ERR(rx_mclk) || IS_ERR(rx_sclk) ||
	    IS_ERR(tx_mclk) || IS_ERR(tx_sclk)) {
		pr_aud_err("%s: failed to get clk\n", __func__);
		misc_deregister(&aic3008_misc);
		i2c_del_driver(&aic3008_i2c_driver);
		return -ENODEV;
	}

	wake_lock_init(&aic3008_idlelock, WAKE_LOCK_IDLE,
			"aic3008_lock");
	wake_lock_init(&aic3008_wakelock, WAKE_LOCK_SUSPEND,
			"aic3008_suspend_lock");

	return 0;
}
module_init(aic3008_init);

static void __exit aic3008_exit(void)
{
	i2c_del_driver(&aic3008_i2c_driver);
	misc_deregister(&aic3008_misc);

	wake_lock_destroy(&aic3008_wakelock);
	wake_lock_destroy(&aic3008_idlelock);
}

module_exit(aic3008_exit);

MODULE_DESCRIPTION("TLV320AIC3008 codec driver");
MODULE_AUTHOR("Octagran Sun.");
MODULE_LICENSE("GPLv2");
