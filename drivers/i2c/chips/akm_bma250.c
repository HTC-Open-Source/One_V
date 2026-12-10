/* drivers/i2c/chips/bma250.c - bma250 G-sensor driver
 *
 * Copyright (C) 2008-2009 HTC Corporation.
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
 * Author: Jacky_Lin (jacky_lin@htc.com) 	Date: 2011/11/08
 * Modify: Azhe_liu (azhe_liu@htc.com)	Date: 2012/01/04
 */

#define pr_fmt(fmt)     "[GSNR][BMA250] " fmt

#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/miscdevice.h>
#include <asm/uaccess.h>
#include <linux/input.h>
#include <linux/bma250.h>
#include <asm/gpio.h>
#include <linux/delay.h>
#include <linux/earlysuspend.h>
#include <linux/workqueue.h>
#include <linux/akm8975.h>

//#define EARLY_SUSPEND_BMA 1
#define DIF(x...) if (debug_flag) printk(KERN_DEBUG "[GSNR][BMA250 DEBUG] " x)

#define BMA250_I2C_NAME 	"bma250"
#define DEFAULT_DELAY		(200)
#define DEFAULT_RANGE		BMA_RANGE_2G
#define DEFAULT_BW		BMA_BW_31_25HZ
#define ASENSE_TARGET		0x02D0
//#define TIMES_LOG		1
#define PHONE_ON_OFF
#define CONVERT_X		(-1)
#define CONVERT_Y		(1)
#define CONVERT_Z		(-1)
#define RETRY_NUM		(5)
struct bma250_data {
	struct 	input_dev *input_dev;
	struct 	delayed_work input_work;
	struct 	early_suspend early_suspend;
	struct  mutex lock;
//	bool 	suspend_flag;
//	int 	interval;
};

static atomic_t PhoneOn_flag = ATOMIC_INIT(0);
static char update_user_calibrate_data;
static struct i2c_client *this_client;
static DEFINE_MUTEX(gsensor_data);
static struct bma250_platform_data *pdata;
static struct bma250_data *p_bma_data;
static struct workqueue_struct *gsensor_poll;

// AKM control interface defined in libsensors
static atomic_t a_flag;
static atomic_t m_delay;

// Reserved following flags to compatible with AKM interface.
static atomic_t m_flag;
static atomic_t t_flag;
static atomic_t mv_flag;

// static bool suspend_flag = false;
static int debug_flag = 0;
static int16_t user_offset[3];
static int ignore_first_event;

static int bma_i2c_rxData(char* rxData, int length)
{
	int retry;
	struct i2c_msg msgs[] = {
		{
		 .addr = this_client->addr,
		 .flags = 0,
		 .len = 1,
		 .buf = rxData,
		},
		{
		 .addr = this_client->addr,
		 .flags = I2C_M_RD,
		 .len = length,
		 .buf = rxData,
		 },
	};

	for (retry = 0; retry <= RETRY_NUM; retry++) {
		if (i2c_transfer(this_client->adapter, msgs, 2) > 0)
			break;
		else
			mdelay(10);
	}

	if (retry > RETRY_NUM) {
		pr_err("%s: retry over %d\n", __func__, RETRY_NUM);
		return -EIO;
	} else
		return 0;
}

static int bma_i2c_txData(char* txData, int length)
{
	int retry;
	struct i2c_msg msg[] = {
		{
		 .addr = this_client->addr,
		 .flags = 0,
		 .len = length,
		 .buf = txData,
		 },
	};

	for (retry = 0; retry <= RETRY_NUM; retry++) {
		if (i2c_transfer(this_client->adapter, msg, 1) > 0)
			break;
		else
			mdelay(10);
	}

	if (retry > RETRY_NUM) {
		pr_err("%s: retry over %d\n", __func__, RETRY_NUM);
		return -EIO;
	} else {
		udelay(450);
		return 0;
	}
}

static int bma_trans_rBuff(short *rbuf)
{
	char buffer[6];
	int ret;

	memset(buffer, 0, 6);

	buffer[0] = bma250_X_AXIS_LSB_REG;
	ret = bma_i2c_rxData(buffer, 6);
        if (ret < 0)
                return ret;

        /*D("%s: buffer(0, 1, 2, 3, 4, 5) = (0x%02x, 0x%02x, "
                "0x%02x, 0x%02x, 0x%02x, 0x%02x)\n",
                __func__, buffer[0], buffer[1], buffer[2],
                buffer[3], buffer[4], buffer[5]);*/

        rbuf[0] = (short)(buffer[1] << 8 | buffer[0]);
        rbuf[0] >>= 6;
        rbuf[1] = (short)(buffer[3] << 8 | buffer[2]);
        rbuf[1] >>= 6;
        rbuf[2] = (short)(buffer[5] << 8 | buffer[4]);
        rbuf[2] >>= 6;

        DIF("%s: (x, y, z) = (%d, %d, %d)\n",
                __func__, rbuf[0], rbuf[1], rbuf[2]);

        return 1;
}

/*
  *  Report data from bma250 chip and report through input system
  */
static void read_data_work_func(struct work_struct *work)
{
	int ret, i;
	int16_t gval[3];
	int8_t offset_buf[3];
	int16_t result[3] = {0};
	int delay;

	if (atomic_read(&a_flag)){
		// Read data from bma250 chip
		ret = bma_trans_rBuff(gval);
		if(ret < 0){
			pr_err("%s, Read bma250 data failed!\n", __func__);
			goto err_read_data;
		}

		mutex_lock(&gsensor_data);


		if ((pdata->gs_kvalue & (0xff << 24)) != (0x67 << 24)) {
			offset_buf[0] = 0;
			offset_buf[1] = 0;
			offset_buf[2] = 0;
		} else {
			offset_buf[0] = (pdata->gs_kvalue >> 16) & 0xff;
			offset_buf[1] = (pdata->gs_kvalue >> 8) & 0xff;
			offset_buf[2] = pdata->gs_kvalue & 0xff;
		}

		for(i = 0; i < 3; i++) {
			DIF("%s: i=%d, raw = %d, offset mfg = %d, offset user = %d\n",
				__func__, i, gval[i], offset_buf[i], user_offset[i]);
			gval[i] = (gval[i] + offset_buf[i] - user_offset[i]) *
				ASENSE_TARGET/256;
		}

		// transform the data according to the chip layout
		result[0] = 	gval[0]*pdata->layouts[3][0][0] +
				gval[1]*pdata->layouts[3][0][1] +
				gval[2]*pdata->layouts[3][0][2];
		result[1] = 	gval[0]*pdata->layouts[3][1][0] +
				gval[1]*pdata->layouts[3][1][1] +
				gval[2]*pdata->layouts[3][1][2];
		result[2] = 	gval[0]*pdata->layouts[3][2][0] +
				gval[1]*pdata->layouts[3][2][1] +
				gval[2]*pdata->layouts[3][2][2];
		mutex_unlock(&gsensor_data);
	}


	// Report data through input system

	if (ignore_first_event >= 3) {
		input_report_abs(p_bma_data->input_dev, ABS_X, (CONVERT_X * result[0]));
		input_report_abs(p_bma_data->input_dev, ABS_Y, (CONVERT_Z * result[2]));
		input_report_abs(p_bma_data->input_dev, ABS_Z, (CONVERT_Y * result[1]));
		input_sync(p_bma_data->input_dev);
	} else {
		ignore_first_event++;
	}
	DIF("%s: x = %d, y = %d, z = %d\n", __func__, result[0], result[1], result[2]);

err_read_data:
	delay = atomic_read(&m_delay);
	queue_delayed_work(gsensor_poll, &p_bma_data->input_work, msecs_to_jiffies(delay));
}

// Initialize the bma250 chip
static int bma_init(void)
{
	/*TODO: 1. set mode, range...*/
	char buffer[2] = "";
	int ret;
	unsigned char range = 0, bw = 0;

	memset(buffer, 0, 4);

	buffer[0] = bma250_RANGE_SEL_REG;
	ret = bma_i2c_rxData(buffer, 2);
	if (ret < 0)
		return -1;
	pr_info("%s: bma250_RANGE_SEL_REG++: range = 0x%02x, bw = 0x%02x\n",
		__func__, buffer[0], buffer[1]);
	range = (buffer[0] & 0xF0) | DEFAULT_RANGE;
	bw = (buffer[1] & 0xE0) | DEFAULT_BW;
	// 20120218 Jacky: Multiwrite to BMA250E chip may fail, so devide to single write.
	buffer[1] = bw;
	buffer[0] = bma250_BW_SEL_REG;
	ret = bma_i2c_txData(buffer, 2);
	if (ret < 0) {
		pr_err("%s: bma250 bandwidth set error!\n", __func__);
		return -1;
	}

	buffer[1] = range;
	buffer[0] = bma250_RANGE_SEL_REG;
	ret = bma_i2c_txData(buffer, 2);
	if (ret < 0) {
		pr_err("%s: bma250 range set error!\n", __func__);
		return -1;
	}

	/* Debug use */
	buffer[0] = bma250_RANGE_SEL_REG;
	ret = bma_i2c_rxData(buffer, 2);
	if (ret < 0)
		return -1;
	pr_info("%s: bma250_RANGE_SEL_REG--: range = 0x%02x, bw = 0x%02x\n",
		__func__, buffer[0], buffer[1]);

	return 0;
}

static int bma_set_mode(unsigned char mode) {
	char buffer[2] = "";
	int ret = 0;
	unsigned char data1 = 0;

	memset(buffer, 0, 2);
	pr_info("%s: mode = 0x%02x\n", __func__, mode);

	if (mode < 3) {
		buffer[0] = bma250_MODE_CTRL_REG;
		ret = bma_i2c_rxData(buffer, 1);
		if (ret < 0)
			return -1;

		switch (mode) {
		case bma250_MODE_NORMAL:
			ignore_first_event = 1;
			data1 = buffer[0] & 0x7F;
			break;
		case bma250_MODE_SUSPEND:
			data1 = buffer[0] | 0x80;
			break;
		default:
			break;
		}

		/*D("%s: data1 = 0x%02x\n", __func__, data1);*/
		buffer[0] = bma250_MODE_CTRL_REG;
		buffer[1] = data1;
		ret = bma_i2c_txData(buffer, 2);
	} else
		ret = E_OUT_OF_RANGE;

	/* Debug use */
	/*buffer[0] = bma250_MODE_CTRL_REG;
	ret = BMA_I2C_RxData(buffer, 1);
	if (ret < 0)
		return -1;
	pr_debug("%s: MODE_CTRL_REG-- = 0x%02x\n", __func__, buffer[0]);*/

	return ret;
}

static int bma_get_int(void)
{
	int ret = 0;
	ret = gpio_get_value(pdata->intr);
	return ret;
}

#if 0
static int bma_get_int(int int_num) {
	int ret = 0;
	/*TODO: return the interrupt status*/
	return ret;
}
#endif

int sensor_open(void)
{
	int ret = -1;
	int i = 0;
	int mode = 0;
	char buffer = 0;

	if(atomic_read(&a_flag)) {
		// 20120218 Jacky: Add this retry for BMA250E, sometimes bandwidth and
		// range maybe reset after resume, set mode may fail and also cause
		// bandwidth and range register modified.
		for (i = 0; i < RETRY_NUM; i++) {
			ret = bma_init();
			if (ret) {
				pr_err("BMA_Init error!\n");
				return ret;
			}
			bma_set_mode(bma250_MODE_NORMAL);
			usleep(2000);
			buffer = bma250_MODE_CTRL_REG;
			ret = bma_i2c_rxData(&buffer, 1);
			if (ret < 0) {
				pr_err("%s: read bma250 ctrl reg fail!\n", __func__);
				return -1;
			}
			mode = ((buffer & 0x80) >> 7);
			if (mode == 1) {
				pr_info("%s: Set mode retry = %d\n", __func__, i);
				if (i >= (RETRY_NUM - 1)) {
					pr_err("%s, Set mode Fail!!\n", __func__);
					return -1;
				}
			} else
				break;
			}
		queue_work(gsensor_poll, &p_bma_data->input_work.work);
	}
	return 0;
}

int sensor_close(void)
{
	if (!atomic_read(&a_flag)) {
		bma_set_mode(bma250_MODE_SUSPEND);
		cancel_delayed_work(&p_bma_data->input_work);
		//20120220 Jacky: Add flush_workqueue to prevent cancel_delayed_work fails
		flush_workqueue(gsensor_poll);
		DIF("cancel data polling!\n");
	}
	return 0;
}

int akm_aot_open(struct inode *inode, struct file *file)
{
	pr_info("%s: open akm8975_aot \n", __func__);
	atomic_set(&a_flag, 1);
	sensor_open();
	return 0;
}

int akm_aot_release(struct inode *inode, struct file *file)
{
	pr_info("%s: close akm8975_aot \n",__func__);
	atomic_set(&a_flag, 0);
	sensor_close();
	return 0;
}
static int bma_open(struct inode* inode, struct file *file)
{
	return nonseekable_open(inode, file);
}

static int bma_release(struct inode* inode, struct file *file)
{
	return 0;
}
static long akm_aot_ioctl(struct file *file, unsigned int cmd,
		unsigned long arg)
{
	void __user *argp = (void __user *)arg;
	short flag=0;

//        pr_info("%s: cmd = 0x%x\n", __func__, cmd);

	/*ECS_XXX commands for libsensor*/
	switch (cmd) {
	case ECS_IOCTL_APP_SET_MFLAG:
	case ECS_IOCTL_APP_SET_AFLAG:
	case ECS_IOCTL_APP_SET_TFLAG:
	case ECS_IOCTL_APP_SET_MVFLAG:
		if (copy_from_user(&flag, argp, sizeof(flag)))
			return -EFAULT;
		if (flag < 0 || flag > 1)
			return -EINVAL;
		break;
	case ECS_IOCTL_APP_SET_DELAY:
		if (copy_from_user(&flag, argp, sizeof(flag)))
			return -EFAULT;
		break;
	case ECS_IOCTL_SET_YPR:
		if (copy_from_user(&user_offset, argp, sizeof(user_offset)))
			return -EFAULT;
		pr_info("akm ECS_IOCTL_SET_YPR: %d, %d, %d\n", user_offset[0],
				user_offset[1], user_offset[2]);
		break;
	default:
		break;
	}

	switch (cmd) {
	case ECS_IOCTL_APP_SET_MFLAG:
		atomic_set(&m_flag, flag);
		break;
	case ECS_IOCTL_APP_GET_MFLAG:
		flag = atomic_read(&m_flag);
		break;
	case ECS_IOCTL_APP_SET_AFLAG:
		atomic_set(&a_flag, flag);
		pr_info("ESC_IOCTL_APP_SET_AFLAG:%d\n", atomic_read(&a_flag));
/*		if( flag ) {
			sensor_open();
		} else {
			sensor_close();
		}
		*/
		if( 0 == flag) {
			sensor_close();
		}
		break;
	case ECS_IOCTL_APP_GET_AFLAG:
		flag = atomic_read(&a_flag);
		pr_info("ESC_IOCTL_APP_GET_AFLAG:%d\n", atomic_read(&a_flag));
		break;
	case ECS_IOCTL_APP_SET_TFLAG:
		atomic_set(&t_flag, flag);
		pr_info("ESC_IOCTL_APP_SET_TFLAG:%d\n", atomic_read(&t_flag));
		break;
	case ECS_IOCTL_APP_GET_TFLAG:
		flag = atomic_read(&t_flag);
		pr_info("ESC_IOCTL_APP_GET_TFLAG:%d\n", atomic_read(&t_flag));
		break;
	case ECS_IOCTL_APP_SET_MVFLAG:
		atomic_set(&mv_flag, flag);
		break;
	case ECS_IOCTL_APP_GET_MVFLAG:
		flag = atomic_read(&mv_flag);
		break;
	case ECS_IOCTL_APP_SET_DELAY:
		pr_info("ESC_IOCTL_APP_SET_DELAY:%d", flag);
		if(flag <= 0) {
			pr_err(" delay should not be negative value(%d)! Reset as %d ms.\n",flag, DEFAULT_DELAY);
			flag = DEFAULT_DELAY;
		}
		atomic_set(&m_delay, flag);
		break;
	case ECS_IOCTL_APP_GET_DELAY:
		flag = atomic_read(&m_delay);
		break;
	case ECS_IOCTL_SET_YPR:
		break;
	default:
		return -ENOTTY;
	}

	switch (cmd) {
	case ECS_IOCTL_APP_GET_MFLAG:
	case ECS_IOCTL_APP_GET_AFLAG:
	case ECS_IOCTL_APP_GET_TFLAG:
	case ECS_IOCTL_APP_GET_MVFLAG:
	case ECS_IOCTL_APP_GET_DELAY:
		if (copy_to_user(argp, &flag, sizeof(flag)))
			return -EFAULT;
		break;
	default:
		break;
	}

	return 0;
}

static long bma_ioctl(struct file *file, unsigned int cmd,
	unsigned long arg)
{
	void __user *argp = (void __user *)arg;
        int ret = -1;
	char rwbuf[8] = "";
        short buf[8], temp;
        int kbuf = 0;

        pr_info("%s: cmd = 0x%x\n", __func__, cmd);
	/*BMA_XXX commands for calibration tool e.g.*/
	switch (cmd) {
	case BMA_IOCTL_READ:
	case BMA_IOCTL_WRITE:
	case BMA_IOCTL_SET_MODE:
	case BMA_IOCTL_SET_CALI_MODE:
	case BMA_IOCTL_SET_UPDATE_USER_CALI_DATA:
		if (copy_from_user(&rwbuf, argp, sizeof(rwbuf)))
			return -EFAULT;
		break;
	case BMA_IOCTL_READ_ACCELERATION:
		if (copy_from_user(&buf, argp, sizeof(buf)))
			return -EFAULT;
		break;
	case BMA_IOCTL_WRITE_CALI_VALUE:
		if (copy_from_user(&kbuf, argp, sizeof(kbuf)))
			return -EFAULT;
		break;
	default:
		break;
	}

	switch (cmd) {
	case BMA_IOCTL_INIT:
		ret = bma_init();
		if (ret < 0)
			return ret;
		break;
	case BMA_IOCTL_READ:
		pr_info("%s() BMA_IOCTL_READ rwbuf = (%d, reg 0x%x)\n",__func__,rwbuf[0], rwbuf[1]);
		if (rwbuf[0] < 1)
			return -EINVAL;
		/* 20120406 Jacky Lin: Only these registers could be read by user :0xF, 0x10, 0x32*/
		if ((bma250_RANGE_SEL_REG != rwbuf[1])&&(bma250_BW_SEL_REG != rwbuf[1])
			&&(bma250_SELF_TEST_REG != rwbuf[1]))
			return 0;
		ret = bma_i2c_rxData(&rwbuf[1], rwbuf[0]);
		if (ret < 0)
		{
			pr_err("%s() BMA_IOCTL_READ ret = %d\n",__func__,ret);
			return ret;
		}
		break;
	case BMA_IOCTL_WRITE:
		pr_info("%s() BMA_IOCTL_WRITE rwbuf = (%d, reg 0x%x, value 0x%x)\n",__func__,rwbuf[0], rwbuf[1], rwbuf[2]);
		if (rwbuf[0] < 2)
			return -EINVAL;
		/* 20120406 Jacky Lin: Only these registers could be write by user :0xF, 0x10, 0x32*/
		if ((bma250_RANGE_SEL_REG != rwbuf[1])&&(bma250_BW_SEL_REG != rwbuf[1])
			&&(bma250_SELF_TEST_REG != rwbuf[1]))
			return 0;
		ret = bma_i2c_txData(&rwbuf[1], rwbuf[0]);
		if (ret < 0)
		{
			pr_err("%s() BMA_IOCTL_WRITE ret = %d\n",__func__,ret);
			return ret;
		}
		break;
	case BMA_IOCTL_WRITE_CALI_VALUE:
		pdata->gs_kvalue = kbuf;
		printk(KERN_INFO "%s: Write calibration value: 0x%X\n",
			__func__, pdata->gs_kvalue);
		break;
	case BMA_IOCTL_READ_ACCELERATION:
		ret = bma_trans_rBuff(&buf[0]);
		if (ret < 0)
			return ret;
		break;
	case BMA_IOCTL_READ_CALI_VALUE:
		if ((pdata->gs_kvalue & (0x67 << 24)) != (0x67 << 24)) {
			rwbuf[0] = 0;
			rwbuf[1] = 0;
			rwbuf[2] = 0;
		} else {
			rwbuf[0] = (pdata->gs_kvalue >> 16) & 0xFF;
			rwbuf[1] = (pdata->gs_kvalue >>  8) & 0xFF;
			rwbuf[2] =  pdata->gs_kvalue        & 0xFF;
		}
		DIF("%s: CALI(x, y, z) = (%d, %d, %d)\n",
			__func__, rwbuf[0], rwbuf[1], rwbuf[2]);
		break;
	case BMA_IOCTL_SET_MODE:
		bma_set_mode(rwbuf[0]);
		break;
	case BMA_IOCTL_GET_INT:
		temp = bma_get_int();
		break;
	case BMA_IOCTL_GET_CHIP_LAYOUT:
		if (pdata)
			temp = pdata->chip_layout;
		break;
	case BMA_IOCTL_GET_CALI_MODE:
		if (pdata)
			temp = pdata->calibration_mode;
		break;
	case BMA_IOCTL_SET_CALI_MODE:
		if (pdata)
			pdata->calibration_mode = rwbuf[0];
		break;
	case BMA_IOCTL_GET_UPDATE_USER_CALI_DATA:
		temp = update_user_calibrate_data;
		break;
	case BMA_IOCTL_SET_UPDATE_USER_CALI_DATA:
		update_user_calibrate_data = rwbuf[0];
		break;

	default:
		return -ENOTTY;
	}

	switch (cmd) {
	case BMA_IOCTL_READ:
		if (copy_to_user(argp, &rwbuf, sizeof(rwbuf)))
			return -EFAULT;
		break;
	case BMA_IOCTL_READ_ACCELERATION:
		if (copy_to_user(argp, &buf, sizeof(buf)))
			return -EFAULT;
		break;
	case BMA_IOCTL_READ_CALI_VALUE:
		if (copy_to_user(argp, &rwbuf, sizeof(rwbuf)))
			return -EFAULT;
		break;
	case BMA_IOCTL_GET_INT:
		if (copy_to_user(argp, &temp, sizeof(temp)))
			return -EFAULT;
		break;
	case BMA_IOCTL_GET_CHIP_LAYOUT:
		if (copy_to_user(argp, &temp, sizeof(temp)))
			return -EFAULT;
		break;
	case BMA_IOCTL_GET_CALI_MODE:
		if (copy_to_user(argp, &temp, sizeof(temp)))
			return -EFAULT;
		break;
	case BMA_IOCTL_GET_UPDATE_USER_CALI_DATA:
		if (copy_to_user(argp, &temp, sizeof(temp)))
			return -EFAULT;
		break;
	default:
		break;
	}

	return 0;
}
#ifdef EARLY_SUSPEND_BMA
static void bma250_early_suspend(struct early_suspend *handler)
{
        if (!atomic_read(&PhoneOn_flag))
                bma_set_mode(bma250_MODE_SUSPEND);
        else
                D("bma250_early_suspend: PhoneOn_flag is set\n");
}

static void bma250_late_resume(struct early_suspend *handler)
{
        bma_set_mode(bma250_MODE_NORMAL);
}

#else /* EARLY_SUSPEND_BMA */

static int bma250_suspend(struct i2c_client *client, pm_message_t mesg)
{
        bma_set_mode(bma250_MODE_SUSPEND);

        return 0;
}

static int bma250_resume(struct i2c_client *client)
{
        bma_set_mode(bma250_MODE_NORMAL);
        return 0;
}
#endif /* EARLY_SUSPEND_BMA */

static ssize_t bma250_open_show(struct device *dev,
				struct device_attribute *attr, char *buf) {
	char *s = buf;
	s += sprintf(s, "enable = %d\n", atomic_read(&a_flag));
	return s - buf;
}
static ssize_t bma250_open_store(struct device *dev,
				struct device_attribute *attr,
				const char* buf, size_t count) {

	int enable = 0;
	sscanf(buf, "%d", &enable);

	if (enable) {
		atomic_set(&a_flag, 1);
		sensor_open();
	} else {
		atomic_set(&a_flag, 0);
		sensor_close();
	}
	return count;
}
DEVICE_ATTR(enable, 0664, bma250_open_show, bma250_open_store);

static ssize_t bma250_PhoneOn_show(struct device *dev,
				struct device_attribute *attr, char *buf) {
	char *s = buf;
	s += sprintf(s, "%d\n", atomic_read(&PhoneOn_flag));
	return s - buf;
}

static ssize_t bma250_PhoneOn_store(struct device *dev,
				struct device_attribute *attr,
				const char* buf, size_t count) {

	if (count == (strlen("enable") + 1) &&
           strncmp(buf, "enable", strlen("enable")) == 0) {
                atomic_set(&PhoneOn_flag, 1);
                DIF("bma250_store: PhoneOn_flag=%d\n",
                        atomic_read(&PhoneOn_flag));
                return count;
        }
        if (count == (strlen("disable") + 1) &&
           strncmp(buf, "disable", strlen("disable")) == 0) {
                atomic_set(&PhoneOn_flag, 0);
                DIF("bma250_store: PhoneOn_flag=%d\n",
                        atomic_read(&PhoneOn_flag));
                return count;
        }
        pr_err("bma250_store: invalid argument\n");
        return -EINVAL;
}
static DEVICE_ATTR(PhoneOnOffFlag, 0664, bma250_PhoneOn_show, bma250_PhoneOn_store);


static ssize_t debug_flag_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	char *s = buf;
	char buffer, range = -1, bandwidth = -1, mode = -1;
	int ret;

	buffer = bma250_BW_SEL_REG;
	ret = bma_i2c_rxData(&buffer,1);
	if (ret < 0)
		return -1;
	bandwidth = (buffer & 0x1F);

	buffer = bma250_RANGE_SEL_REG;
	ret = bma_i2c_rxData(&buffer, 1);
	if (ret < 0)
		return -1;
	range = (buffer & 0xF);

	buffer = bma250_MODE_CTRL_REG;
	ret = bma_i2c_rxData(&buffer, 1);
	if(ret < 0)
		return -1;
	mode = ((buffer & 0x80) >> 7);

	s += sprintf(s, "debug_flag = %d, range = 0x%x, bandwidth = 0x%x,"
		"mode = 0x%x, delay = %d\n", debug_flag, range, bandwidth, mode,
		atomic_read(&m_delay));

	return s - buf;
}

static ssize_t debug_flag_store(struct device *dev,
				struct device_attribute *attr,
				const char* buf, size_t count)
{
	debug_flag = -1;
	sscanf(buf, "%d", &debug_flag);
	return count;
}
static DEVICE_ATTR(debug_en, 0664, debug_flag_show, debug_flag_store);

int bma250_registerAttr(void)
{
	/*TODO: 1. Create class;
		2. Create device;
		3. Register attributes;*/
	int ret;
	struct class *htc_acc_class;
	struct device *acc_dev;

	htc_acc_class = class_create(THIS_MODULE,"htc_accelerometer");
	if (IS_ERR(htc_acc_class)) {
		ret = PTR_ERR(htc_acc_class);
		htc_acc_class = NULL;
		goto err_create_class;
	}

	acc_dev = device_create(htc_acc_class,NULL,0,
			"%s","accelerometer");
	if (unlikely(IS_ERR(acc_dev))) {
		ret = PTR_ERR(acc_dev);
		acc_dev = NULL;
		goto err_create_accelerometer_device;
	}
#ifdef PHONE_ON_OFF
	/* register the PhoneOnOff attributes */
	ret = device_create_file(acc_dev, &dev_attr_PhoneOnOffFlag);
	if (ret)
		goto err_create_accelerometer_device_file;
#endif /*PHONE_ON_OFF*/
	/* register the debug attributes */
	ret = device_create_file(acc_dev, &dev_attr_debug_en);
	if (ret)
		goto err_create_accelerometer_debug_en_device_file;

	ret = device_create_file(acc_dev, &dev_attr_enable);
	if (ret)
		goto err_create_accelerometer_enable_device_file;

	return 0;

err_create_accelerometer_enable_device_file:
	device_remove_file(acc_dev, &dev_attr_debug_en);
err_create_accelerometer_debug_en_device_file:
#ifdef PHONE_ON_OFF
	device_remove_file(acc_dev, &dev_attr_PhoneOnOffFlag);
err_create_accelerometer_device_file:
#endif /*PHONE_ON_OFF*/
	device_unregister(acc_dev);
err_create_accelerometer_device:
	class_destroy(htc_acc_class);
err_create_class:
	return ret;
}

static struct file_operations bma_fops = {
	.owner 		= THIS_MODULE,
	.open		= bma_open,
	.release	= bma_release,
	.unlocked_ioctl		= bma_ioctl,
};

static struct miscdevice bma_device = {
	.minor 	= MISC_DYNAMIC_MINOR,
	.name 	= "bma150",
	.fops	= &bma_fops,
};

static struct file_operations akm_aot_fops = {
	.owner		= THIS_MODULE,
	.open		= akm_aot_open,
	.release	= akm_aot_release,
	.unlocked_ioctl	= akm_aot_ioctl,
};
static struct miscdevice akm_aot_device = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "akm8975_aot",
	.fops	= &akm_aot_fops,
};

static int bma250_probe(struct i2c_client *client, const struct i2c_device_id *id)
	{
	/*    1. Check id;
	 *	2. Init bma250_data;
	 *	3. Init chip;
	 *	4. Misc register and suspend/resume;
	 * 	5. Register attribute;*/
	struct bma250_data *bma = NULL;
	char buffer[2] 		= {0};
	int err 		= 0;
	ignore_first_event = 0;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		err = -ENODEV;
		pr_err("%s, I2C function error!\n", __func__);
		goto exit_check_functionality_failed;;
	}

	bma = kzalloc(sizeof(struct bma250_data), GFP_KERNEL);
	if (!bma) {
		err = -ENOMEM;
		pr_err("%s, malloc bma250 data error!\n",__func__);
		goto exit_alloc_data_failed;
	}

	i2c_set_clientdata(client, bma);

	pdata = client->dev.platform_data;
	if (pdata == NULL) {
		pr_err("%s, platform data is NULL!\n",__func__);
		goto exit_platform_data_null;
	}

	pdata->gs_kvalue = gs_kvalue;

	this_client = client;

	buffer[0] = bma250_CHIP_ID_REG;
	err = bma_i2c_rxData(buffer, 1);
	if (err < 0) {
		pr_err("Read chip ID error!\n");
		goto exit_wrong_ID;
	}
	if ((buffer[0] != 0x3) && (buffer[0] != 0xF9)) {
		pr_err("%s: REG[0] = %d, Wrong chip ID of BMA250!\n",
				__func__, buffer[0]);
		goto exit_wrong_ID;
	}
	err = bma_init();
	if (err < 0) {
		pr_err("%s: bma250_init failed!\n",__func__);
		goto exit_init_failed;
	}

	err = misc_register(&akm_aot_device);
	if (err){
		pr_err("%s: akm8975_aot register failed!\n",__func__);
		goto exit_misc_akm8975_register_failed;
	}

	err = misc_register(&bma_device);
	if (err) {
		pr_err("%s: bma150 register failed!\n",__func__);
		goto exit_misc_bma150_register_failed;
	}
	bma->input_dev = input_allocate_device();
	if (!bma->input_dev) {
		err = -ENOMEM;
		pr_err("%s: Allocate input device failed!",__func__);
		goto exit_input_allocate_device_failed;
	}

	set_bit(EV_ABS, bma->input_dev->evbit);

	// x-axis acceleration
	input_set_abs_params(bma->input_dev, ABS_X, -1872, 1872, 0, 0);
	// y-axis acceleration
	input_set_abs_params(bma->input_dev, ABS_Y, -1872, 1872, 0, 0);
	// z-axis acceleration
	input_set_abs_params(bma->input_dev, ABS_Z, -1872, 1872, 0, 0);
	// status of acceleration sensor
	input_set_abs_params(bma->input_dev, ABS_WHEEL, -32768, 3, 0, 0);

	// this name is used for data_fd in libsensors
	bma->input_dev->name = "compass";
//	bma->input_dev->name = "gsensor";
	err = input_register_device(bma->input_dev);
	if (err) {
		pr_err("%s: Unable to register input device: %s\n", __func__, bma->input_dev->name);
		goto exit_register_input_device_failed;
	}

	INIT_DELAYED_WORK(&bma->input_work, read_data_work_func);

	mutex_init(&bma->lock);

//	bma->suspend_flag = false;

#ifdef EARLY_SUSPEND_BMA
	bma->early_suspend.suspend = bma250_early_suspend;
	bma->early_suspend.resume = bma250_late_resume;
	register_early_suspend(&bma->early_suspend);
#endif

	p_bma_data = bma;

	err = bma250_registerAttr();
	if(err) {
		pr_err("%s: set bma150_registerAttr failed!\n",__func__);
		goto err_registerAttr;
	}
	pr_info("%s() success!\n",__func__);
/*	if (pdata->pin_config) {
		bma->pin_config = pdata->pin_config;
	}*/

	// init the flags and delay value
	atomic_set(&a_flag, 0);
	atomic_set(&m_flag, 0);
	atomic_set(&mv_flag, 0);
	atomic_set(&t_flag, 0);
	atomic_set(&m_delay, DEFAULT_DELAY);

	gsensor_poll = create_singlethread_workqueue("G-sensor_data");
	return 0;

err_registerAttr:
	input_unregister_device(bma->input_dev);
exit_register_input_device_failed:
	input_free_device(bma->input_dev);
exit_input_allocate_device_failed:
	misc_deregister(&bma_device);
exit_misc_bma150_register_failed:
	misc_deregister(&akm_aot_device);
exit_misc_akm8975_register_failed:
exit_init_failed:
exit_wrong_ID:
exit_platform_data_null:
	kfree(bma);
exit_alloc_data_failed:
exit_check_functionality_failed:
	pr_info("%s, G-sensor probe failed!\n", __func__);
	return err;
}

static int bma250_remove(struct i2c_client* client)
{
	struct bma250_data *bma = i2c_get_clientdata(client);
	kfree(bma);
	return 0;
}

static const struct i2c_device_id bma250_id[] =
{
	{ BMA250_I2C_NAME, 0 },
	{}
};

static struct i2c_driver bma250_driver =
{
	.probe 		= bma250_probe,
	.remove 	= bma250_remove,
	.id_table	= bma250_id,

#ifndef EARLY_SUSPEND_BMA
	.suspend	= bma250_suspend,
	.resume		= bma250_resume,
#endif
	.driver		= {
		.name = BMA250_I2C_NAME,
	},
};

static int __init bma250_init(void)
{
	pr_info("BMA250 G-sensor driver: init\n");
	return i2c_add_driver(&bma250_driver);
}

static void __exit bma250_exit(void)
{
	i2c_del_driver(&bma250_driver);
}

module_init(bma250_init);
module_exit(bma250_exit);

MODULE_DESCRIPTION("BMA250 G-sensor driver");
MODULE_LICENSE("GPL");
