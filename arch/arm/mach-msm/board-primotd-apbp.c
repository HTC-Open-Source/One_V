#include <linux/resource.h>
#include <linux/platform_device.h>
#include <linux/miscdevice.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/err.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/usb.h>
#include <linux/wakelock.h>
#include <asm/mach-types.h>
#include <asm/mach/arch.h>
#include <mach/gpio.h>
#include <linux/mfd/pmic8058.h>
#include <linux/mfd/pm8xxx/gpio.h>
#include "devices.h"
#include "board-primotd.h"
#include <mach/board_htc.h>

#define AP_BP_IRQ_TYPE	(IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING)

#define AP_BP_STATUS_IDLE 		0x00
#define AP_BP_STATUS_POWER_SET	0x01

#define AP_BP_MODEM_POWER_OFF_TIME_OUT 6000
#define AP_BP_MODEM_POWER_ON_TIME_OUT 10000

#define AP_BP_MODEM_POWER_OFF     0
#define AP_BP_MODEM_POWER_ON      1
#define AP_BP_MODEM_POWER_OFF_ONGOING     2
#define AP_BP_MODEM_POWER_ON_ONGOING      3

static unsigned int modem_power_on_filter = 0;
static int set_modem_power(int value);

static struct ap_bp_notify_info {
	struct kobject *ap_bp_notify_kobj;
	unsigned int modem_alive_irq;
	unsigned int modem_to_ap_irq;
	unsigned char cpoff;
	unsigned int power_status;
	unsigned int  state;
	wait_queue_head_t wait_power_off_wq;
	wait_queue_head_t wait_power_on_wq;
	struct workqueue_struct *ap_bp_notify_wq;
} ap_bp_notify_info;

struct pm_gpio modem_alive_gpio = {
	.direction= PM_GPIO_DIR_IN,
	.output_buffer= PM_GPIO_OUT_BUF_CMOS,
	.output_value= 0,
	.pull= PM_GPIO_PULL_DN,
	.vin_sel= PM8058_GPIO_VIN_L5,
	.out_strength= PM_GPIO_STRENGTH_NO,
	.function= PM_GPIO_FUNC_NORMAL,
};

struct pm_gpio modem_to_ap1_gpio = {
	.direction= PM_GPIO_DIR_IN,
	.output_buffer= PM_GPIO_OUT_BUF_CMOS,
	.output_value= 0,
	.pull= PM_GPIO_PULL_DN,
	.vin_sel= PM8058_GPIO_VIN_L5,
	.out_strength= PM_GPIO_STRENGTH_NO,
	.function= PM_GPIO_FUNC_NORMAL,
};

static struct msm_gpio ap_bp_pin_init[] = {
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_AP_RTS,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_UP, GPIO_CFG_2MA), "ap_rts"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_AP_RDY,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_UP, GPIO_CFG_2MA), "ap_rdy"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MDM_RESEND,	0, GPIO_CFG_INPUT,	GPIO_CFG_PULL_UP, GPIO_CFG_2MA), "mdm_resend"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MDM_RTS,	0, GPIO_CFG_INPUT,	GPIO_CFG_PULL_UP, GPIO_CFG_2MA), "mdm_rts"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_AP_RESEND,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_UP, GPIO_CFG_2MA), "ap_resend"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MDM_RDY,	0, GPIO_CFG_INPUT,	GPIO_CFG_PULL_UP, GPIO_CFG_2MA), "mdm_rdy"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_CLK,		1, GPIO_CFG_OUTPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "spi_clk" },
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MOSI,	1, GPIO_CFG_OUTPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_4MA), "spi_mosi" },
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MISO,	1, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "spi_miso" },
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_CS,		1, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_UP, GPIO_CFG_6MA), "spi_cs" },
	{GPIO_CFG(PRIMOTD_MDM_UART_RX,			3, GPIO_CFG_INPUT,	GPIO_CFG_PULL_UP, GPIO_CFG_2MA), "mdm_uart_rx"},
	{GPIO_CFG(PRIMOTD_MDM_UART_TX,			3, GPIO_CFG_OUTPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "mdm_uart_tx"},
	{GPIO_CFG(PRIMOTD_MDM_UART_CTS,			2, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "mdm_uart_cts"},
	{GPIO_CFG(PRIMOTD_MDM_UART_RTS,			3, GPIO_CFG_OUTPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "mdm_uart_rts"},
	{GPIO_CFG(PRIMOTD_MODME_NBOOT,                   0, GPIO_CFG_OUTPUT,   GPIO_CFG_PULL_UP, GPIO_CFG_2MA), "mdm_nboot"},
	{GPIO_CFG(PRIMOTD_AP_TO_MDM1, 			0, GPIO_CFG_OUTPUT,  GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA),"ap_to_mdm1"},
	{GPIO_CFG(PRIMOTD_AP_TO_MDM2, 			0, GPIO_CFG_OUTPUT,  GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA),"ap_to_mdm2"},
};

static struct msm_gpio ap_bp_pin_input_set[] = {
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_AP_RTS,	0, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "ap_rts"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_AP_RDY,	0, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "ap_rdy"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_AP_RESEND,	0, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "ap_resend"},
	{GPIO_CFG(PRIMOTD_MDM_UART_RX,			0, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "mdm_uart_rx"},
	{GPIO_CFG(PRIMOTD_MDM_UART_TX,			0, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "mdm_uart_tx"},
	{GPIO_CFG(PRIMOTD_MDM_UART_CTS,			0, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "mdm_uart_cts"},
	{GPIO_CFG(PRIMOTD_MDM_UART_RTS,			0, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "mdm_uart_rts"},
	{GPIO_CFG(PRIMOTD_AP_TO_MDM1,			0, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "ap_to_mdm1"},
	{GPIO_CFG(PRIMOTD_AP_TO_MDM2,			0, GPIO_CFG_INPUT,	GPIO_CFG_NO_PULL, GPIO_CFG_2MA), "ap_to_mdm1"},
};

static struct msm_gpio ap_bp_pin_output_set[] = {
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_AP_RTS,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "ap_rts"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_AP_RDY,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "ap_rdy"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MDM_RESEND, 0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "mdm_resend"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MDM_RTS,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "mdm_rts"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_AP_RESEND,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "ap_resend"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MDM_RDY,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "mdm_rdy"},
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_CLK,		0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "spi_clk" },
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MOSI,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "spi_mosi" },
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_MISO,	0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "spi_miso" },
	{GPIO_CFG(PRIMOTD_GPIO_SP8803COM_SPI_CS,		0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "spi_sp8803com" },
	{GPIO_CFG(PRIMOTD_MDM_UART_RX,			0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "mdm_uart_rx"},
	{GPIO_CFG(PRIMOTD_MDM_UART_TX,			0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "mdm_uart_tx"},
	{GPIO_CFG(PRIMOTD_MDM_UART_CTS,			0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "mdm_uart_cts"},
	{GPIO_CFG(PRIMOTD_MDM_UART_RTS,			0, GPIO_CFG_OUTPUT,	GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "mdm_uart_rts"},
	{GPIO_CFG(PRIMOTD_MODME_NBOOT, 			0, GPIO_CFG_OUTPUT,  GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "mdm_nboot"},
	{GPIO_CFG(PRIMOTD_AP_TO_MDM1, 			0, GPIO_CFG_OUTPUT,  GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "ap_to_mdm1"},
	{GPIO_CFG(PRIMOTD_AP_TO_MDM2, 			0, GPIO_CFG_OUTPUT,  GPIO_CFG_PULL_DOWN, GPIO_CFG_2MA), "ap_to_mdm2"},
};

static int ap_bp_control_pin[] = {
	PRIMOTD_GPIO_SP8803COM_SPI_AP_RTS,
	PRIMOTD_GPIO_SP8803COM_SPI_AP_RDY,
	PRIMOTD_GPIO_SP8803COM_SPI_MDM_RESEND,
	PRIMOTD_GPIO_SP8803COM_SPI_MDM_RTS,
	PRIMOTD_GPIO_SP8803COM_SPI_AP_RESEND,
	PRIMOTD_GPIO_SP8803COM_SPI_MDM_RDY,
	PRIMOTD_GPIO_SP8803COM_SPI_CLK,
	PRIMOTD_GPIO_SP8803COM_SPI_MOSI,
	PRIMOTD_GPIO_SP8803COM_SPI_MISO,
	PRIMOTD_GPIO_SP8803COM_SPI_CS,
	PRIMOTD_MDM_UART_RX,
	PRIMOTD_MDM_UART_TX,
	PRIMOTD_MDM_UART_CTS,
	PRIMOTD_MDM_UART_RTS,
	PRIMOTD_MODME_NBOOT,
	PRIMOTD_AP_TO_MDM1,
	PRIMOTD_AP_TO_MDM2,
};
static int init_variables(void){
	ap_bp_notify_info.power_status = AP_BP_MODEM_POWER_OFF;
	ap_bp_notify_info.state = AP_BP_STATUS_IDLE;
	ap_bp_notify_info.cpoff = 0;
	modem_power_on_filter = 0;
	return 0;
}

static int ap_bp_input_pin_config( void )
{
	int rc = 0;

	pr_info("[AP_BP]%s\n",__func__);


	rc = msm_gpios_enable(ap_bp_pin_input_set,
		ARRAY_SIZE(ap_bp_pin_input_set));

	if( rc > 0 ){
		pr_warn("[AP_BP]%s: rc =%d\n",__func__, rc);
	}
	return rc;
}
extern int sp8803com_tty_close_double_check(void);
static int ap_bp_output_pin_config( void )
{
	int rc = 0;
	int i = 0;
	int array_size = 0;
	
	pr_info("[AP_BP]%s\n",__func__);

       sp8803com_tty_close_double_check();

	rc = msm_gpios_enable(ap_bp_pin_output_set,
		ARRAY_SIZE(ap_bp_pin_output_set));

	if( rc > 0 ){
		pr_warn("[AP_BP]%s: rc =%d\n",__func__, rc);
	}

	array_size = sizeof(ap_bp_control_pin) / sizeof(ap_bp_control_pin[0]);
	for(i = 0; i< array_size; i++ ){
		gpio_set_value(ap_bp_control_pin[i], 0);
	}
	return rc;
}

static int ap_bp_init_pin_config( void )
{
	int rc = 0;
	int radio_flag = get_radio_flag();

	pr_info("[AP_BP]%s\n",__func__);


	rc = msm_gpios_enable(ap_bp_pin_init,
		ARRAY_SIZE(ap_bp_pin_init));

	if( rc > 0 ){
		pr_warn("[AP_BP]%s: rc =%d\n",__func__, rc);
	}
	
	gpio_set_value(PRIMOTD_MODME_NBOOT,1);
	gpio_set_value(PRIMOTD_AP_TO_MDM1,0);
	if((radio_flag & 0x400) || (radio_flag & 0x800)){
		gpio_set_value(PRIMOTD_AP_TO_MDM2,1);
	}
	else{
		gpio_set_value(PRIMOTD_AP_TO_MDM2,0);
	}

	return rc;
}

static int ap_bp_set_modem_power( int is_on )
{
	gpio_set_value(PRIMOTD_BB_VDD_EN,is_on);

	return 0;
}

static ssize_t modem_state_power_get(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	int power;
	int ctl_pin = 0;

	ctl_pin = gpio_get_value(PRIMOTD_BB_VDD_EN);
	power = ap_bp_notify_info.power_status;

	if ( power != ctl_pin ){
		pr_warn("[AP_BP]%s: please check modem power control pin\n",__func__);
	}
	if( power == 1 ){
		pr_info("[AP_BP]%s: modem power on\n",__func__);
	}
	else{
		pr_info("[AP_BP]%s: modem power off\n",__func__);
	}
	return sprintf(buf,"%d\n", power);
}

static ssize_t modem_state_power_set(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int ret = count;

	if ( ap_bp_notify_info.state != AP_BP_STATUS_IDLE ){
		pr_info("[AP_BP]%s: is setting modem power!\n",__func__);
		return 0;
	}

	if (count > 0) {
		switch (buf[0]) {
		case '0':
			set_modem_power(0);
			msleep(100);/*in order to make sure modem really power off */
			pr_info("[AP_BP]%s: modem power off successful!\n",__func__);
			break;
		case '1':
			if ( set_modem_power(1) == 0 ){
			pr_info("[AP_BP]%s: modem power on fail!\n",__func__);	
			return 0;
			}
			pr_info("[AP_BP]%s: modem power on successful!\n",__func__);		
			break;
		default:
			break;
		}
	}
	return ret;
}

static DEVICE_ATTR(modempower, S_IRUSR | S_IWUSR,
		modem_state_power_get, modem_state_power_set);


static ssize_t cpoff_set(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int ret = count;
	if (count > 0) {
		switch (buf[0]) {
		case '1':
			ap_bp_notify_info.cpoff = 1;
			pr_info("[AP_BP]%s: CP off is set\n",__func__);
			break;
		default:
			break;
		}
	}
	return ret;
}
static DEVICE_ATTR(cpoff, S_IRUSR | S_IWUSR, NULL, cpoff_set);

/* modempower write handler */
/* Write '0' to /sys/devices/platform/AP_BP/modempower to turn modem off */
/* Write '1' to /sys/devices/platform/AP_BP/modempower to turn modem on */
static int set_modem_power(int value)
{
	int get_status = 0;
	

	
	ap_bp_notify_info.state = AP_BP_STATUS_POWER_SET;

	pr_info("[AP_BP]%s:MODEM POWER set state, value = %d\n",__func__, value);

	if (1 == value) {
		
		if ( AP_BP_MODEM_POWER_ON == ap_bp_notify_info.power_status ){
			pr_warn("[AP_BP]%s:MODEM POWER on state error, please check! \n",__func__);
			}
		ap_bp_notify_info.power_status = AP_BP_MODEM_POWER_ON_ONGOING;
		modem_power_on_filter = 0;
		ap_bp_init_pin_config();
		ap_bp_set_modem_power(1);
		if( wait_event_interruptible_timeout(ap_bp_notify_info.wait_power_on_wq,
			 ( ap_bp_notify_info.power_status == AP_BP_MODEM_POWER_ON ),
					 msecs_to_jiffies(AP_BP_MODEM_POWER_ON_TIME_OUT) ) == 0){
				pr_info("[AP_BP], power status = %d\n",ap_bp_notify_info.power_status);
				init_variables();
				pr_err("[AP_BP]%s: modem power up timeout!\n",__func__);
				return 0;
			}
		modem_power_on_filter = 0;
		
	}
	else{

		if (ap_bp_notify_info.power_status != AP_BP_MODEM_POWER_OFF ){
 			ap_bp_notify_info.power_status = AP_BP_MODEM_POWER_OFF_ONGOING;

              	/*set some pin input (NP)*/
			ap_bp_input_pin_config();

			if ( ap_bp_notify_info.cpoff == 1 ){
				if( wait_event_interruptible_timeout(ap_bp_notify_info.wait_power_off_wq,
			 ( ap_bp_notify_info.power_status == AP_BP_MODEM_POWER_OFF ), msecs_to_jiffies(AP_BP_MODEM_POWER_OFF_TIME_OUT) )==0){
			
				get_status = gpio_get_value(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_TO_AP));
				pr_info("[AP_BP]%s: wait modem power off timeout, force power off\n",__func__);
				pr_info("[AP_BP]%s: gpio_get_value PRIMOTD_MDM_TO_AP=[%d]\n", __func__, get_status);
				}
			}
		}else{
			/*set some pin input (NP)*/
			ap_bp_input_pin_config();
		}
		ap_bp_set_modem_power(0);
	
		//set all pin output low
              ap_bp_output_pin_config();		
	}
	ap_bp_notify_info.state = AP_BP_STATUS_IDLE;
	ap_bp_notify_info.cpoff = 0 ;
	return 1;
}


#ifdef AP_BP_MDM_POWER_ON_UEVENT
static void mdm_power_on_uevent(struct work_struct *work)
{
	char *envp[] = { "MDM_POWER_ON", NULL };

	pr_info("[AP_BP] MDM_POWER_ON: kobject_uevent_env\n");

	kobject_uevent_env(ap_bp_notify_info.ap_bp_notify_kobj, KOBJ_CHANGE, envp);
}
#endif

static void mdm_assert_uevent(struct work_struct *work)
{
	char *envp[] = { "MDM_ASSERT", NULL };

	pr_info("[AP_BP] MDM_ASSERT: kobject_uevent_env\n");

	kobject_uevent_env(ap_bp_notify_info.ap_bp_notify_kobj, KOBJ_CHANGE, envp);
}

static DECLARE_DELAYED_WORK(mdm_assert_uevent_work, mdm_assert_uevent);


static irqreturn_t ap_bp_mdm_alive_irq_handler(int irq, void *dev){

	unsigned int value;

	struct ap_bp_notify_info *info = (struct ap_bp_notify_info*) dev;

	value = gpio_get_value(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_ALIVE));
	if ( AP_BP_MODEM_POWER_ON_ONGOING == info->power_status ) {
		if( value == 1 ){
			pr_info("[AP_BP]alive pin is high\n");
			if (modem_power_on_filter == 1){

				modem_power_on_filter = 0;
				info->power_status = AP_BP_MODEM_POWER_ON;
				if (list_empty(&(info->wait_power_on_wq.task_list))) {
					return IRQ_HANDLED;
				}
				wake_up_interruptible(&(info->wait_power_on_wq));
				return IRQ_HANDLED;
			}
			modem_power_on_filter = 1;
		}else{
			pr_info("[AP_BP]alive pin is low\n");
		}	
	}else if ( AP_BP_MODEM_POWER_ON == info->power_status ){
		/* report MDM_ASSERT */
		if ( ( value == 0 )&& ( ap_bp_notify_info.cpoff == 0)){
			pr_info("[AP_BP], assert, alive pin = %d\n", value );
		queue_delayed_work(ap_bp_notify_info.ap_bp_notify_wq,
					&mdm_assert_uevent_work, 0);
		}else{
			pr_info("[AP_BP], others, alive pin = %d\n", value );
		}
	}else{
		pr_info("[AP_BP], power off alive pin = %d\n", value );
	}	

	return IRQ_HANDLED;
}


static irqreturn_t ap_bp_mdm_to_ap_irq_handler(int irq, void *dev){

	unsigned int value;
	struct ap_bp_notify_info *info = (struct ap_bp_notify_info*) dev;

	value = gpio_get_value(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_TO_AP));
	if (( AP_BP_MODEM_POWER_OFF_ONGOING == info->power_status ) || ( ap_bp_notify_info.cpoff == 1)) {
		if( value == 0 ){
			info->power_status = AP_BP_MODEM_POWER_OFF;
			ap_bp_set_modem_power(0);/* avoid modem reboot */ 
			pr_info("[AP_BP]mdm_to_ap pin is low\n");
			if (list_empty(&(info->wait_power_off_wq.task_list))) {
			return IRQ_HANDLED;
			}
			wake_up_interruptible(&(info->wait_power_off_wq));
				return IRQ_HANDLED;
		}
		else{
			pr_info("[AP_BP]mdm_to_ap pin is high\n");
		}	
	}
	else{
			pr_info("[AP_BP], Others mdm_to_ap pin = %d\n", value );

	}

	return IRQ_HANDLED;	
}

static int ap_bp_gpio_request_irq(unsigned int gpio, unsigned int *irq,
		irq_handler_t handler, unsigned long flags,
		const char *name, unsigned int wake, void *arg)
{
	int ret = 0;

	ret = gpio_request(gpio, name);
	if (unlikely(ret < 0))
		goto exit_err;
	ret = gpio_direction_input(gpio);
	if (unlikely(ret < 0))
		goto exit_err_free_gpio;
	if (likely((*irq)==0)) {
		ret = gpio_to_irq(gpio);
		if (unlikely(ret < 0))
			goto exit_err_free_gpio;
		*irq = (unsigned int) ret;
	}
	ret = request_any_context_irq(*irq, handler, flags, name, arg);

	if (unlikely(ret < 0))
		goto exit_err_free_gpio;

	return ret;

#ifdef AP_BP_IRQ_WAKE
	ret = irq_set_irq_wake(*irq, wake);
	if (likely(ret >= 0))
		return ret;
#endif

exit_err_free_gpio:
	gpio_free(gpio);
exit_err:
	return ret;
}

static int ap_bp_gpio_free_irq( unsigned int *irq, void *arg)
{
	free_irq(*irq, arg);
	return 0;
}

static int ap_bp_notify_driver_probe(struct platform_device *pdev){

	int ret = 0;

	ret = sysfs_create_file(&pdev->dev.kobj, &dev_attr_modempower.attr);
	if (ret){
		pr_err("[AP_BP]%s: modempower sysfs create fail!\n",__func__);
		goto err_file_modempower;
	}

	ret = sysfs_create_file(&pdev->dev.kobj, &dev_attr_cpoff.attr);
	if (ret){
		pr_err("[AP_BP]%s: cpoff sysfs create fail!\n",__func__);
		goto err_file_dev_attr_cpoff;
	}

	ap_bp_notify_info.ap_bp_notify_kobj = &pdev->dev.kobj;
	ap_bp_notify_info.ap_bp_notify_wq = create_workqueue("ap_bp_notify");

	if (ap_bp_notify_info.ap_bp_notify_wq == NULL) {
		ret = -ENOMEM;
		pr_err("[AP_BP]%s: Failed to create ap bp notify workqueue\n",__func__);
		goto err_create_notify_work;
	}

	/* set mdm_alive pin */
	ret = pm8xxx_gpio_config(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_ALIVE),
		&modem_alive_gpio);
	if (ret) {
		pr_err("[AP_BP]%s: Failed to config PMIC MDM_ALVE\n",__func__);
		goto err_mdm_alive_config;
	}
	ret = ap_bp_gpio_request_irq(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_ALIVE),
			&(ap_bp_notify_info.modem_alive_irq),
			ap_bp_mdm_alive_irq_handler, AP_BP_IRQ_TYPE, "AP_BP", 1,
			&ap_bp_notify_info);
	if (ret < 0) {
		pr_err("[AP_BP]%s: Failed to request PMIC IRQ (0x%08X)\n", __func__,ret);
		goto err_mdm_alive_request_irq;
	}

	/* set mdm_to_ap1 */
	ret = pm8xxx_gpio_config(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_TO_AP),
		&modem_to_ap1_gpio);
	if (ret) {
		pr_err("[AP_BP]%s: Failed to config PMIC MDM_AP1\n",__func__);
		goto err_mdm_ap1_config;
	}
	ret = ap_bp_gpio_request_irq(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_TO_AP),
			&(ap_bp_notify_info.modem_to_ap_irq),
			ap_bp_mdm_to_ap_irq_handler, AP_BP_IRQ_TYPE, "AP_BP", 0,
			&ap_bp_notify_info);
	if (ret < 0) {
		pr_err("[AP_BP]%s: Failed to request PMIC IRQ (0x%08X)\n", __func__,ret);
		goto err_mdm_ap1_request_irq;
	}

	init_waitqueue_head(&ap_bp_notify_info.wait_power_off_wq);
	init_waitqueue_head(&ap_bp_notify_info.wait_power_on_wq);

	goto out_ok;

err_mdm_ap1_request_irq:
err_mdm_ap1_config:

	ap_bp_gpio_free_irq(&(ap_bp_notify_info.modem_alive_irq),&ap_bp_notify_info);

err_mdm_alive_request_irq:
err_mdm_alive_config:

	destroy_workqueue(ap_bp_notify_info.ap_bp_notify_wq);

err_create_notify_work:
	sysfs_remove_file(&pdev->dev.kobj, &dev_attr_cpoff.attr);

err_file_dev_attr_cpoff:
	sysfs_remove_file(&pdev->dev.kobj, &dev_attr_modempower.attr);

err_file_modempower:
out_ok:

	ap_bp_notify_info.power_status = AP_BP_MODEM_POWER_OFF;
	ap_bp_notify_info.state = AP_BP_STATUS_IDLE;
	ap_bp_notify_info.cpoff = 0;
	modem_power_on_filter = 0;

	return ret;
}

#ifdef CONFIG_PM
static int ap_bp_notify_suspend(struct platform_device *pdev,pm_message_t state)
{
	pr_info("[AP_BP]%s: entry suspend\n", __func__);
	if(ap_bp_notify_info.power_status == AP_BP_MODEM_POWER_ON)
		enable_irq_wake(gpio_to_irq(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_ALIVE)));
	pr_info("[AP_BP]%s: 	quit suspend\n", __func__);
	return 0;
}
static int ap_bp_notify_resume(struct platform_device *pdev)
{
	pr_info("[AP_BP]%s: entry resume\n", __func__);
	if(ap_bp_notify_info.power_status == AP_BP_MODEM_POWER_ON)
		disable_irq_wake(gpio_to_irq(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_ALIVE)));
	pr_info("[AP_BP]%s: quit resume\n", __func__);
	return 0;
}
#else
static int ap_bp_notify_suspend(struct platform_device *pdev,pm_message_t state)
{
	return 0;
}

static int ap_bp_notify_resume(struct platform_device *pdev)
{
	return 0;
}
#endif

static int ap_bp_notify_driver_remove(struct platform_device *pdev)
{
	ap_bp_gpio_free_irq(&ap_bp_notify_info.modem_alive_irq, &ap_bp_notify_info);
	ap_bp_gpio_free_irq(&ap_bp_notify_info.modem_to_ap_irq, &ap_bp_notify_info);
	destroy_workqueue(ap_bp_notify_info.ap_bp_notify_wq);
	sysfs_remove_file(&pdev->dev.kobj, &dev_attr_cpoff.attr);
	sysfs_remove_file(&pdev->dev.kobj, &dev_attr_modempower.attr);
	gpio_free(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_ALIVE));
	gpio_free(PM8058_GPIO_PM_TO_SYS(PRIMOTD_MDM_TO_AP));
	return 0;
}

static struct platform_driver ap_bp_notify_driver = {
	.probe = ap_bp_notify_driver_probe,
	.remove = ap_bp_notify_driver_remove,
	.suspend = ap_bp_notify_suspend,
	.resume = ap_bp_notify_resume,
	.driver = {
		.name	= "AP_BP",
		.owner	= THIS_MODULE,
	},
};

static int __init ap_bp_notify_init(void)
{
	int ret;
	ret = platform_driver_register(&ap_bp_notify_driver);
	return ret;
}

static void __exit ap_bp_notify_exit(void)
{
	platform_driver_unregister(&ap_bp_notify_driver);
}

module_init(ap_bp_notify_init);
module_exit(ap_bp_notify_exit);

MODULE_DESCRIPTION("ap_bp notify");
MODULE_LICENSE("GPL");
