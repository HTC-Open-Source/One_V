/* linux/arch/arm/mach-msm/board-primotd.h
 * Copyright (C) 2007-2009 HTC Corporation.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
*/

#ifndef __ARCH_ARM_MACH_MSM_BOARD_PRIMOTD_H
#define __ARCH_ARM_MACH_MSM_BOARD_PRIMOTD_H

#include <mach/board.h>

#define PRIMOTD_GPIO_UART2_RX 	51
#define PRIMOTD_GPIO_UART2_TX 	52

/*
 * Qualcomm 8x55/7x30 platform's DMA device provides 15 CRCIs,
 * each of them are dedicated to a specific device.
 * Yet there are 3 pairs of them, which can be switched for SPI using.
 *   MUX_SELECT      CRCI 1 & 2      CRCI 8 & 9      CRCI 14 & 15
 *       00              CE           UART1DM          UART2DM
 *       01              CE             SPI            UART2DM
 *       10              CE           UART1DM            SPI
 *       11             SPI           UART1DM          UART2DM
 */
#define MSM_DMA_CRCI_MUX_SELECT	(3)	/* Binary 11 */
#define ADMH0_GP_CTL_BASE	0xAC200000
#define ADMH0_GP_CTL_OFFSET	0x3D8
#define ADMH0_GP_CTL_PHYS	(ADMH0_GP_CTL_BASE + ADMH0_GP_CTL_OFFSET)
#define MSM_DMA_CRCI_MUX_PHYS	ADMH0_GP_CTL
#define MSM_DMA_CRCI_MUX_SHIFT	(12)
#define MSM_DMA_CRCI_MUX_BMASK	(3 << MSM_DMA_CRCI_MUX_SHIFT)


/* Macros assume PMIC GPIOs start at 0 */
#define PM8058_GPIO_PM_TO_SYS(pm_gpio)     (pm_gpio + NR_GPIO_IRQS)
#define PM8058_GPIO_SYS_TO_PM(sys_gpio)    (sys_gpio - NR_GPIO_IRQS)

#define MSM_LINUX_BASE1		0x03F00000
#define MSM_LINUX_BASE1_END	0x0FFFFFFF
#define MSM_LINUX_SIZE1		(MSM_LINUX_BASE1_END - MSM_LINUX_BASE1 + 1)
#define MSM_LINUX_BASE2		0x40000000
#define MSM_LINUX_BASE2_END	0x4FFFFFFF - MSM_FB_SIZE
#define MSM_LINUX_SIZE2		(MSM_LINUX_BASE2_END - MSM_LINUX_BASE2 + 1)

#define MSM_GPU_MEM_BASE	0x00100000
#define MSM_GPU_MEM_SIZE	0x00300000

#define MSM_RAM_CONSOLE_BASE	0x00500000
#define MSM_RAM_CONSOLE_SIZE	0x00100000

#define MSM_PMEM_ADSP2_SIZE	0x002C0000

#define MSM_PMEM_AUDIO_SIZE     0x00200000

#define MSM_PMEM_ADSP_SIZE	0x02600000	/* 64MB -> 55MB */

#define PMEM_KERNEL_EBI1_SIZE   0x00700000

#define MSM_PMEM_CAMERA_BASE	0x4EB00000
#define MSM_PMEM_CAMERA_SIZE	0x00000000

#define MSM_PMEM_SF_SIZE	0x01000000

#define MSM_FB_BASE		0x4FB00000
#define MSM_FB_SIZE		0x00500000

#define PRIMOTD_GPIO_WIFI_IRQ             147
#define PRIMOTD_GPIO_WIFI_SHUTDOWN_N       14

#define PRIMOTD_GPIO_KEYPAD_POWER_KEY		46
#define PRIMOTD_GPIO_TORCH_EN			98


#define PRIMOTD_LAYOUTS			{ \
		{ { 0,  1, 0}, { -1, 0,  0}, {0, 0,  1} }, \
		{ { 0, -1, 0}, { 1,  0,  0}, {0, 0, -1} }, \
		{ { -1, 0, 0}, { 0, -1,  0}, {0, 0,  1} }, \
		{ {-1,  0, 0}, { 0,  0, -1}, {0, 1,  0} }  \
					}
#define PRIMOTD_LCD_G0				(18)
#define PRIMOTD_LCD_G1				(19)
#define PRIMOTD_LCD_B0				(20)
#define PRIMOTD_LCD_B1				(21)
#define PRIMOTD_LCD_B2				(22)
#define PRIMOTD_LCD_R0				(23)
#define PRIMOTD_LCD_R1				(24)
#define PRIMOTD_LCD_R2				(25)

#define PRIMOTD_LCD_PCLK			(90)
#define PRIMOTD_LCD_DE             		(91)
#define PRIMOTD_LCD_VSYNC        		(92)
#define PRIMOTD_LCD_HSYNC			(93)
#define PRIMOTD_LCD_G2				(94)
#define PRIMOTD_LCD_G3				(95)
#define PRIMOTD_LCD_G4				(96)
#define PRIMOTD_LCD_G5 				(97)
#define PRIMOTD_LCD_G6				(98)
#define PRIMOTD_LCD_G7				(99)
#define PRIMOTD_LCD_B3				(100)
#define PRIMOTD_LCD_B4				(101)
#define PRIMOTD_LCD_B5				(102)
#define PRIMOTD_LCD_B6				(103)
#define PRIMOTD_LCD_B7				(104)
#define PRIMOTD_LCD_R3 				(105)
#define PRIMOTD_LCD_R4				(106)
#define PRIMOTD_LCD_R5				(107)
#define PRIMOTD_LCD_R6				(108)
#define PRIMOTD_LCD_R7				(109)

#define PRIMOTD_LCD_SPI_DIN			(120)
#define PRIMOTD_LCD_SPI_CS1			(121)
#define PRIMOTD_LCD_SPI_CLK			(122)
#define PRIMOTD_LCD_SPI_DOUT			(123)

#define PRIMOTD_LCD_RST_ID1		(126)
#define PRIMOTD_LCD_ID0			(129)
/* BT */
#define PRIMOTD_GPIO_BT_UART1_RTS      (134)
#define PRIMOTD_GPIO_BT_UART1_CTS      (135)
#define PRIMOTD_GPIO_BT_UART1_RX       (136)
#define PRIMOTD_GPIO_BT_UART1_TX       (137)
#define PRIMOTD_GPIO_BT_WAKE           (31)
#define PRIMOTD_GPIO_BT_SHUTDOWN_N     (2)
#define PRIMOTD_GPIO_BT_RESET_N        (12)
#define PRIMOTD_GPIO_BT_HOST_WAKE      (145)


#define PRIMOTD_GPIO_BT_PCM_OUT        (138)
#define PRIMOTD_GPIO_BT_PCM_IN         (139)
#define PRIMOTD_GPIO_AUD_UART_OE       (140)
#define PRIMOTD_GPIO_BT_PCM_CLK        (141)


/* USB */
#define PRIMOTD_GPIO_UART_SW_EN			(1)
#define PRIMOTD_AP_TO_MDM2			(5)
#define PRIMOTD_AP_MDM_USB_SW                   (36)
#define PRIMOTD_AUD_UART_SW                     (30)
#define PRIMOTD_GPIO_USB_ID_PIN			(49)
#define PRIMOTD_GPIO_USB_SW_EN                  (146)

#define PRIMOTD_GPIO_FLASH_RST			(7)
#define PRIMOTD_GPIO_FLASH_TORCH		(156)

/*SPI*/
#ifdef CONFIG_SPI_SP8803COM
#define PRIMOTD_GPIO_SP8803COM_SPI_AP_RTS (6)
#define PRIMOTD_GPIO_SP8803COM_SPI_AP_RDY (10)
#define PRIMOTD_GPIO_SP8803COM_SPI_MDM_RESEND (124)
#define PRIMOTD_GPIO_SP8803COM_SPI_MDM_RTS (142)
#define PRIMOTD_GPIO_SP8803COM_SPI_AP_RESEND (162)
#define PRIMOTD_GPIO_SP8803COM_SPI_MDM_RDY (180)

#define PRIMOTD_GPIO_SP8803COM_SPI_CLK (45)
#define PRIMOTD_GPIO_SP8803COM_SPI_MOSI (47)
#define PRIMOTD_GPIO_SP8803COM_SPI_MISO (48)
#define PRIMOTD_GPIO_SP8803COM_SPI_CS (44)
#endif

/*
#define PRIMOTD_SPI_CS2                (87)
#define PRIMOTD_SPI_CLK                (45)
*/
#define PRIMOTD_GPIO_PS_HOLD	(29)

/*#define PRIMOTD_AUD_CODEC_EN          (36)*/
/*#define PRIMOTD_AUD_MICPATH_SEL		(127)*/

/* modem */
#define PRIMOTD_MODME_NBOOT                    (0)
#define PRIMOTD_BB_VDD_EN                      (3)
#define PRIMOTD_AP_TO_MDM1                     (9)
#define PRIMOTD_MDM_UART_RX	(85)
#define PRIMOTD_MDM_UART_TX	(87)
#define PRIMOTD_MDM_UART_CTS	(88)
#define PRIMOTD_MDM_UART_RTS	(89)

/* EMMC */
#define PRIMOTD_GPIO_EMMC_RST			  (86)

/* Touch */
#define PRIMOTD_GPIO_TP_ATT_N			(26)

/* Camera */
#define PRIMOTD_CAM_I2C_SCL					(16)
#define PRIMOTD_CAM_I2C_SDA					(17)
#define PRIMOTD_CAM1_PWD						(35)
#define PRIMOTD_CAM1_VCM_PWD					(34)
#define PRIMOTD_CAM_MCLK						(15)
#define PRIMOTD_CAM_ID						(37)

#ifdef CONFIG_RAWCHIP
/* Rawchip */
#define PRIMOTD_RAW_INTR0					(142)
#define PRIMOTD_RAW_INTR1					(18)
#define PRIMOTD_RAW_RSTN						(19)

/* Rawchip SPI */
#define PRIMOTD_MCAM_SPI_DO					(47)
#define PRIMOTD_MCAM_SPI_DI					(48)
#define PRIMOTD_MCAM_SPI_CLK					(45)
#define PRIMOTD_MCAM_SPI_CS					(89)
#endif
#define PMIC_GPIO_INT		27
#define PRIMOTD_GPIO_PS_HOLD	(29) /*ACPU GPIO Number 29*/

/* PMIC GPIO */
#define PMGPIO(x) (x-1)
#define PRIMOTD_SIM_DOOR				PMGPIO(3)
/* audio */
#define PRIMOTD_GPIO_AUD_AIC3008_RESET	PMGPIO(5)
#define PRIMOTD_GPIO_GSENSOR_INT2		PMGPIO(6)
#define PRIMOTD_GPIO_GSENSOR_INT		PMGPIO(7)
/* 35mm headset */
#define PRIMOTD_AUD_REMO_PRES			PMGPIO(8)
#define PRIMOTD_PMIC_GPIO_USB_ID1_PIN		PMGPIO(10)
#define PRIMOTD_GPIO_35MM_HEADSET_DET		PMGPIO(11)
#define PRIMOTD_AUD_SPK_SD				PMGPIO(12)
/* modem */
#define PRIMOTD_MDM_ALIVE                       PMGPIO(13)
#define PRIMOTD_MDM_TO_AP                       PMGPIO(14)
#define PRIMOTD_GPIO_FLASH_EN			PMGPIO(15)
#define PRIMOTD_VOL_UP					PMGPIO(16)
#define PRIMOTD_VOL_DN					PMGPIO(17)
/*#define PRIMOTD_AUD_HANDSET_ENO		PMGPIO(19)//Primotd doesn't have this pin, sync mecha audio.*/
/*#define PRIMOTD_GPIO_PS_EN				PMGPIO(20)*/
#define PRIMOTD_TP_RSTz					PMGPIO(21)
#define PRIMOTD_GPIO_PS_INT_N			PMGPIO(22)
/*#define PRIMOTD_GPIO_UP_INT_N			PMGPIO(23)*/
/* Primo#U move amber/green to LED_DRV0/LED_DRV1
#define PRIMOTD_GREEN_LED				PMGPIO(24)
#define PRIMOTD_AMBER_LED				PMGPIO(25)
*/
/* audio */
#define PRIMOTD_GPIO_CHG_INT				PMGPIO(23)
#define PRIMOTD_GPIO_AUD_PWR_EN			PMGPIO(24)
#define PRIMOTD_AUD_AMP_EN				PMGPIO(26)
#define PRIMOTD_H_SIM_RST				PMGPIO(27)
#define PRIMOTD_SIM_RST					PMGPIO(28)
#define PRIMOTD_H_SIM_CLK				PMGPIO(29)
#define PRIMOTD_SIM_CLK					PMGPIO(30)
#define PRIMOTD_CHG_STAT				PMGPIO(33)
#define PRIMOTD_GPIO_SDMC_CD_N				PMGPIO(34)
/*#define PRIMOTD_GPIO_LS_EN				PMGPIO(35)*/
/*#define PRIMOTD_GPIO_uP_RST 			PMGPIO(36)*/
#define PRIMOTD_GPIO_COMPASS_INT_N	PMGPIO(37)
#define PRIMOTD_GPIO_WIFI_BT_SLEEP_CLK_EN	PMGPIO(38)

/*display*/
extern struct platform_device msm_device_mdp;
extern struct platform_device msm_device_mddi0;
extern int panel_type;

int primotd_init_mmc(unsigned int sys_rev);
void __init primotd_audio_init(void);
int primotd_init_keypad(void);
int __init primotd_wifi_init(void);

/*primotd and primotdw will share one panel code */
int __init primotd_init_panel(void);
#endif /* __ARCH_ARM_MACH_MSM_BOARD_PRIMOTD_H */
