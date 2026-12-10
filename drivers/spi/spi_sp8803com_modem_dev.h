/* linux/driver/spi/spi_sp8803com_modem_dev.h
 *
 *
 * Copyright (C) 2011 HTC Corporation.
 * Author: Huifang Li <huifang_li@htc.com>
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

#ifndef _SPI_SP8803COM_MODEM_DEV_H
#define _SPI_SP8803COM_MODEM_DEV_H

#define SPI_SP8803COM_MODEM_DEBUG

#define SPI_SP8803COM_MODEM_PACKET_HEADER_TAG 	0x7E7F

#define SPI_SP8803COM_MODEM_PACKET_TYPE		0xAA55

#define SPI_SP8803COM_MODEM_PACKET_SIZE		64

#define SPI_SP8803COM_STATUS_INITIALIZED 		0x00
#define SPI_SP8803COM_STATUS_VALID			0x01
#define SPI_SP8803COM_STATUS_SEND_DATA		0x02
#define SPI_SP8803COM_STATUS_RECEIVE_DATA		0x04
#define SPI_SP8803COM_STATUS_TTY_WRITE_DATA	0x08
#define SPI_SP8803COM_STATUS_TTY_READ_DATA	0x10
#define SPI_SP8803COM_STATUS_TTY_WRITE_BUFF_FULL	0x20
#define SPI_SP8803COM_STATUS_TTY_READ_BUFF_FULL	0x40
#define SPI_SP8803COM_STATUS_SUSPEND      	0x80
#define SPI_SP8803COM_STATUS_RESUME       	0x100
#define SPI_SP8803COM_STATUS_MODEM_NO_RESPONSE   0x200


enum {
	ERR_NONE = 0,
	ERR_HEAD,
	ERR_TAIL,
	ERR_DATA,
	ERR_TYPE,
	ERR_CRC,
	ERR_LEN,
	ERR_STATE,
	ERR_UNKNOWN
};

/*modem data packet header*/
struct spi_sp8803com_modem_packet_header_t {
	unsigned short head_tag;		/*0x0x7E7F */
	unsigned short packet_type;		/*0xAA55 */
	unsigned int   len;
	unsigned int   frame_num;
	unsigned int   reserved;
};


/*data must be aligned at 4 bytes*/
struct spi_sp8803com_modem_packet_t {
	struct spi_sp8803com_modem_packet_header_t header;
	char data[48];
};

struct spi_sp8803com_modem_dev_t {
	union {
		char *buf_8;
		short *buf_16;
		int *buf_32;
	} rx_buf;

	union {
		char *buf_8;
		short *buf_16;
		int *buf_32;
	} tx_buf;

	char *rx_data_buf;
	volatile short rx_data_len;

	char *tx_data_buf;
	volatile short tx_data_len;

	unsigned char *rbuf;
	unsigned char *tbuf;

	volatile short   rx_dma_data_len;

	volatile int state;


	wait_queue_head_t spi_read_wq;
	wait_queue_head_t spi_write_wq;

	wait_queue_head_t spi_read_thread_wq;
	wait_queue_head_t spi_write_thread_wq;
	
	wait_queue_head_t spi_tty_write_wq;

	wait_queue_head_t spi_tty_unthrottle_wq;
	wait_queue_head_t spi_tty_close_wq;


	struct workqueue_struct *tx_workqueue;
	struct work_struct       tx_work_data;

	struct workqueue_struct *rx_workqueue;
	struct work_struct       rx_work_data;

	volatile int modem_rdy;
	volatile int modem_rts;
	volatile int modem_wakeup;
	volatile int modem_sleep;
	volatile int modem_life;
	volatile int modem_resend;

	int modem_rts_irq;
	int modem_rdy_irq;
	int modem_wakeup_irq;
	int modem_sleep_irq;
	int modem_life_irq;

	bool   suspended;
	bool   opened;
	bool   enable_irq;

	struct wake_lock rx_wake_lock;
	struct wake_lock tx_wake_lock;

	volatile unsigned long start_jif;
	volatile unsigned long end_jif;


#ifdef SP8803COM_SPI_MODEM_DEBUG
	unsigned int total_packet;
	unsigned int err_packet;
#endif
};

#endif
