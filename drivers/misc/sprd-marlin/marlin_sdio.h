/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MARLIN_SDIO_H_
#define _MARLIN_SDIO_H_

#include <linux/types.h>

#define MARLIN_INVALID_CHN	16
#define MARLIN_WIFI_CHN_8	8
#define MARLIN_WIFI_CHN_9	9
#define MARLIN_DL_CHN_WRITE	3
#define MARLIN_DL_CHN_READ	12

int sdio_chn_status(unsigned short chn, unsigned short *status);
int sdio_dev_get_chn_datalen(unsigned int chn);
int sdio_dev_read(unsigned int chn, void *read_buf, unsigned int *count);
int sdio_dev_write(unsigned int chn, void *data_buf, unsigned int count);
int sdio_read_wlan(unsigned int chn, void *read_buf, unsigned int *count);
int sdiodev_readchn_init(int chn, void *callback, bool with_para);
int sdiodev_readchn_uninit(unsigned int chn);
int set_wlan_status(int status);
int set_marlin_wakeup(unsigned int chn, unsigned int user_id);
int set_marlin_sleep(unsigned int chn, unsigned int user_id);
int get_sprd_download_fin(void);
void set_sprd_download_fin(int dl_tag);
void marlin_pa_enable(bool enable);
int marlin_get_data_irq_val(void);

#endif /* _MARLIN_SDIO_H_ */
