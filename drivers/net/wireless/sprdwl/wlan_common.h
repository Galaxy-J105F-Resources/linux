#ifndef SPRD_WLAN_COMMON_H_
#define SPRD_WLAN_COMMON_H_

#include <linux/version.h>
#include <linux/proc_fs.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/ieee80211.h>
#include <linux/printk.h>
#include <linux/inetdevice.h>
#include <net/cfg80211.h>
#include <linux/kernel.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <net/ieee80211_radiotap.h>
#include <linux/etherdevice.h>
#include <linux/string.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/init.h>
#include <linux/workqueue.h>
#include <linux/ipv6.h>
#include <linux/ip.h>
#include <asm/byteorder.h>
#include <linux/platform_device.h>
#include <linux/atomic.h>
#include <linux/wait.h>
#include <linux/semaphore.h>
#include <linux/vmalloc.h>
#include <linux/kthread.h>
#include <linux/time.h>
#include <linux/ktime.h>
#include <linux/timer.h>
#include <linux/completion.h>
#include <linux/of.h>
#include <linux/uaccess.h>
#include <linux/sched/rt.h>
#include <uapi/linux/sched/types.h>
#include "marlin_sdio.h"
#include "wlan_fifo.h"
#include "wlan_cmd.h"
#include "wlan_cfg80211.h"
#include "wlan_msg_q.h"
#include "wlan_qos.h"

/* Linux 6.12 compatibility shims for 3.10 Androidisms */
struct wake_lock { int dummy; };
#define WAKE_LOCK_SUSPEND 0
static inline void wake_lock_init(struct wake_lock *l, int t, const char *n) {}
static inline void wake_lock_destroy(struct wake_lock *l) {}
static inline void wake_lock(struct wake_lock *l) {}
static inline void wake_lock_timeout(struct wake_lock *l, long to) {}
static inline void wake_unlock(struct wake_lock *l) {}

struct early_suspend {
	void (*suspend)(struct early_suspend *h);
	void (*resume)(struct early_suspend *h);
};
static inline void register_early_suspend(struct early_suspend *h) {}
static inline void unregister_early_suspend(struct early_suspend *h) {}

struct sprd_timeval {
	s64 tv_sec;
	long tv_usec;
};
#define timeval sprd_timeval
static inline void do_gettimeofday(struct sprd_timeval *tv)
{
	struct timespec64 ts;
	ktime_get_real_ts64(&ts);
	tv->tv_sec = ts.tv_sec;
	tv->tv_usec = ts.tv_nsec / 1000;
}

static inline void mdbg_assert_interface(void) {}
static inline void mdbg_sdio_read(void) {}
static inline void mdbg_at_cmd_read(void) {}
static inline void mdbg_loopcheck_read(void) {}
static inline bool get_sdiohal_status(void) { return get_sprd_download_fin() == 1; }
static inline void wlan_nl_init(void) {}
static inline void wlan_nl_deinit(void) {}
static inline int hostap_conf_load(char *filename, unsigned char *key_val) { return -ENOENT; }
#define strnicmp strncasecmp
#define netif_rx_ni netif_rx
#define IEEE80211_BAND_2GHZ NL80211_BAND_2GHZ
#define IEEE80211_BAND_5GHZ NL80211_BAND_5GHZ
#define IEEE80211_NUM_BANDS NUM_NL80211_BANDS
#define WIFI_DIRECT_SUPPORT_DISABLED 1
static inline void sprd_cfg80211_scan_done(struct cfg80211_scan_request *req, bool aborted)
{
	struct cfg80211_scan_info info = { .aborted = aborted };
	cfg80211_scan_done(req, &info);
}

/* #define WLAN_LESS_WAKEUP_CP */
#define WLAN_THREAD_SLEPP_POLICE
/* #define WIFI_DRV_WAPI */

#define INCR_RING_BUFF_INDX(indx,max_num)    ((((indx) + 1) < (max_num)) ?  ((indx) + 1) : (0) )
#define SDIO_ALIGN_SIZE                      (1024)
#define ALIGN_4BYTE(a)                       (  (((a)+3)&(~3))  ) 
#define MAX_TX_BUFFER_ID                     (12)
#define TEST_BIT(a, k)                       ((a>>k)&1)
#define CLEAR_BIT(a, k)                      ({a = ( a&(~(1<<k)) );0;})
#define SET_BIT(a, k)                        ({a=( a | (1<<k) ); 0; })
#define WLAN_SYSTEM_DBG                      TEST_BIT(g_dbg, 1)
#define WLAN_PATH_DBG                        TEST_BIT(g_dbg, 2)
#define WLAN_HEX_DBG                         TEST_BIT(g_dbg, 3)
#define ETH_PCAP                             TEST_BIT(g_dbg, 4)
#define MAC_PCAP                             TEST_BIT(g_dbg, 5)
#define ETH_ALEN		                     (6)
#define SIOGETSSID                           (0x89F2)

/* HW_TX_SIZE, HW_RX_SIZE and PKT_AGGR_NUM must keep pace with CP
 * TX: CP discrp number 38, use 3 blocks, 13k per block
 * PKT_AGGR_NUM 12 = 38 / 3
 */
#define OK                                   ( 0)
#define ERROR                                (-1) 
#define HW_TX_SIZE                           (13312)
#define HW_RX_SIZE                           (12288)
#define PKT_AGGR_NUM                         (12)
#define SDIO_RX_GPIO                         (132)
#define MAX_TCP_SESSION                      (10)
#define CMD_BLACKLIST_ENABLE		"BLOCK"
#define CMD_BLACKLIST_DISABLE		"UNBLOCK"

#define CMD_ADD_WHITELIST           "WHITE_ADD"
#define CMD_DEL_WHITELIST           "WHITE_DEL"
#define CMD_ENABLE_WHITELIST        "WHITE_EN"
#define CMD_DISABLE_WHITELIST       "WHITE_DIS"
#define HIDDEN_SSID                 "HIDDEN_SSID"
#define SET_FCC_CHANNEL             "SET_FCC_CHANNEL"
#define CMD_SETSUSPENDMODE          "SETSUSPENDMODE"

#define KERNEL_DEBUG_LEVE     KERN_INFO

#define printkd(fmt, ...)     ({if(WLAN_SYSTEM_DBG)printk("[SC2331]" fmt, ##__VA_ARGS__); 0; })
#define printkp(fmt, ...)     ({if(WLAN_PATH_DBG)printk("[SC2331]" fmt, ##__VA_ARGS__); 0; })
#define printke(fmt, ...)     ({printk(KERNEL_DEBUG_LEVE "[SC2331]" fmt, ##__VA_ARGS__); 0; })
#define ASSERT(fmt, ...)      ({printk(KERNEL_DEBUG_LEVE  "[SC2331][ASSERT][%s][%d]" fmt "\n", __func__, __LINE__,  ##__VA_ARGS__); 0; })

#define MACSTR "%02x:%02x:%02x:%02x:%02x:%02x"
#define MAC2STR(a) (a)[0], (a)[1], (a)[2], (a)[3], (a)[4], (a)[5]

#define MAX_RX_MALFORMED_NUM	(2)
typedef struct
{
	unsigned char  chn[16];
	unsigned char  num;
	unsigned short bit_map;
	spinlock_t     lock;
	int            gpio_high;
    int            chn_timeout_cnt;
	unsigned long  timeout;
	unsigned long  timeout_time;
	bool           timeout_flag;
}sdio_chn_t;

typedef enum
{
	MSG_Q_ID_0 = 0,
	MSG_Q_ID_1,
	MSG_Q_ID_2,
	MSG_Q_ID_3,
	MSG_Q_ID_4,
	MSG_Q_MAX_ID,
}MSG_Q_ID_T;

typedef enum
{
	NETIF_0_ID   = 0,
	NETIF_1_ID   = 1,
	WLAN_MAX_ID  = 2,
}NETIF_ID_T;

typedef struct
{
	int              exit;
	struct semaphore sem;
	int drv_status;
	int cp2_status;	
}drv_sync_t;

typedef struct
{
	sdio_chn_t            sdio_tx_chn;
	sdio_chn_t            sdio_rx_chn;
	unsigned int          tx_cnt;
	unsigned int          rx_cnt;
	unsigned int          rx_record;
	struct wake_lock      wlan_lock;
	struct early_suspend  early_suspend;
	int                   wakeup;
	struct timer_list     wakeup_timer;
	unsigned long         wakeup_time;
	int                   can_sleep;
	u32 rx_gpio;
}hw_info_t;

typedef struct
{
	struct task_struct *task;
	struct semaphore    sem;
	int                 null_run;
	int                 max_null_run;
	int                 idle_sleep;
	int                 prio;
	unsigned int        need_tx;
	unsigned int        done_tx;
	unsigned int        need_rx;
	unsigned int        done_rx;
	atomic_t            retry;
	/*exit_status: 0 --not exit; 1--already exit.*/
	atomic_t exit_status;
	int exit_flag;
}wlan_thread_t;

typedef struct
{
	wait_queue_head_t  waitQ;
	int                wakeup;
	struct mutex       cmd_lock;
	struct mutex       mem_lock;
	atomic_t           refcnt;
	unsigned char     *mem;
}wlan_cmd_t;

typedef struct
{
    struct work_struct       work;
    unsigned short           frame_type;
    bool                     reg;
    void                    *vif;
}register_frame_param_t;

typedef struct
{
	struct wake_lock                  scan_done_lock;
	atomic_t                          scan_status;
	struct cfg80211_scan_request     *scan_request;
	struct timer_list                 scan_timeout;
	int                               connect_status;
	int                               ssid_len;
	unsigned char                     ssid[IEEE80211_MAX_SSID_LEN];
	unsigned char                     bssid[ETH_ALEN];
	unsigned char                     cipher_type;
	unsigned char                     key_index[2];
	unsigned char                     key[2][4][WLAN_MAX_KEY_LEN];
	unsigned char                     key_len[2][4];
	unsigned char                     key_txrsc[2][WLAN_MAX_KEY_LEN];
	unsigned char                    *scan_frame_array;
	int                               p2p_mode;
	register_frame_param_t            register_frame;
	int is_bgscan;
	int over_ds;
}wlan_cfg80211_t;

/* Best not to use the work to send deauth cmd
 * FIXME in the future
 */
struct deauth_info {
	struct work_struct work;
	/* 60 length is enough, maybe FIXME */
	unsigned char mac[60];
	unsigned short len;
};

typedef struct
{
	int            tid;
	int            active;
	unsigned int   data_seq;
	unsigned int   ack_seq;
	struct timeval data_time;
	struct timeval ack_time;
	msg_q_t        msg_q;
}wlan_tcp_session_t;

typedef struct
{
	struct net_device                *ndev;
	struct wireless_dev               wdev;
	unsigned short                    id;
	unsigned char                     mac[ETH_ALEN];
	unsigned char                     beacon_loss;
	int                               mode;	
	wlan_cfg80211_t                   cfg80211;
	struct deauth_info	              deauth_info;
	txfifo_t                          txfifo;
	msg_q_t                           msg_q[MSG_Q_MAX_ID];
	qos_t                             qos;
	bool                              tcp_ack_suppress;
	wlan_tcp_session_t                tcp_session[MAX_TCP_SESSION];
#ifdef CONFIG_WCN_EXTENSION	
	struct wlan_cmd_hidden_ssid       hssid;
#endif
	bool                              flow_ctrl_enable;
	bool                              flow_ctrl_set;
}wlan_vif_t;

typedef struct
{
	struct wiphy       *wiphy;
	struct device      *dev;
	wlan_thread_t       wlan_core;
	wlan_thread_t       wlan_trans;
	hw_info_t           hw;
	wlan_cmd_t          cmd;
	drv_sync_t          sync;	
	wlan_vif_t          netif[2];
	rxfifo_t            rxfifo;
}wlan_info_t;



extern void core_down(void);
extern void core_up(void);
extern void trans_down(void );
extern void trans_up(void );
extern void up_wlan_rx_trans(void );
extern int wlan_module_init(struct device *dev);
extern int wlan_module_exit(struct device *dev);
extern int hex_dump(unsigned char  *name, unsigned short nLen, unsigned char *pData,  unsigned short len);
extern void init_register_frame_param(wlan_vif_t *vif );
extern void init_send_deauth_work(wlan_vif_t *vif);
extern wlan_vif_t *ndev_to_vif(struct net_device *ndev);
extern wlan_vif_t *id_to_vif(unsigned char id);
extern int mac_addr_cfg(wlan_vif_t *vif, unsigned char vif_id);
extern int wlan_vif_init(wlan_vif_t  *vif, int type, const char *name, void *ops);
extern int wlan_wiphy_new(wlan_info_t *wlan);
extern int wlan_vif_free(wlan_vif_t *vif);
extern int wlan_wiphy_free(wlan_info_t *wlan);
extern char * get_cmd_name(int id);
extern unsigned int g_dbg;
extern wlan_info_t g_wlan;
extern msg_q_t *wlan_q_match_ack(wlan_vif_t *vif, unsigned char *frame,
			      unsigned int len);
extern int wlan_tcpack_tx(wlan_vif_t *vif, int *done);
extern int wlan_tcpack_buf_malloc(wlan_vif_t *vif);
extern int wlan_tcpack_buf_free(wlan_vif_t *vif);
extern int wlan_rx_buf_decode(unsigned char *buf, unsigned int max_len);
extern int wlan_tx_buf_decode(unsigned char *buf, unsigned int max_len);
extern void seq_point(unsigned char *frame, unsigned int len);
extern void ack_timeout_point(unsigned char *frame, unsigned int len);
extern void tcp_session_cfg(int cmd, int value);
extern void wlan_rx_malformed_handler(void);
#endif
