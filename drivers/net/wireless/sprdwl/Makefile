# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_SPRDWL_SC2331) += sprdwl.o
sprdwl-y := wlan_core.o wlan_fifo.o wlan_msg_q.o wlan_cmd.o wlan_cfg80211.o wlan_tcp.o wlan_qos.o
ccflags-y += -I$(src) -I$(srctree)/drivers/misc/sprd-marlin -Wno-unused-function -Wno-unused-variable -Wno-format
