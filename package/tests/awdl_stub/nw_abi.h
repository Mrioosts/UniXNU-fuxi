/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Minimal offline mirror of Ath12kWifi@aa9a1b0 include/nw_abi.h for host ASan/UBSan tests
 * of WifiAwdlCore.h and WifiLink.h without requiring a fetched Ath12kWifi feed checkout. */
#ifndef NW_ABI_H
#define NW_ABI_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { NW_PHY_NONE = 0, NW_PHY_11A = 1, NW_PHY_11B = 2, NW_PHY_11G = 3, NW_PHY_11N = 4, NW_PHY_11AC = 5, NW_PHY_11AX = 6, NW_PHY_11BE = 7 };
enum { NW_BW_UNKNOWN = 0, NW_BW_20 = 1, NW_BW_40 = 2, NW_BW_80 = 3, NW_BW_160 = 4, NW_BW_320 = 5 };

#define NW_WIFI_AWDL_MAX_PEERS 16

struct nw_wifi_awdl_peer_info {
  uint8_t mac[6];
  int8_t rssi_dbm;
  uint8_t version;
  uint8_t devclass;
  uint8_t pad;
  uint16_t aw_seq;
  uint32_t last_freq_mhz;
  uint32_t age_ms;
  uint32_t metric;
};

struct nw_wifi_awdl_status {
  uint8_t enabled;
  uint8_t sync_enabled;
  uint8_t is_master;
  uint8_t ch6_active;
  uint32_t oper_mode;
  uint32_t current_freq_mhz;
  uint8_t self_mac[6];
  uint8_t master_mac[6];
  uint8_t sync_mac[6];
  uint8_t peer_count;
  uint8_t escalated;
  uint16_t dist_to_master;
  uint32_t self_metric;
  uint32_t master_metric;
  uint32_t master_counter;
  uint32_t tx_psf, tx_mif, rx_psf, rx_mif;
  uint32_t tx_data, rx_data, rx_dropped;
  uint8_t chanseq[16];
  struct nw_wifi_awdl_peer_info peers[NW_WIFI_AWDL_MAX_PEERS];
};

struct nw_wifi_awdl_action_meta {
  uint8_t src_mac[6];
  uint8_t dst_mac[6];
  uint8_t bssid[6];
  int8_t rssi_dbm;
  uint8_t subtype;
  uint32_t freq_mhz;
  uint64_t rx_ts_us;
};

struct nw_awdl_dp_stats {
  uint32_t dp_mode;
  uint32_t vdev_active;
  uint32_t vdev_freq_mhz;
  uint32_t vdev_bw_mhz;
  uint32_t peers;
  uint64_t tcl_tx_ok;
  uint64_t tcl_tx_err;
  uint64_t tcl_compl_ok;
  uint64_t tcl_compl_fail;
  uint32_t last_pkt_type;
  uint32_t last_mcs;
  uint32_t last_sgi;
  uint32_t ba_req_rx;
  uint32_t ba_resp_tx;
  uint32_t ba_req_tx;
  uint32_t ba_resp_rx;
};
void nw_awdl_set_dp_mode(uint32_t mode);
uint32_t nw_awdl_get_dp_mode(void);
void nw_awdl_get_dp_stats(struct nw_awdl_dp_stats *out);

#ifdef __cplusplus
}
#endif
#endif /* NW_ABI_H */
