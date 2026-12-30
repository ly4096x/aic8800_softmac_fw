// SPDX-License-Identifier: GPL-2.0
/*
 * aic_smac.c: mac80211 (SoftMAC) on top of the vendor AIC8800 driver's bus,
 * command and initialisation layers.
 *
 * The vendor driver (aic8800_fdrv, a cfg80211 FullMAC driver derived from the
 * CEVA RW-WLAN reference) is built with CONFIG_AIC_SMAC: it then registers
 * this mac80211 device instead of its own wiphy and network interfaces, and
 * hands us every received packet, every TX confirmation and every firmware
 * indication (see driver/patches/0001-smac-hooks.patch).
 *
 * The firmware is ours (fw/, in Rust). Its RX side sends every
 * frame up as a raw 802.11 MPDU, its TX path takes complete frames from us,
 * and it has messages of its own (fw/abi.h) for what the vendor's set has
 * none for. We recognise it by the info block it writes at start and patch
 * nothing; another firmware is refused.
 *
 * So mac80211 does MLME, software crypto (the chip has no GCMP engine and the
 * firmware no BIP-GMAC), duplicate detection, defragmentation and reordering;
 * the chip does channel access, ACKs, retries, beacons timing and RF.
 *
 * Scope: one interface, a station or (smac_ap=1) an access point.
 */
#include <linux/crc32.h>
#include <linux/etherdevice.h>
#include <linux/mmc/card.h>
#include <linux/mmc/core.h>
#include <linux/mmc/host.h>
#include <linux/mmc/sdio_func.h>
#include <linux/module.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "rwnx_defs.h"
#include "rwnx_msg_tx.h"
#include "rwnx_tx.h"
#include "rwnx_rx.h"
#include "aicwf_rx_prealloc.h"
#include "aicwf_sdio.h"
#include "aicwf_txrxif.h"
#include "aic_bsp_export.h"
#include "rwnx_platform.h"
#include "sdio_host.h"
#include "lmac_msg.h"
#include "reg_access.h"
#include "aicfw_abi.h"		/* fw/abi.h: the interface of our firmware */

/* Fixed rate for data frames that need no TX status: 0 leaves every frame on
 * the firmware's basic-rate table and asks a confirmation for each. Otherwise
 * the value is the firmware's rate word: format << 11 | MCS (format 0 non-HT
 * with MCS = legacy rate index, 2 HT, 4 VHT, 5 HE-SU). */
static unsigned int aic_smac_txrate;
module_param_named(smac_txrate, aic_smac_txrate, uint, 0644);
MODULE_PARM_DESC(smac_txrate, "SoftMAC: fixed rate word for data frames (0: basic rates, every frame confirmed)");

static bool aic_smac_rx_ampdu = true;
module_param_named(smac_rx_ampdu, aic_smac_rx_ampdu, bool, 0644);
MODULE_PARM_DESC(smac_rx_ampdu, "SoftMAC: accept the peer's Block Ack sessions (aggregated receive)");

static bool aic_smac_datapath = true;
module_param_named(smac_datapath, aic_smac_datapath, bool, 0644);
MODULE_PARM_DESC(smac_datapath, "SoftMAC: data frames on the firmware's data path (its rate control)");

static bool aic_smac_tx_ampdu = true;
module_param_named(smac_tx_ampdu, aic_smac_tx_ampdu, bool, 0644);
MODULE_PARM_DESC(smac_tx_ampdu, "SoftMAC: start Block Ack sessions for transmitted data (needs smac_datapath)");

/* Frames of an access category that wait in the bus layer: from tx_high on
 * mac80211 keeps them, until tx_low are left. The bus thread hands the
 * firmware up to 32 at a time, and about 9 a millisecond at the uplink's
 * best; what it has left at tx_low has to last until mac80211 has made the
 * next ones ready. 0: no limit but the bus layer's own, 8192 a TID.
 * On the board 64 was as fast as 128, both faster than no limit, and a ping
 * beside the uplink waited least. */
static unsigned int aic_smac_tx_high = 64;
module_param_named(smac_tx_high, aic_smac_tx_high, uint, 0644);
MODULE_PARM_DESC(smac_tx_high, "SoftMAC: stop an access category at this many frames in the bus layer (default 64, 0: never)");

static unsigned int aic_smac_tx_low = 32;
module_param_named(smac_tx_low, aic_smac_tx_low, uint, 0644);
MODULE_PARM_DESC(smac_tx_low, "SoftMAC: and let it go on when this many are left (default 32)");

static bool aic_smac_debug;
module_param_named(smac_debug, aic_smac_debug, bool, 0644);
MODULE_PARM_DESC(smac_debug, "SoftMAC: log firmware indications and frame traffic");

static int aic_smac_rx_trace;
module_param_named(smac_rx_trace, aic_smac_rx_trace, int, 0644);
MODULE_PARM_DESC(smac_rx_trace, "SoftMAC: log this many received data frames (counts down)");

#define smac_dbg(fmt, ...) \
	do { if (aic_smac_debug) pr_info("aic_smac: " fmt, ##__VA_ARGS__); } while (0)

/* The host keeps 64 slots for frames awaiting a confirmation, without any
 * check (sdio_host.c): stay well below. */
#define SMAC_MAX_PENDING	40
#define SMAC_WAKE_PENDING	16
/* a confirmation not seen after this long is not coming (the bus layer
 * dropped the frame, or the firmware did) */
#define SMAC_CFM_TIMEOUT	(2 * HZ)

/* kept in the tx info of a frame awaiting its confirmation */
struct smac_tx_cb {
	unsigned long stamp;		/* jiffies when queued */
	u32 slot;			/* its slot in the host's confirmation table */
	u32 idx;			/* the index put in hostid */
};

static inline struct smac_tx_cb *smac_tx_cb(struct sk_buff *skb)
{
	BUILD_BUG_ON(sizeof(struct smac_tx_cb) > sizeof_field(struct ieee80211_tx_info, rate_driver_data));
	return (struct smac_tx_cb *)IEEE80211_SKB_CB(skb)->rate_driver_data;
}

/* what goes around an IP packet at most: QoS header 26, LLC/SNAP 8, and
 * software encryption's 8-byte header and 16-byte MIC (GCMP, CCMP-256) */
#define SMAC_FRAME_OVERHEAD		(26 + 8 + 24)
/* The longest 802.11 frame (without FCS) the firmware takes: one with an IP
 * packet of 1500 bytes. A firmware before interface version 8 takes less:
 * the chip's SDIO controller, as the boot ROM leaves it, drops a host packet
 * of more than 1544 bytes (4-byte bus header + 28-byte hostdesc + frame),
 * and that firmware left it so. */
#define SMAC_MAX_FRAME_LEN		AICFW_FRAME_MAX
#define SMAC_MAX_FRAME_LEN_BEFORE_8	1512

/* 0: what the firmware takes. Another length, at load time, for experiments
 * (that is how the limit's source was found): frames up to it are
 * handed to the firmware, and the interface's MTU follows. */
static unsigned int aic_smac_max_frame;
module_param_named(smac_max_frame, aic_smac_max_frame, uint, 0444);
MODULE_PARM_DESC(smac_max_frame, "SoftMAC: longest 802.11 frame handed to the firmware (default 0: what the firmware takes, 1558, or 1512 before its interface version 8)");

/* where the 802.11 frame starts in a received data packet: hw_rxhdr + 4 */
#define SMAC_RX_FRAME_OFFSET	(sizeof(struct hw_rxhdr) + 4)
/* the hardware status word of a received frame (last word of hw_vect) */
#define SMAC_RX_STATUS_OFFSET	36
#define SMAC_RX_STATUS_DECR	0x0000007c	/* 0: not protected; 0x7c: no key */
#define SMAC_RX_STATUS_DECR_CCMP	0x0000000c	/* CCMP-128 */
#define SMAC_RX_STATUS_PHY_ERR	BIT(7)
#define SMAC_RX_STATUS_FCS_ERR	BIT(8)
#define SMAC_RX_STATUS_SUCCESS	BIT(13)

/* the association ids whose frames the firmware can announce (fw/src/beacon.rs) */
#define SMAC_AP_AIDS		256

/* Keys the chip has, each with its generations: a pairwise one for each of the firmware's
 * stations, and the group's. */
#define SMAC_KEY_STATIONS	32
#define SMAC_KEY_GROUP		SMAC_KEY_STATIONS
#define SMAC_KEY_SLOTS		(SMAC_KEY_STATIONS + 1)

struct aic_smac {
	struct rwnx_hw *rwnx_hw;
	struct ieee80211_hw *hw;
	struct ieee80211_vif *vif;	/* the one interface, or NULL */
	/* The bus layer reaches rwnx_hw through the interface of every frame
	 * it is given; this stands in for the FullMAC interface. */
	struct rwnx_vif txvif;

	u8 vif_idx;			/* firmware interface index, 0xff: none */
	u8 chan_idx;			/* firmware channel context, 0xff: none */
	bool fw_started;		/* MM_START_REQ done */
	bool fw_ours;			/* the chip runs our firmware (fw/): fw is valid */
	struct aicfw_info fw;		/* what it told us about itself */
	u32 fwlog_pos;			/* how far its log has been printed */
	bool running;			/* between start() and stop() */
	bool registered;		/* with mac80211 */

	spinlock_t lock;		/* pending, queues_stopped, tx_full */
	struct sk_buff_head pending;	/* mac80211's frames awaiting a confirmation */
	wait_queue_head_t flushed;	/* woken when pending runs empty */
	bool queues_stopped;
	unsigned long tx_full;		/* bit per access category (mac80211's number): stopped, the bus
					 * layer has enough of it (smac_tx_full(), aic_smac_tx_room()) */
	unsigned long tx_stops;		/* how often */
	struct work_struct tx_wake;	/* lets them go on */
	spinlock_t turns;		/* one takes frames from mac80211 at a time: smac_tx_turns() */
	struct delayed_work health;	/* notices a firmware that has stopped, starts the chip anew */
	bool reviving;			/* the chip is being started anew, or that failed and is tried again */
	unsigned int filter_flags;	/* mac80211's, as last asked for */
	bool chip_decrypts;		/* it has a key: smac_set_key() */
	unsigned int revive_failures;	/* in a row */
	unsigned long revived_at;	/* jiffies: the last time */
	unsigned int revivals, revivals_close;	/* in all; in a row with little time between them */
	struct delayed_work sweep;	/* gives up on confirmations that never come */

	/* does hwvect.len include the FCS? decided on the first frames */
	int fcs_votes_yes, fcs_votes_no;
	int fcs_included;		/* -1 undecided, 0, 1 */

	unsigned long rx_frames, rx_dropped, rx_unsuccessful, tx_frames, tx_acked, tx_noack, tx_too_long;
	unsigned long tx_no_key;	/* fast path frames whose key had left the chip */
	/* flush(): calls, those that found frames waiting, those that gave up
	 * waiting, and the time spent waiting (ms) */
	unsigned long flushes, flushes_waited, flushes_timed_out, flush_wait_ms;
	unsigned long rx_phy_err, rx_fcs_err, rx_short, rx_decrypted, rx_stale_key;
	/* received frames on their way to mac80211: smac_poll() */
	struct sk_buff_head rxq;
	struct net_device *napi_dev;
	struct napi_struct napi;
	struct mutex rx_lock;		/* the bus thread is in aic_smac_rx_done() */
	unsigned long rx_polls, rx_waits;
	/* smac_rx_rates: what of a downlink arrives */
	struct smac_rx_seen {
		u16 last;		/* the highest sequence number of TID 0 */
		bool any;
		u32 fresh, missing, filled, twice, fcs;
		u32 frames[3][12], retried[3][12];	/* by width (20, 40, 80), HE MCS */
	} rx_seen;
	bool scanning, ps_on;		/* smac_ps_update() */
	/* an access point's: on the air; for whom mac80211 has frames, by AID, and
	 * what of that the firmware knows (smac_tim_work()) */
	bool ap_on;
	DECLARE_BITMAP(tim_wanted, SMAC_AP_AIDS);
	DECLARE_BITMAP(tim_told, SMAC_AP_AIDS);
	struct work_struct tim_work;
	u16 key_generation[SMAC_KEY_SLOTS];	/* smac_key_remove() */
	u32 key_epoch[SMAC_KEY_SLOTS];	/* one more with each key that is gone, for smac_poll() */
	unsigned long chip_keys;	/* bit per firmware station: the chip has had a key of it */
};

static inline struct aic_smac *hw_to_smac(struct ieee80211_hw *hw)
{
	struct rwnx_hw *rwnx_hw = hw->priv;

	return rwnx_hw->smac;
}

/* The longest frame for the firmware that runs; for the newest one while it
 * is not known which runs (s NULL: at registration). */
static unsigned int smac_max_frame(const struct aic_smac *s)
{
	if (aic_smac_max_frame)
		return aic_smac_max_frame;
	if (s && s->fw_ours && s->fw.abi < 8)
		return SMAC_MAX_FRAME_LEN_BEFORE_8;
	return SMAC_MAX_FRAME_LEN;
}

static unsigned int smac_max_mtu(const struct aic_smac *s)
{
	return smac_max_frame(s) - SMAC_FRAME_OVERHEAD;
}

static void smac_tx_done(struct aic_smac *s, struct sk_buff *skb, bool acked);
static void smac_rx_stop(struct aic_smac *s);
static int smac_set_bss_info(struct aic_smac *s, const u8 *bssid);
static void smac_key_epoch(struct aic_smac *s);
static int smac_replay(struct aic_smac *s, struct ieee80211_vif *vif);

/* ------------------------------------------------------------------------
 * Our firmware: its info block, its protocol, its log
 */

static int smac_mem_read(struct rwnx_hw *rwnx_hw, u32 addr, u32 *val)
{
	struct dbg_mem_read_cfm cfm = { 0 };
	int ret = rwnx_send_dbg_mem_read_req(rwnx_hw, addr, &cfm);

	if (ret)
		return ret;
	*val = cfm.memdata;
	return 0;
}

/*
 * A request of our firmware's own protocol (fw/abi.h): a message to its
 * task, answered by a confirm with the next id that carries one word, which
 * comes back in *result.
 */
static int smac_fw_req(struct aic_smac *s, enum aicfw_msg id, const void *req, u16 len, u32 *result)
{
	struct aicfw_cfm cfm = { 0 };
	int err;

	if (!s->fw_ours)
		return -ENODEV;
	err = aic_smac_send_msg(s->rwnx_hw, id, AICFW_TASK, req, len, 1, id + 1, &cfm);
	if (err)
		return err;
	if (result)
		*result = cfm.result;
	return 0;
}

/*
 * Is the chip running our firmware (fw/)? It says so in an info block at a
 * fixed address, which any firmware lets us read. This driver changes
 * nothing in the firmware: a vendor image, which behaves as a FullMAC one,
 * is refused here.
 */
static int smac_fw_identify(struct aic_smac *s)
{
	u32 *w = (u32 *)&s->fw;
	int i, err;

	BUILD_BUG_ON(sizeof(s->fw) != 4 * AICFW_INFO_WORDS);
	s->fw_ours = false;
	for (i = 0; i < AICFW_INFO_WORDS; i++) {
		err = smac_mem_read(s->rwnx_hw, AICFW_INFO_ADDR + 4 * i, &w[i]);
		if (err)
			return err;
	}
	if (s->fw.magic != AICFW_MAGIC) {
		pr_err("aic_smac: the chip is not running our firmware (info block starts with 0x%08x): load the image built by fw/build.sh\n",
		       s->fw.magic);
		return -ENODEV;
	}
	if (s->fw.abi < AICFW_ABI_OLDEST || s->fw.abi > AICFW_ABI) {
		pr_err("aic_smac: firmware interface version %u, this driver drives %u to %u\n",
		       s->fw.abi, AICFW_ABI_OLDEST, AICFW_ABI);
		return -ENODEV;
	}
	if (s->fw.task != AICFW_TASK) {
		pr_err("aic_smac: the firmware takes its messages as task %u, this driver sends them to %u\n",
		       s->fw.task, AICFW_TASK);
		return -ENODEV;
	}
	s->fw_ours = true;
	pr_info("aic_smac: our firmware, interface %u (chip id 0x%08x, log 0x%08x)\n",
		s->fw.abi, s->fw.chip_id, s->fw.log);
	return 0;
}

/*
 * The firmware's log (fw/src/log.rs): lines of text in a ring. Prints, as
 * "aic_smac: fw: ...", what it has written since the last time.
 */
static void smac_fw_log_print(struct aic_smac *s)
{
	struct aicfw_log_read_req req;
	struct aicfw_log_read_cfm *cfm;
	char line[120];
	u32 i;
	int n = 0;

	if (!s->fw_ours)
		return;
	cfm = kzalloc(sizeof(*cfm), GFP_KERNEL);
	if (!cfm)
		return;
	for (;;) {
		req.pos = s->fwlog_pos;
		if (aic_smac_send_msg(s->rwnx_hw, AICFW_LOG_READ_REQ, AICFW_TASK, &req, sizeof(req),
				      1, AICFW_LOG_READ_CFM, cfm))
			break;
		if (cfm->pos != req.pos)
			pr_info("aic_smac: fw: (%u bytes of log lost)\n", cfm->pos - req.pos);
		if (!cfm->len || cfm->len > AICFW_LOG_CHUNK)
			break;
		for (i = 0; i < cfm->len; i++) {
			char c = cfm->text[i];

			if (c == '\n' || n == sizeof(line) - 1) {
				line[n] = 0;
				pr_info("aic_smac: fw: %s\n", line);
				n = 0;
			}
			if (c != '\n')
				line[n++] = c >= 0x20 && c < 0x7f ? c : '?';
		}
		s->fwlog_pos = cfm->pos + cfm->len;
	}
	if (n) {
		line[n] = 0;
		pr_info("aic_smac: fw: %s\n", line);
	}
	kfree(cfm);
}

/* The one device, for the smac_fwlog parameter: set while registered. */
static DEFINE_MUTEX(smac_the_lock);
static struct aic_smac *smac_the;

static int smac_fwlog_set(const char *val, const struct kernel_param *kp)
{
	mutex_lock(&smac_the_lock);
	if (smac_the && smac_the->fw_ours)
		smac_fw_log_print(smac_the);
	else
		pr_info("aic_smac: no device with our firmware to read a log from (bring the interface up once)\n");
	mutex_unlock(&smac_the_lock);
	return 0;
}

static const struct kernel_param_ops smac_fwlog_ops = { .set = smac_fwlog_set };
module_param_cb(smac_fwlog, &smac_fwlog_ops, NULL, 0200);
MODULE_PARM_DESC(smac_fwlog, "SoftMAC: write anything to print what our firmware has logged since the last time");

/*
 * The downlink since the last time: with what the access point sends to us, and what
 * of it arrives the first time. A sequence number that is passed over is missing until
 * it comes after all; what the access point never got rid of stays missing. Best
 * effort traffic (TID 0) only, HE only; the numbers are taken in the bus thread
 * without a lock.
 */
static int smac_rx_rates_set(const char *val, const struct kernel_param *kp)
{
	static const char * const width[3] = { "20", "40", "80" };
	struct smac_rx_seen *r;
	struct aic_smac *s;
	int w, i;

	mutex_lock(&smac_the_lock);
	s = smac_the;
	if (s) {
		r = &s->rx_seen;
		pr_info("aic_smac: rx rates: new %u, passed over %u, came after all %u, twice %u, FCS errors %u\n",
			r->fresh, r->missing, r->filled, r->twice, r->fcs);
		for (w = 0; w < 3; w++)
			for (i = 0; i < 12; i++)
				if (r->frames[w][i])
					pr_info("aic_smac: rx rates: %s MHz MCS %d: %u frames, %u of them sent again\n",
						width[w], i, r->frames[w][i], r->retried[w][i]);
		memset(r, 0, sizeof(*r));
	}
	mutex_unlock(&smac_the_lock);
	return 0;
}

static const struct kernel_param_ops smac_rx_rates_ops = { .set = smac_rx_rates_set };
module_param_cb(smac_rx_rates, &smac_rx_rates_ops, NULL, 0200);
MODULE_PARM_DESC(smac_rx_rates, "SoftMAC: write anything to print the rates of what was received since the last time, and what did not arrive the first time");

/* The driver's own counters, to the kernel log on request. */
static int smac_stats_set(const char *val, const struct kernel_param *kp)
{
	struct aic_smac *s;

	mutex_lock(&smac_the_lock);
	s = smac_the;
	if (s)
		pr_info("aic_smac: stats: rx %lu (dropped %lu, not successful %lu, decrypted by the chip %lu, and under a key that was gone %lu; in %lu polls, the bus waited %lu times); tx %lu (acked %lu, not %lu, too long %lu, without the key they were made for %lu, waiting %u; %u in the bus layer, stopped %lu times for that, now 0x%lx); flush %lu (waited %lu, timed out %lu, %lu ms)\n",
			s->rx_frames, s->rx_dropped, s->rx_unsuccessful, s->rx_decrypted, s->rx_stale_key, s->rx_polls, s->rx_waits, s->tx_frames, s->tx_acked, s->tx_noack,
			s->tx_too_long, s->tx_no_key, skb_queue_len(&s->pending),
			atomic_read(&s->rwnx_hw->sdiodev->tx_priv->tx_pktcnt), s->tx_stops, s->tx_full,
			s->flushes, s->flushes_waited,
			s->flushes_timed_out, s->flush_wait_ms);
	else
		pr_info("aic_smac: stats: no device\n");
	mutex_unlock(&smac_the_lock);
	return 0;
}

static const struct kernel_param_ops smac_stats_ops = { .set = smac_stats_set };
module_param_cb(smac_stats, &smac_stats_ops, NULL, 0200);
MODULE_PARM_DESC(smac_stats, "SoftMAC: write anything to print the driver's counters");

/*
 * Chip memory, read word by word through the firmware's debug task (the
 * message smac_fw_identify() uses): "<hex address> [words]" prints
 * "aic_smac: peek <address>: <up to four words>" lines. For comparing what
 * two firmware builds leave in the chip's RAM. The firmware reads whatever
 * address it is given: mapped ones only.
 */
static int smac_peek_set(const char *val, const struct kernel_param *kp)
{
	unsigned int addr, words = 1, i;
	char line[48];
	int n = 0, err = 0;
	u32 w;

	if (sscanf(val, "%x %u", &addr, &words) < 1 || !words || words > 256 || (addr & 3))
		return -EINVAL;
	mutex_lock(&smac_the_lock);
	if (!smac_the) {
		mutex_unlock(&smac_the_lock);
		return -ENODEV;
	}
	for (i = 0; i < words; i++) {
		err = smac_mem_read(smac_the->rwnx_hw, addr + 4 * i, &w);
		if (err)
			break;
		n += scnprintf(line + n, sizeof(line) - n, " %08x", w);
		if ((i & 3) == 3 || i == words - 1) {
			pr_info("aic_smac: peek %08x:%s\n", addr + 4 * (i & ~3u), line);
			n = 0;
		}
	}
	mutex_unlock(&smac_the_lock);
	return err;
}

static const struct kernel_param_ops smac_peek_ops = { .set = smac_peek_set };
module_param_cb(smac_peek, &smac_peek_ops, NULL, 0200);
MODULE_PARM_DESC(smac_peek, "SoftMAC: write \"<hex address> [words]\" to print words of the chip's memory");

/*
 * A word of the chip's memory, or a register, written by our firmware:
 * "<hex address> <hex value>". For experiments: nothing checks what is
 * written where, and it is gone when the chip is loaded again. (The
 * vendor's DBG_MEM_WRITE_REQ will not do: the running firmware confirms it
 * and writes nothing.)
 */
static int smac_poke_set(const char *val, const struct kernel_param *kp)
{
	struct aicfw_mem_write_req req;
	u32 back = 0;
	int err;

	if (sscanf(val, "%x %x", &req.addr, &req.value) != 2 || (req.addr & 3))
		return -EINVAL;
	mutex_lock(&smac_the_lock);
	if (!smac_the || !smac_the->fw_ours) {
		err = -ENODEV;
	} else if (smac_the->fw.abi < 7) {
		pr_info("aic_smac: this firmware (interface %u) has no message for a write\n",
			smac_the->fw.abi);
		err = -EOPNOTSUPP;
	} else {
		err = smac_fw_req(smac_the, AICFW_MEM_WRITE_REQ, &req, sizeof(req), &back);
		pr_info("aic_smac: poke %08x = %08x: %d, reads back %08x\n", req.addr, req.value, err, back);
	}
	mutex_unlock(&smac_the_lock);
	return err;
}

static const struct kernel_param_ops smac_poke_ops = { .set = smac_poke_set };
module_param_cb(smac_poke, &smac_poke_ops, NULL, 0200);
MODULE_PARM_DESC(smac_poke, "SoftMAC: write \"<hex address> <hex value>\" to set a word of the chip's memory (experiments)");

/*
 * A station's rate, pinned for a test: "<station index> <hex rate>" (the low
 * 14 bits of a rate word, fw/abi.h), or "<station index>" alone for the
 * firmware's rate control to choose again. The firmware refuses a rate the
 * station does not have.
 */
static int smac_fix_rate_set(const char *val, const struct kernel_param *kp)
{
	struct aicfw_rate_fix_req req = { .rate = AICFW_RATE_FREE };
	u32 refused = 0;
	int err;

	if (sscanf(val, "%u %x", &req.sta_idx, &req.rate) < 1)
		return -EINVAL;
	mutex_lock(&smac_the_lock);
	if (!smac_the || !smac_the->fw_ours) {
		err = -ENODEV;
	} else if (smac_the->fw.abi < 6) {
		pr_info("aic_smac: this firmware (interface %u) has no message for a fixed rate\n",
			smac_the->fw.abi);
		err = -EOPNOTSUPP;
	} else {
		err = smac_fw_req(smac_the, AICFW_RATE_FIX_REQ, &req, sizeof(req), &refused);
		if (!err && refused)
			err = -EINVAL;
		pr_info("aic_smac: fixed rate: station %u, rate 0x%x: %d\n", req.sta_idx, req.rate, err);
	}
	mutex_unlock(&smac_the_lock);
	return err;
}

static const struct kernel_param_ops smac_fix_rate_ops = { .set = smac_fix_rate_set };
module_param_cb(smac_fix_rate, &smac_fix_rate_ops, NULL, 0200);
MODULE_PARM_DESC(smac_fix_rate, "SoftMAC: write \"<station> <hex rate>\" to send every data frame at one rate, \"<station>\" to let the firmware choose again");

/* ------------------------------------------------------------------------
 * Channel
 */

static void smac_chandef_to_fw(const struct cfg80211_chan_def *chandef, struct mac_chan_op *op)
{
	memset(op, 0, sizeof(*op));
	op->band = chandef->chan->band == NL80211_BAND_5GHZ ? PHY_BAND_5G : PHY_BAND_2G4;
	switch (chandef->width) {
	case NL80211_CHAN_WIDTH_40:
		op->type = PHY_CHNL_BW_40;
		break;
	case NL80211_CHAN_WIDTH_80:
		op->type = PHY_CHNL_BW_80;
		break;
	default:
		op->type = PHY_CHNL_BW_20;
		break;
	}
	op->prim20_freq = chandef->chan->center_freq;
	op->center1_freq = chandef->center_freq1;
	op->center2_freq = chandef->center_freq2;
	op->tx_power = chandef->chan->max_power;
}

/* Create the firmware channel context for the interface and link the two:
 * a request of our firmware's protocol (the vendor's message set has nothing
 * for it). */
static int smac_chan_create(struct aic_smac *s, const struct cfg80211_chan_def *chandef)
{
	struct aicfw_chan_ctxt_create_req req = { .vif_idx = s->vif_idx };
	struct mac_chan_op op;
	u32 idx;
	int err;

	BUILD_BUG_ON(sizeof(op) != sizeof(req.chan));
	smac_chandef_to_fw(chandef, &op);
	memcpy(req.chan, &op, sizeof(op));
	err = smac_fw_req(s, AICFW_CHAN_CTXT_CREATE_REQ, &req, sizeof(req), &idx);
	if (err)
		return err;
	if (idx > 0xff) {
		pr_err("aic_smac: the firmware made no channel context: 0x%08x\n", idx);
		return -EIO;
	}
	s->chan_idx = idx;
	pr_info("aic_smac: channel context %u on %u MHz linked to interface %u\n",
		s->chan_idx, op.prim20_freq, s->vif_idx);
	return 0;
}

struct smac_chan_ctxt_update_req {
	u8 chan_index;
	u8 pad;
	struct mac_chan_op chan;	/* at offset 2, as the firmware reads it */
} __packed;

static int smac_chan_update(struct aic_smac *s, const struct cfg80211_chan_def *chandef)
{
	struct smac_chan_ctxt_update_req req = { .chan_index = s->chan_idx };

	smac_chandef_to_fw(chandef, &req.chan);
	smac_dbg("channel -> %u MHz (width %d)\n", req.chan.prim20_freq, req.chan.type);
	return aic_smac_send_msg(s->rwnx_hw, MM_CHAN_CTXT_UPDATE_REQ, TASK_MM, &req, sizeof(req),
				 1, MM_CHAN_CTXT_UPDATE_CFM, NULL);
}

/* ------------------------------------------------------------------------
 * A firmware that has stopped
 *
 * It is noticed by a command that gets no answer: the vendor's command layer
 * then marks itself as crashed and refuses every further one. Without anything
 * to send nobody would notice, so while the interface is up smac_health() reads
 * a word of the chip every second. (Whether frames still arrive is not
 * asked: they may when messages are not answered any more.) The word is the
 * first of the info block, which says so when the firmware has had a fault:
 * after one it still answers messages, for its log, and does nothing else.
 *
 * Then the chip is started anew under mac80211's feet: the bus layer is taken
 * down as when the module goes, the card's power is cut and comes back
 * (mmc_hw_reset()), aic8800_bsp loads the firmware as at the module's start,
 * and the first commands are the vendor init's. What mac80211 had set up in the
 * firmware it sets up again (ieee80211_restart_hw()); keys and packet numbers
 * were never the chip's.
 *
 * That is for an association. Without one mac80211 must not restart: it
 * aborts a scan that is under way, and wpa_supplicant (2.12) takes
 * an aborted scan of its own for no reason to do anything, another scan
 * included. It was seen to sit there for good, not associated, beside a chip
 * that worked. Looking for a scan first is not enough: one that was asked for
 * while the chip was started waits for the wiphy's mutex, and gets it before
 * mac80211's restart does (that was seen, too). What there is without an
 * association is little, and smac_replay() puts it back without letting go of
 * the mutex.
 */
static unsigned int aic_smac_health_ms = 1000;
module_param_named(smac_health_ms, aic_smac_health_ms, uint, 0644);
MODULE_PARM_DESC(smac_health_ms, "SoftMAC: how often to look whether the firmware still runs, ms (default 1000, 0: never)");

/* Longest wait between two attempts, and how long the firmware has to run
 * for the next failure to count as a new one. */
#define SMAC_REVIVE_WAIT_MAX	(30 * HZ)
#define SMAC_REVIVE_SETTLED	(60 * HZ)

/* the vendor's initialisation, in pieces (rwnx_main.c, rwnx_mod_params.c) */
int rwnx_ic_system_init(struct rwnx_hw *rwnx_hw);
int rwnx_ic_rf_init(struct rwnx_hw *rwnx_hw);
extern char default_ccode[4];

static bool smac_fw_dead(struct aic_smac *s)
{
	return s->rwnx_hw->cmd_mgr->state != RWNX_CMD_MGR_STATE_INITED;
}

static void smac_health_arm(struct aic_smac *s, unsigned long wait)
{
	unsigned int ms = READ_ONCE(aic_smac_health_ms);

	if (!wait && !ms)
		return;
	mod_delayed_work(system_unbound_wq, &s->health, wait ?: msecs_to_jiffies(ms));
}

/* The commands of rwnx_cfg80211_init(), in its order. */
static int smac_chip_commands(struct rwnx_hw *rwnx_hw)
{
	struct mm_set_stack_start_cfm start = { 0 };
	int err;

	err = rwnx_ic_system_init(rwnx_hw);
	if (!err)
		err = rwnx_send_set_stack_start_req(rwnx_hw, 1, 0, CO_BIT(5), 0, &start);
	if (!err)
		err = rwnx_ic_rf_init(rwnx_hw);
	if (!err)
		err = rwnx_send_reset(rwnx_hw);
	if (!err)
		err = rwnx_send_version_req(rwnx_hw, &rwnx_hw->version_cfm);
	if (!err)
		err = rwnx_send_me_config_req(rwnx_hw);
	if (!err)
		err = rwnx_send_me_chan_config_req(rwnx_hw, default_ccode);
	return err;
}

/* The chip without power for a moment, then with its firmware loaded again,
 * and the bus layer around it as new. */
static int smac_chip_restart(struct rwnx_hw *rwnx_hw)
{
	struct aic_sdio_dev *sdiodev = rwnx_hw->sdiodev;
	struct aicwf_bus *bus_if = sdiodev->bus_if;
	struct rwnx_cmd_mgr *cmds = &sdiodev->cmd_mgr;
	struct sdio_func *func = sdiodev->func;
	int err;

	/* while this is set the bus layer's end is the end of the mac80211
	 * device, too (aicwf_bus_deinit()) */
	g_rwnx_plat->enabled = false;
	if (sdiodev->tx_priv)
		aicwf_sdio_release(sdiodev);
	sdiodev->tx_priv = NULL;
	sdiodev->rx_priv = NULL;
	if (cmds->cmd_wq)
		rwnx_cmd_mgr_deinit(cmds);
	rwnx_cmd_mgr_init(cmds);
	cmds->state = RWNX_CMD_MGR_STATE_CRASHED;	/* until there is a chip again */
	aicwf_sdio_func_deinit(sdiodev);
	atomic_set(&aic_rx_buff_list.rxbuff_list_len, 0);	/* freed, and still counted */

	/* aic8800_bsp holds the card's second function; with that given back
	 * we are the only one there, and the reset is done at once, in place */
	aicbsp_set_subsys(AIC_WIFI, AIC_PWR_OFF);
	if (atomic_read(&func->card->sdio_funcs_probed) > 1) {
		pr_err("aic_smac: the chip cannot be started anew: somebody else (Bluetooth?) has it, too\n");
		err = -EBUSY;
		aicbsp_set_subsys(AIC_WIFI, AIC_PWR_ON);
		goto out;
	}
	sdio_claim_host(func);
	err = mmc_hw_reset(func->card);
	sdio_release_host(func);
	if (err) {
		pr_err("aic_smac: no answer from the chip after its power was cut: %d\n", err);
		goto out;
	}
	if (aicbsp_set_subsys(AIC_WIFI, AIC_PWR_ON) < 0) {
		pr_err("aic_smac: aic8800_bsp did not get the firmware into the chip\n");
		err = -EIO;
		goto out;
	}
	dev_set_drvdata(&func->dev, bus_if);	/* aic8800_bsp had its own there */
	func->card->host->caps |= MMC_CAP_NONREMOVABLE;
	err = aicwf_sdiov3_func_init(sdiodev);
	if (err)
		goto out;
	if (!aicwf_sdio_bus_init(sdiodev)) {
		sdiodev->tx_priv = NULL;	/* it has released them itself */
		sdiodev->rx_priv = NULL;
		err = -EIO;
		goto out;
	}
	cmds->state = RWNX_CMD_MGR_STATE_INITED;
	err = smac_chip_commands(rwnx_hw);
	if (err) {
		pr_err("aic_smac: the firmware was loaded again and does not answer: %d\n", err);
		cmds->state = RWNX_CMD_MGR_STATE_CRASHED;
	}
out:
	dev_set_drvdata(&func->dev, bus_if);
	g_rwnx_plat->enabled = true;
	return err;
}

/* What the chip still had to confirm it never will. */
static void smac_tx_forget(struct aic_smac *s)
{
	struct rwnx_hw *rwnx_hw = s->rwnx_hw;
	struct sk_buff_head lost;
	struct sk_buff *skb;

	__skb_queue_head_init(&lost);
	spin_lock_bh(&rwnx_hw->tx_lock);
	spin_lock(&s->lock);
	memset(rwnx_hw->sdio_env.tx_host_id, 0, sizeof(rwnx_hw->sdio_env.tx_host_id));
	skb_queue_splice_init(&s->pending, &lost);
	s->queues_stopped = false;
	s->tx_full = 0;
	spin_unlock(&s->lock);
	spin_unlock_bh(&rwnx_hw->tx_lock);
	wake_up(&s->flushed);
	while ((skb = __skb_dequeue(&lost)))
		smac_tx_done(s, skb, false);
}

/* The chip and its firmware as after the module's start; whatever mac80211 had
 * there is gone. With the wiphy's mutex held: no operation of mac80211's runs. */
static int smac_revive(struct aic_smac *s)
{
	unsigned long start = jiffies;
	int err;

	lockdep_assert_wiphy(s->hw->wiphy);
	s->reviving = true;
	s->running = false;
	synchronize_net();			/* smac_tx() */
	smac_rx_stop(s);
	cancel_delayed_work_sync(&s->sweep);
	disable_work_sync(&s->tx_wake);
	mutex_lock(&smac_the_lock);		/* the module parameters' commands */
	err = smac_chip_restart(s->rwnx_hw);
	s->fw_started = false;
	s->fw_ours = false;
	s->fwlog_pos = 0;
	s->vif = NULL;
	s->vif_idx = 0xff;
	s->chan_idx = 0xff;
	smac_key_epoch(s);
	memset(s->key_generation, 0, sizeof(s->key_generation));
	s->chip_keys = 0;
	s->chip_decrypts = false;
	s->ps_on = false;
	mutex_unlock(&smac_the_lock);
	smac_tx_forget(s);
	enable_work(&s->tx_wake);
	if (err) {
		s->revive_failures++;
		pr_err("aic_smac: starting the chip anew failed (%d), %u times in a row\n",
		       err, s->revive_failures);
		return err;
	}
	s->reviving = false;
	s->revive_failures = 0;
	s->revivals++;
	pr_info("aic_smac: the chip is started anew (%u since the module was loaded), in %u ms\n",
		s->revivals, jiffies_to_msecs(jiffies - start));
	return 0;
}

static void smac_health(struct work_struct *work)
{
	struct aic_smac *s = container_of(work, struct aic_smac, health.work);
	struct ieee80211_vif *vif;
	unsigned long wait = 0;
	u32 word = AICFW_MAGIC;

	if (READ_ONCE(s->running) && !smac_fw_dead(s) &&
	    !smac_mem_read(s->rwnx_hw, AICFW_INFO_ADDR, &word) && word == AICFW_MAGIC) {
		smac_health_arm(s, 0);
		return;
	}
	if (word != AICFW_MAGIC) {
		pr_err("aic_smac: the firmware has had a fault (its info block says 0x%08x); its log:\n", word);
		mutex_lock(&smac_the_lock);
		smac_fw_log_print(s);
		mutex_unlock(&smac_the_lock);
		s->rwnx_hw->cmd_mgr->state = RWNX_CMD_MGR_STATE_CRASHED;
	}

	wiphy_lock(s->hw->wiphy);
	if (!s->running && !s->reviving)	/* stopped meanwhile: smac_start() looks */
		goto out;
	if (s->running)
		pr_err("aic_smac: the firmware does not answer any more\n");
	/* one that stops again and again gets longer and longer pauses */
	if (s->running && s->revivals && time_before(jiffies, s->revived_at + SMAC_REVIVE_SETTLED))
		s->revivals_close++;
	else if (s->running)
		s->revivals_close = 0;
	if (s->running && s->revivals_close > 1) {
		s->running = false;
		s->reviving = true;
		wait = min_t(unsigned long, HZ << min(s->revivals_close, 6U), SMAC_REVIVE_WAIT_MAX);
		pr_err("aic_smac: %u times with less than a minute between them: next attempt in %lu s\n",
		       s->revivals_close + 1, wait / HZ);
		goto out;
	}
	vif = s->vif;
	if (smac_revive(s)) {
		s->vif = vif;		/* for the next attempt */
		wait = min_t(unsigned long, HZ << min(s->revive_failures, 6U), SMAC_REVIVE_WAIT_MAX);
		goto out;
	}
	s->revived_at = jiffies;
	ieee80211_wake_queues(s->hw);
	if (vif && (vif->cfg.assoc || vif->bss_conf.enable_beacon)) {
		ieee80211_restart_hw(s->hw);
	} else if (smac_replay(s, vif)) {
		pr_err("aic_smac: the interface could not be set up in it again\n");
		s->rwnx_hw->cmd_mgr->state = RWNX_CMD_MGR_STATE_CRASHED;
		s->running = false;
		s->reviving = true;
		s->vif = vif;
		wait = HZ << min(++s->revive_failures, 4U);
	}
out:
	wiphy_unlock(s->hw->wiphy);
	if (wait)
		smac_health_arm(s, wait);
}

/* ------------------------------------------------------------------------
 * mac80211 operations
 */

static int smac_start(struct ieee80211_hw *hw)
{
	struct aic_smac *s = hw_to_smac(hw);
	int err;

	if (smac_fw_dead(s)) {		/* it stopped with the interface down, or before that */
		err = smac_revive(s);
		if (err)
			return err;
	}
	if (!s->fw_started) {
		err = rwnx_send_start(s->rwnx_hw);
		if (err)
			return err;
#ifdef CONFIG_COEX
		rwnx_send_coex_req(s->rwnx_hw, 0, 1);
#endif
		s->fw_started = true;
	}
	err = smac_fw_identify(s);
	if (err)
		return err;
	smac_fw_log_print(s);		/* its start, at least */
	s->running = true;
	smac_health_arm(s, 0);
	return 0;
}

static void smac_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct aic_smac *s = hw_to_smac(hw);

	s->running = false;
	smac_rx_stop(s);
	cancel_delayed_work_sync(&s->sweep);
}

/* What the country, the access point and the user leave of the channel's
 * power; the firmware's tables are what the hardware is good for. mac80211 has
 * it all in the interface's, once that has a channel. */
static void smac_power_limit(struct aic_smac *s)
{
	struct aicfw_power_limit_req req = { .dbm = s->hw->conf.power_level };

	if (s->vif && s->vif->bss_conf.txpower != INT_MIN && s->vif->bss_conf.txpower)
		req.dbm = s->vif->bss_conf.txpower;
	if (!s->fw_ours || s->fw.abi < 9 || req.dbm <= 0)
		return;
	smac_dbg("power limit %d dBm\n", req.dbm);
	smac_fw_req(s, AICFW_POWER_LIMIT_REQ, &req, sizeof(req), NULL);
}

/*
 * An access point (docs/ap-mode.md), only when the module is loaded with
 * smac_ap=1. The firmware sends the beacon by itself, with the TIM
 * and the count to the DTIM; here is what mac80211 has to say about it.
 */
static bool aic_smac_ap;
module_param_named(smac_ap, aic_smac_ap, bool, 0444);
MODULE_PARM_DESC(smac_ap, "SoftMAC: offer an access point interface, too (docs/ap-mode.md; default 0)");

/* The beacon as mac80211 has it now: what goes before the TIM and what behind it. */
static int smac_ap_beacon(struct aic_smac *s, struct ieee80211_vif *vif)
{
	struct ieee80211_mutable_offsets offs = { 0 };
	struct aicfw_ap_beacon_req *req;
	struct sk_buff *skb;
	unsigned int behind, all, pos = 0, n, first;
	u32 res = 0;
	int err = 0;

	skb = ieee80211_beacon_get_template(s->hw, vif, &offs, 0);
	if (!skb)
		return -ENOENT;
	req = kzalloc(sizeof(*req), GFP_KERNEL);
	if (!req) {
		dev_kfree_skb(skb);
		return -ENOMEM;
	}
	behind = offs.tim_offset + offs.tim_length;
	if (!offs.tim_length || behind > skb->len ||
	    skb->len - offs.tim_length > AICFW_AP_BEACON_MAX) {
		pr_err("aic_smac: a beacon of %u bytes, TIM %u at %u: too long\n", skb->len,
		       offs.tim_length, offs.tim_offset);
		err = -EMSGSIZE;
		goto out;
	}
	req->vif_idx = s->vif_idx;
	req->dtim_period = vif->bss_conf.dtim_period;
	req->head_len = offs.tim_offset;
	req->tail_len = skb->len - behind;
	all = req->head_len + req->tail_len;
	while (pos < all && !err) {
		n = min_t(unsigned int, all - pos, AICFW_AP_CHUNK);
		first = pos < req->head_len ? min(n, req->head_len - pos) : 0;
		memcpy(req->data, skb->data + pos, first);
		if (n > first)
			memcpy(req->data + first, skb->data + behind + (pos + first - req->head_len),
			       n - first);
		req->pos = pos;
		req->len = n;
		err = smac_fw_req(s, AICFW_AP_BEACON_REQ, req, sizeof(*req), &res);
		if (!err && res)
			err = -EINVAL;
		pos += n;
	}
out:
	smac_dbg("beacon of %u + %u bytes, DTIM every %u: %d\n", offs.tim_offset,
		 skb->len - behind, vif->bss_conf.dtim_period, err);
	kfree(req);
	dev_kfree_skb(skb);
	return err;
}

static int smac_ap_set(struct aic_smac *s, struct ieee80211_vif *vif, bool on)
{
	struct mm_set_beacon_int_req bcn = { .beacon_int = vif->bss_conf.beacon_int, .inst_nbr = s->vif_idx };
	struct mm_set_vif_state_req act = { .active = on, .inst_nbr = s->vif_idx };
	struct mm_set_bssid_req bssid = { .inst_nbr = s->vif_idx };
	int err = 0;

	if (s->ap_on == on)
		return 0;
	if (on) {
		memcpy(&bssid.bssid, vif->addr, ETH_ALEN);
		err = smac_set_bss_info(s, vif->addr);
		if (!err)
			err = aic_smac_send_msg(s->rwnx_hw, MM_SET_BSSID_REQ, TASK_MM, &bssid, sizeof(bssid),
						1, MM_SET_BSSID_CFM, NULL);
		if (!err)
			err = smac_ap_beacon(s, vif);
		if (!err)
			err = aic_smac_send_msg(s->rwnx_hw, MM_SET_BEACON_INT_REQ, TASK_MM, &bcn, sizeof(bcn),
						1, MM_SET_BEACON_INT_CFM, NULL);
	}
	if (!err)
		err = aic_smac_send_msg(s->rwnx_hw, MM_SET_VIF_STATE_REQ, TASK_MM, &act, sizeof(act),
					1, MM_SET_VIF_STATE_CFM, NULL);
	pr_info("aic_smac: access point %pM %s, a beacon every %u TU: %d\n", vif->addr, on ? "on" : "off",
		bcn.beacon_int, err);
	if (!err)
		s->ap_on = on;
	return err;
}

/* mac80211 says it with a spinlock held; the firmware is told from here. */
static void smac_tim_work(struct work_struct *work)
{
	struct aic_smac *s = container_of(work, struct aic_smac, tim_work);
	struct aicfw_ap_tim_req req = { .vif_idx = s->vif_idx };
	u32 res;
	int aid;

	for (aid = 1; aid < SMAC_AP_AIDS && s->ap_on; aid++) {
		bool on = test_bit(aid, s->tim_wanted);

		if (on == test_bit(aid, s->tim_told))
			continue;
		req.aid = aid;
		req.on = on;
		if (!smac_fw_req(s, AICFW_AP_TIM_REQ, &req, sizeof(req), &res) && !res)
			assign_bit(aid, s->tim_told, on);
	}
}

static int smac_set_tim(struct ieee80211_hw *hw, struct ieee80211_sta *sta, bool set)
{
	struct aic_smac *s = hw_to_smac(hw);

	if (!s->ap_on || !sta->aid || sta->aid >= SMAC_AP_AIDS)
		return 0;
	assign_bit(sta->aid, s->tim_wanted, set);
	schedule_work(&s->tim_work);
	return 0;
}

/*
 * How TCP's packets come to smac_tx(). The interface takes big ones from the stack;
 * mac80211 takes them apart, which it does only when the interface's own features do not
 * have GSO (ieee80211_tx_skb_fixup()).
 *
 * A station's come in pieces (NETIF_F_SG), which saves a copy. An access point's come in
 * one piece, as they did before: with pieces and two clients at once mac80211 dropped
 * some that had waited too long, or one client had twice what the other had (docs/driver.md).
 */
static void smac_vif_features(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	vif->netdev_features = hw->netdev_features & ~NETIF_F_GSO_SOFTWARE;
	if (vif->type != NL80211_IFTYPE_STATION)
		vif->netdev_features &= ~NETIF_F_SG;
}

static int smac_add_interface(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct aic_smac *s = hw_to_smac(hw);
	struct mm_add_if_cfm cfm = { 0 };
	struct wireless_dev *wdev;
	int err;

	if (vif->type != NL80211_IFTYPE_STATION &&
	    !(vif->type == NL80211_IFTYPE_AP && s->fw_ours && s->fw.abi >= 12))
		return -EOPNOTSUPP;
	if (s->vif)
		return -EBUSY;

	err = rwnx_send_add_if(s->rwnx_hw, vif->addr, vif->type, false, &cfm);
	if (err)
		return err;
	if (cfm.status) {
		pr_err("aic_smac: MM_ADD_IF refused: status %u\n", cfm.status);
		return -EIO;
	}
	s->vif_idx = cfm.inst_nbr;
	s->ap_on = false;
	bitmap_zero(s->tim_wanted, SMAC_AP_AIDS);
	bitmap_zero(s->tim_told, SMAC_AP_AIDS);
	pr_info("aic_smac: interface %pM is firmware interface %u\n", vif->addr, s->vif_idx);

	err = smac_chan_create(s, &hw->conf.chandef);
	if (err) {
		rwnx_send_remove_if(s->rwnx_hw, s->vif_idx, false);
		s->vif_idx = 0xff;
		return err;
	}
	s->vif = vif;
	smac_vif_features(s->hw, vif);
	smac_power_limit(s);

	/* mac80211 leaves a new interface at 1500 whatever hw->max_mtu says,
	 * and an older firmware of ours takes less (smac_max_frame()) */
	wdev = ieee80211_vif_to_wdev(vif);
	if (wdev && wdev->netdev && wdev->netdev->mtu > smac_max_mtu(s))
		dev_set_mtu(wdev->netdev, smac_max_mtu(s));
	return 0;
}

static void smac_remove_interface(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct aic_smac *s = hw_to_smac(hw);
	struct mm_chan_ctxt_unlink_req unlink = { .vif_index = s->vif_idx };

	if (s->vif != vif)
		return;
	s->ap_on = false;
	cancel_work_sync(&s->tim_work);
	s->vif = NULL;
	if (s->chan_idx != 0xff) {
		aic_smac_send_msg(s->rwnx_hw, MM_CHAN_CTXT_UNLINK_REQ, TASK_MM, &unlink, sizeof(unlink),
				  1, MM_CHAN_CTXT_UNLINK_CFM, NULL);
		s->chan_idx = 0xff;
	}
	rwnx_send_remove_if(s->rwnx_hw, s->vif_idx, false);
	s->vif_idx = 0xff;
}

/*
 * Power save is the firmware's: it sees the traffic, and falls asleep after a
 * while without any. mac80211 says whether it may (SUPPORTS_DYNAMIC_PS; with
 * SUPPORTS_PS alone it would do the timing itself, and give up its fast paths
 * for that, whether power save is on or not). Off unless the user wants it:
 * `iw dev wlan0 set power_save on`.
 */
#define SMAC_PS_IDLE_MS		100

static void smac_ps_update(struct aic_smac *s)
{
	struct ieee80211_vif *vif = s->vif;
	struct aicfw_ps_set_req req = { .vif_idx = s->vif_idx, .idle_ms = SMAC_PS_IDLE_MS };

	if (!s->fw_ours || s->fw.abi < 11 || !vif || s->vif_idx == 0xff)
		return;
	req.on = vif->cfg.ps && vif->cfg.assoc && !s->scanning;
	if (req.on == s->ps_on)
		return;
	if (req.on) {
		req.aid = vif->cfg.aid;
		req.beacon_int = vif->bss_conf.beacon_int;
	}
	smac_dbg("power save %s\n", req.on ? "on" : "off");
	if (!smac_fw_req(s, AICFW_PS_SET_REQ, &req, sizeof(req), NULL))
		s->ps_on = req.on;
}

static int smac_config(struct ieee80211_hw *hw, int radio_idx, u32 changed)
{
	struct aic_smac *s = hw_to_smac(hw);

	if (s->chan_idx == 0xff)
		return 0;
	if (changed & IEEE80211_CONF_CHANGE_POWER)
		smac_power_limit(s);
	if (changed & IEEE80211_CONF_CHANGE_CHANNEL)
		return smac_chan_update(s, &hw->conf.chandef);
	return 0;
}

#define SMAC_SUPPORTED_FILTERS \
	(FIF_ALLMULTI | FIF_BCN_PRBRESP_PROMISC | FIF_CONTROL | FIF_OTHER_BSS | FIF_PSPOLL | FIF_PROBE_REQ)

/*
 * What the MAC hardware passes up whatever mac80211 asks for. It must not hold
 * back the frames it could not decrypt, which without a key in its key RAM is
 * every protected frame; and while it has none it is not to try, either
 * (NXMAC_DONT_DECRYPT, smac_chip_decrypts()).
 */
#define SMAC_RX_FILTER_ALWAYS \
	(NXMAC_ACCEPT_QO_S_NULL_BIT | NXMAC_ACCEPT_Q_DATA_BIT | NXMAC_ACCEPT_DATA_BIT | \
	 NXMAC_ACCEPT_OTHER_MGMT_FRAMES_BIT | NXMAC_ACCEPT_MY_UNICAST_BIT | \
	 NXMAC_ACCEPT_BROADCAST_BIT | NXMAC_ACCEPT_MULTICAST_BIT | \
	 NXMAC_ACCEPT_BEACON_BIT | NXMAC_ACCEPT_PROBE_RESP_BIT | \
	 NXMAC_ACCEPT_BA_BIT | NXMAC_ACCEPT_BAR_BIT | \
	 NXMAC_ACCEPT_DECRYPT_ERROR_FRAMES_BIT)

static void smac_configure_filter(struct ieee80211_hw *hw, unsigned int changed_flags,
				  unsigned int *total_flags, u64 multicast)
{
	struct aic_smac *s = hw_to_smac(hw);
	struct mm_set_filter_req req = { .filter = SMAC_RX_FILTER_ALWAYS };

	if (!s->chip_decrypts)
		req.filter |= NXMAC_DONT_DECRYPT_BIT;
	*total_flags &= SMAC_SUPPORTED_FILTERS;
	s->filter_flags = *total_flags;
	if (*total_flags & (FIF_BCN_PRBRESP_PROMISC | FIF_OTHER_BSS))
		req.filter |= NXMAC_ACCEPT_OTHER_BSSID_BIT;
	if (*total_flags & FIF_CONTROL)
		req.filter |= NXMAC_ACCEPT_OTHER_CNTRL_FRAMES_BIT | NXMAC_ACCEPT_CF_END_BIT |
			      NXMAC_ACCEPT_ACK_BIT | NXMAC_ACCEPT_CTS_BIT | NXMAC_ACCEPT_RTS_BIT;
	if (*total_flags & FIF_PSPOLL)
		req.filter |= NXMAC_ACCEPT_PS_POLL_BIT;
	if (*total_flags & FIF_PROBE_REQ)
		req.filter |= NXMAC_ACCEPT_PROBE_REQ_BIT | NXMAC_ACCEPT_ALL_BEACON_BIT;

	smac_dbg("rx filter 0x%08x (mac80211 flags 0x%x)\n", req.filter, *total_flags);
	if (s->fw_started)
		aic_smac_send_msg(s->rwnx_hw, MM_SET_FILTER_REQ, TASK_MM, &req, sizeof(req),
				  1, MM_SET_FILTER_CFM, NULL);
}

static void smac_bss_info_changed(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
				  struct ieee80211_bss_conf *info, u64 changed);

/*
 * An interface that is not associated, set up again in a chip started anew:
 * what mac80211 has asked for since the interface came up, in its order. A
 * station it is authenticating with is not the firmware's yet
 * (smac_sta_state()), and the access point's EDCA comes with the association.
 */
static int smac_replay(struct aic_smac *s, struct ieee80211_vif *vif)
{
	unsigned int flags = s->filter_flags;
	int err;

	err = smac_start(s->hw);
	if (err || !vif)
		return err;
	err = smac_add_interface(s->hw, vif);
	if (err)
		return err;
	smac_configure_filter(s->hw, 0, &flags, 0);
	smac_bss_info_changed(s->hw, vif, &vif->bss_conf,
			      BSS_CHANGED_BSSID | BSS_CHANGED_BASIC_RATES | BSS_CHANGED_ERP_SLOT);
	return smac_fw_dead(s) ? -EIO : 0;
}

static void smac_bss_info_changed(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
				  struct ieee80211_bss_conf *info, u64 changed)
{
	struct aic_smac *s = hw_to_smac(hw);

	if (s->vif != vif || s->vif_idx == 0xff)
		return;

	if (changed & BSS_CHANGED_BSSID) {
		struct mm_set_bssid_req req = { .inst_nbr = s->vif_idx };

		memcpy(&req.bssid, info->bssid, ETH_ALEN);
		smac_dbg("bssid %pM\n", info->bssid);
		aic_smac_send_msg(s->rwnx_hw, MM_SET_BSSID_REQ, TASK_MM, &req, sizeof(req),
				  1, MM_SET_BSSID_CFM, NULL);
	}
	if (changed & BSS_CHANGED_BASIC_RATES) {
		/* The register's bits are 1, 2, 5.5, 11, 6 ... 54 Mbit/s, the
		 * order of our 2.4 GHz rates; the 5 GHz ones begin at 6. The
		 * firmware keeps a set for each band and puts the band's in
		 * place at every channel change. */
		enum nl80211_band band = hw->conf.chandef.chan->band;
		struct mm_set_basic_rates_req req = {
			.rates = band == NL80211_BAND_2GHZ ? info->basic_rates : info->basic_rates << 4,
			.inst_nbr = s->vif_idx,
			.band = band == NL80211_BAND_2GHZ ? PHY_BAND_2G4 : PHY_BAND_5G,
		};

		smac_dbg("basic rates 0x%03x, band %u\n", req.rates, req.band);
		aic_smac_send_msg(s->rwnx_hw, MM_SET_BASIC_RATES_REQ, TASK_MM, &req, sizeof(req),
				  1, MM_SET_BASIC_RATES_CFM, NULL);
	}
	if (changed & BSS_CHANGED_ERP_SLOT) {
		struct mm_set_slottime_req req = { .slottime = info->use_short_slot ? 9 : 20 };

		smac_dbg("slot time %u us\n", req.slottime);
		aic_smac_send_msg(s->rwnx_hw, MM_SET_SLOTTIME_REQ, TASK_MM, &req, sizeof(req),
				  1, MM_SET_SLOTTIME_CFM, NULL);
	}
	if (changed & BSS_CHANGED_TXPOWER)
		smac_power_limit(s);
	if (changed & BSS_CHANGED_ASSOC)
		smac_dbg("assoc %d aid %u\n", vif->cfg.assoc, vif->cfg.aid);
	if (changed & (BSS_CHANGED_ASSOC | BSS_CHANGED_PS))
		smac_ps_update(s);
	if (vif->type == NL80211_IFTYPE_AP) {
		if (changed & BSS_CHANGED_BEACON_ENABLED)
			smac_ap_set(s, vif, info->enable_beacon);
		else if ((changed & BSS_CHANGED_BEACON) && s->ap_on)
			smac_ap_beacon(s, vif);
	}
}

/*
 * The access point's WMM parameters (mac80211's defaults before that). The
 * word is the MAC's EDCA register: AIFSN, the exponents of CWmin and CWmax,
 * the TXOP limit in 32 us. The vendor's firmware puts its own TXOP of
 * 10 ms over the one for best effort.
 */
static int smac_conf_tx(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			unsigned int link_id, u16 ac, const struct ieee80211_tx_queue_params *params)
{
	static const u8 hw_queue[IEEE80211_NUM_ACS] = {
		[IEEE80211_AC_VO] = 3, [IEEE80211_AC_VI] = 2, [IEEE80211_AC_BE] = 1, [IEEE80211_AC_BK] = 0,
	};
	struct aic_smac *s = hw_to_smac(hw);
	struct mm_set_edca_req req = { .inst_nbr = s->vif_idx };

	if (s->vif != vif || s->vif_idx == 0xff)
		return 0;
	if (ac >= IEEE80211_NUM_ACS)
		return -EINVAL;
	req.hw_queue = hw_queue[ac];
	req.ac_param = (params->aifs & 0xf) | min(fls(params->cw_min), 15) << 4 |
		       min(fls(params->cw_max), 15) << 8 | (u32)params->txop << 12;
	smac_dbg("edca queue %u: 0x%08x (aifs %u cw %u-%u txop %u)\n", req.hw_queue, req.ac_param,
		 params->aifs, params->cw_min, params->cw_max, params->txop);
	return aic_smac_send_msg(s->rwnx_hw, MM_SET_EDCA_REQ, TASK_MM, &req, sizeof(req),
				 1, MM_SET_EDCA_CFM, NULL);
}

static int smac_set_rts_threshold(struct ieee80211_hw *hw, int radio_idx, u32 value)
{
	return 0;
}

/*
 * The peer as a station of the firmware's LMAC, from association on.
 *
 * mac80211 keeps the station; the firmware's entry is there for the MAC
 * hardware. MM_STA_ADD_REQ puts the peer's address into the hardware's key
 * RAM (entry 16 + station index, no cipher), and the hardware only answers
 * an A-MPDU with a BlockAck when it finds the transmitter there. Without the
 * entry the frames of an aggregate arrive all the same, flagged "transmitter
 * not in the key RAM", nothing is sent back, and the AP retransmits them one
 * by one at 6 Mbit/s (seen on the board).
 *
 * No capability flag is given: they only steer firmware code that our frames
 * do not go through.
 */
struct smac_sta {
	u8 fw_idx;		/* firmware station index, 0xff: none */
	bool umac;		/* added with capabilities and rate control (AICFW_STA_ADD_REQ), not just to the LMAC */
	bool datapath;		/* and the interface is active: data frames may take the data path */
	/* TX Block Ack sessions, per TID */
	u16 tx_ssn[IEEE80211_NUM_TIDS];	/* starting sequence number mac80211 gave at TX_START */
	unsigned long tx_ba_asked;	/* bit per TID: a session was asked of mac80211 (bit operations:
					 * the TX path and ampdu_action both change it) */
	unsigned long tx_ba_holdoff;	/* jiffies: do not ask again before */
	unsigned long tx_ba_renew;	/* bit 0: there is a new key, the sessions are to be set up again */
	unsigned long tx_ba_renew_at;	/* jiffies: then */
	unsigned long tx_ba_again;	/* bit per TID: being stopped for that */
	unsigned long tx_hold;		/* bit per TID: no frame goes out before the new session is asked for */
	unsigned long tx_hold_until;	/* jiffies: and not beyond this */
};

/* What the firmware has of a TID's frames once the bus layer has none left:
 * 136 blocks at most, 15 ms in A-MPDUs, 55 ms one by one. */
#define SMAC_FW_DRAIN_MS	50

static bool aic_smac_hwcrypto = true;
module_param_named(smac_hwcrypto, aic_smac_hwcrypto, bool, 0444);
MODULE_PARM_DESC(smac_hwcrypto, "SoftMAC: CCMP-128 in the chip (default 1; everything else is always the host's)");

/*
 * Wait until the bus layer has given the firmware all it has of a TID (it
 * queues by priority, and that is the TID), and the firmware has had time to
 * send it. mac80211 has stopped the TID meanwhile. The queue can be long:
 * nothing tells mac80211 of it, and it takes 8192 frames.
 */
static void smac_tx_drain(struct aic_smac *s, u16 tid, bool settle)
{
	struct sk_buff_head *q = &s->rwnx_hw->sdiodev->tx_priv->txq.queuelist[tid & 7];
	u32 frames = skb_queue_len_lockless(q);
	unsigned long start = jiffies;

	if (smac_fw_dead(s))
		return;
	while (!skb_queue_empty_lockless(q) && time_before(jiffies, start + HZ))
		usleep_range(1000, 2000);
	if (frames || settle)
		msleep(SMAC_FW_DRAIN_MS);
	smac_dbg("tx drain: tid %u had %u frames queued, %u left after %u ms\n", tid, frames,
		 skb_queue_len_lockless(q), jiffies_to_msecs(jiffies - start));
}

/*
 * Keys. The chip does CCMP-128; every other cipher is mac80211's,
 * in software, and so are management frames. mac80211 makes the CCMP header
 * with the packet number and checks the numbers of what arrives; the chip
 * encrypts, decrypts, and makes and takes off the MIC.
 *
 * mac80211 takes the old key away and gives the new one, under traffic. What
 * must not happen in between, and what the firmware does about it, is told in
 * fw/src/stamgmt.rs: a frame must not go out in the clear, nor under another key
 * than its packet number belongs to, and one received under the old key must not
 * be taken for one under the new key. By now mac80211 hands out no more frames
 * under the old key (it is "tainted"). What the bus layer still has goes to the
 * firmware first; then the firmware is asked until the key is gone. If that takes
 * too long the frames are given up, and if that does not help either the chip is
 * started anew: a key that mac80211 has taken away does not stay in use.
 */
#define SMAC_KEY_WAIT		(HZ / 2)
#define SMAC_BA_RENEW_DELAY	HZ	/* why: smac_first_under_key() */

#define SMAC_KEY_GENERATION_NONE	0xffff	/* no frame has this one */

/* Which generation of keys the firmware marks received frames with from now on,
 * and takes frames of to send. */
static void smac_key_generation(struct aic_smac *s, unsigned int slot, u32 res)
{
	WRITE_ONCE(s->key_generation[slot], res & AICFW_KEY_GENERATION);
}

/* No frame that is on its way to mac80211 now is to be taken for one under a key
 * to come. Of the firmware's generation it has one bit, which says it only while no more
 * than one key has gone since; this one does not come round. */
static void smac_key_epoch(struct aic_smac *s)
{
	unsigned int i;

	smp_wmb();		/* behind the new generation: aic_smac_rx() */
	for (i = 0; i < SMAC_KEY_SLOTS; i++)
		WRITE_ONCE(s->key_epoch[i], s->key_epoch[i] + 1);
	synchronize_net();	/* smac_poll(): nobody is behind the check with the old one */
}

static int __smac_key_remove(struct aic_smac *s, struct aicfw_key_req *req)
{
	bool group = req->sta_idx == AICFW_KEY_GROUP;
	unsigned int slot = group ? SMAC_KEY_GROUP : req->sta_idx % SMAC_KEY_STATIONS;
	unsigned long start = jiffies, end = start + SMAC_KEY_WAIT, queued = end;
	struct sk_buff_head *q = s->rwnx_hw->sdiodev->tx_priv->txq.queuelist;
	bool forced = false;
	u32 res = 0;
	int err, i;

	/* (an access point's queue has other clients' frames, and may never be empty: what
	 * of this one's comes later than this is discarded for its generation) */
	if (s->vif && s->vif->type == NL80211_IFTYPE_AP)
		queued = start + msecs_to_jiffies(50);
	for (i = 0; !group && i < 8; i++)
		while (!skb_queue_empty_lockless(&q[i]) && time_before(jiffies, queued))
			usleep_range(500, 1000);
	req->what = AICFW_KEY_FIRST;
	for (;;) {
		err = smac_fw_req(s, AICFW_KEY_DEL_REQ, req, sizeof(*req), &res);
		if (err)
			break;
		if (res & AICFW_KEY_DONE) {
			smac_key_generation(s, slot, res);
			smp_wmb();		/* aic_smac_rx() */
			WRITE_ONCE(s->key_epoch[slot], s->key_epoch[slot] + 1);
			synchronize_net();	/* smac_poll() */
			smac_dbg("key %u of station %u is gone after %u ms\n", req->key_idx, req->sta_idx,
				 jiffies_to_msecs(jiffies - start));
			return 0;
		}
		req->what = AICFW_KEY_AGAIN;
		if (time_after(jiffies, end)) {
			if (forced) {
				err = -ETIMEDOUT;
				break;
			}
			pr_warn("aic_smac: %u frames are in the way of taking a key away: given up\n", res);
			forced = true;
			req->what = AICFW_KEY_FORCE;
			end = jiffies + SMAC_KEY_WAIT;
		}
		usleep_range(2000, 3000);
	}
	pr_err("aic_smac: a key could not be taken away (%d): the chip is started anew\n", err);
	/* and nothing it has decrypted is taken until then (smac_revive()) */
	memset(s->key_generation, 0xff, sizeof(s->key_generation));	/* _NONE */
	smac_key_epoch(s);
	s->rwnx_hw->cmd_mgr->state = RWNX_CMD_MGR_STATE_CRASHED;
	smac_health_arm(s, 1);
	return 0;	/* with the chip */
}

static int smac_key_remove(struct aic_smac *s, struct aicfw_key_req *req)
{
	/* a frame that has its number from the old key and is still in smac_tx()
	 * gets the old generation, too; one the bus layer has after this is
	 * discarded by the firmware for it */
	if (req->sta_idx != AICFW_KEY_GROUP)
		synchronize_net();
	return __smac_key_remove(s, req);
}

/* Whether the chip is to decrypt at all is a bit of the receive filter. */
static void smac_chip_decrypts(struct aic_smac *s, bool on)
{
	unsigned int flags = s->filter_flags;

	if (s->chip_decrypts == on)
		return;
	s->chip_decrypts = on;
	smac_configure_filter(s->hw, 0, &flags, 0);
}

static int smac_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd, struct ieee80211_vif *vif,
			struct ieee80211_sta *sta, struct ieee80211_key_conf *key)
{
	struct aic_smac *s = hw_to_smac(hw);
	struct smac_sta *ss = sta ? (struct smac_sta *)sta->drv_priv : NULL;
	bool pairwise = key->flags & IEEE80211_KEY_FLAG_PAIRWISE;
	struct aicfw_key_req req = {
		.sta_idx = AICFW_KEY_GROUP, .vif_idx = s->vif_idx, .key_idx = key->keyidx,
	};
	u32 res = 0;
	int err;

	if (!aic_smac_hwcrypto || key->cipher != WLAN_CIPHER_SUITE_CCMP || key->keylen != sizeof(req.key) ||
	    !s->fw_ours || s->fw.abi < 10)
		return -EOPNOTSUPP;
	/* An access point's group frames are encrypted here: nobody sends it any, and the
	 * chip's group keys are for receiving. */
	if (vif->type != NL80211_IFTYPE_STATION && !pairwise)
		return -EOPNOTSUPP;
	/* a chip started anew has none of the keys that go now */
	if (smac_fw_dead(s) || s->vif != vif || s->vif_idx == 0xff || (ss && ss->fw_idx == 0xff))
		return cmd == SET_KEY ? -EOPNOTSUPP : 0;
	if (pairwise) {
		if (!ss)
			return -EOPNOTSUPP;
		req.sta_idx = ss->fw_idx;
	}

	if (cmd == DISABLE_KEY) {
		err = smac_key_remove(s, &req);
		/* mac80211 has ended the Block Ack sessions for the new key. They
		 * can come back a second later, not after the usual five, and not
		 * sooner (SMAC_BA_RENEW_DELAY). */
		if (pairwise)
			ss->tx_ba_holdoff = jiffies + SMAC_BA_RENEW_DELAY;
		return err;
	}
	/* only frames on the data path name the station's key; and one key a
	 * station, so no second one beside it (extended key IDs) */
	if (pairwise && (!ss->datapath || key->keyidx))
		return -EOPNOTSUPP;
	memcpy(req.key, key->key, sizeof(req.key));
	err = smac_fw_req(s, AICFW_KEY_SET_REQ, &req, sizeof(req), &res);
	memzero_explicit(req.key, sizeof(req.key));
	smac_dbg("key %u of station %u in the chip: %d, 0x%x\n", req.key_idx, req.sta_idx, err, res);
	if (err || res == AICFW_KEY_REFUSED)
		return -EOPNOTSUPP;	/* then in software: none is in the chip */
	smac_key_generation(s, pairwise ? req.sta_idx % SMAC_KEY_STATIONS : SMAC_KEY_GROUP, res);
	if (pairwise)
		__set_bit(req.sta_idx % SMAC_KEY_STATIONS, &s->chip_keys);
	smac_chip_decrypts(s, true);
	key->hw_key_idx = pairwise ? 0 : key->keyidx;
	key->flags |= IEEE80211_KEY_FLAG_GENERATE_IV;
	if (pairwise)
		key->flags |= IEEE80211_KEY_FLAG_SW_MGMT_TX;
	return 0;
}

/* The LMAC station alone: enough for the hardware's BlockAcks. */
static int smac_sta_add_lmac(struct aic_smac *s, struct ieee80211_sta *sta)
{
	struct smac_sta *ss = (struct smac_sta *)sta->drv_priv;
	struct mm_sta_add_req req = { .inst_nbr = s->vif_idx };
	struct mm_sta_add_cfm cfm = { 0 };
	int err;

	memcpy(&req.mac_addr, sta->addr, ETH_ALEN);
	err = aic_smac_send_msg(s->rwnx_hw, MM_STA_ADD_REQ, TASK_MM, &req, sizeof(req),
				1, MM_STA_ADD_CFM, &cfm);
	smac_dbg("station %pM: %d, status %u, firmware station %u, key RAM entry %u\n",
		 sta->addr, err, cfm.status, cfm.sta_idx, cfm.hw_sta_idx);
	if (err)
		return err;
	if (cfm.status)
		return -ENOSPC;
	ss->fw_idx = cfm.sta_idx;
	return 0;
}

/*
 * What the firmware's own connection code would have noted about the BSS in
 * the interface (vif->bss_info): its address and its channel. Nothing sets
 * them for an interface the host runs, and the firmware reads both:
 *  - the LMAC counts a beacon as the AP's only when the channel named in it
 *    is this one. With the field empty it counts none, and some 20 s after
 *    the association it takes the radio away to look for the AP (seen on the
 *    board: deaf and mute 21 s after every association);
 *  - the station's bandwidth is capped by the BSS's.
 * Our firmware has a request that puts both in place.
 */
static int smac_set_bss_info(struct aic_smac *s, const u8 *bssid)
{
	struct aicfw_bss_set_req req = { .vif_idx = s->vif_idx };
	struct mac_chan_op op;
	u32 ret = 0;
	int err;

	BUILD_BUG_ON(sizeof(op) != sizeof(req.chan));
	smac_chandef_to_fw(&s->hw->conf.chandef, &op);
	memcpy(req.bssid, bssid, ETH_ALEN);
	memcpy(req.chan, &op, sizeof(op));
	err = smac_fw_req(s, AICFW_BSS_SET_REQ, &req, sizeof(req), &ret);
	if (!err && ret)
		err = -EIO;
	return err;
}

/*
 * The station with all the firmware keeps about one (AICFW_STA_ADD_REQ, with
 * the parameters of the vendor's ME_STA_ADD_REQ): the LMAC station as above,
 * plus the peer's rates and capabilities for the firmware's rate control, and
 * the control port open. The interface is then made active on that station
 * (beacon timing; the firmware refuses data frames on an inactive one).
 * An access point's interface is active from its first beacon on (smac_ap_set()),
 * and has a station for each client, with the client's own AID.
 * This is what lets data frames take the firmware's data path, see smac_tx().
 */
static int smac_sta_add_umac(struct aic_smac *s, struct ieee80211_vif *vif, struct ieee80211_sta *sta)
{
	struct smac_sta *ss = (struct smac_sta *)sta->drv_priv;
	bool client = vif->type == NL80211_IFTYPE_AP;
	struct ieee80211_link_sta *ls = &sta->deflink;
	enum nl80211_band band = s->hw->conf.chandef.chan->band;
	struct ieee80211_supported_band *sband = s->hw->wiphy->bands[band];
	struct mm_set_beacon_int_req bcn = { .beacon_int = vif->bss_conf.beacon_int, .inst_nbr = s->vif_idx };
	/* our AID with this AP: for the hardware (TIM, HE trigger frames) */
	struct mm_set_vif_state_req act = { .aid = vif->cfg.aid, .active = true, .inst_nbr = s->vif_idx };
	struct me_sta_add_req req = { .aid = client ? sta->aid : vif->cfg.aid, .vif_idx = s->vif_idx };
	u32 res = 0;
	int i, err;

	memcpy(&req.mac_addr, sta->addr, ETH_ALEN);
	for (i = 0; i < sband->n_bitrates && req.rate_set.length < MAC_RATESET_LEN; i++)
		if (ls->supp_rates[band] & BIT(i))
			req.rate_set.array[req.rate_set.length++] = sband->bitrates[i].bitrate / 5;
	if (sta->wme)
		req.flags |= STA_QOS_CAPA;
	if (ls->ht_cap.ht_supported) {
		req.flags |= STA_HT_CAPA;
		req.ht_cap.ht_capa_info = ls->ht_cap.cap;
		req.ht_cap.a_mpdu_param = ls->ht_cap.ampdu_factor | ls->ht_cap.ampdu_density << 2;
		memcpy(req.ht_cap.mcs_rate, &ls->ht_cap.mcs, sizeof(req.ht_cap.mcs_rate));
	}
	if (ls->vht_cap.vht_supported) {
		req.flags |= STA_VHT_CAPA;
		req.vht_cap.vht_capa_info = ls->vht_cap.cap;
		req.vht_cap.rx_mcs_map = le16_to_cpu(ls->vht_cap.vht_mcs.rx_mcs_map);
		req.vht_cap.rx_highest = le16_to_cpu(ls->vht_cap.vht_mcs.rx_highest);
		req.vht_cap.tx_mcs_map = le16_to_cpu(ls->vht_cap.vht_mcs.tx_mcs_map);
		req.vht_cap.tx_highest = le16_to_cpu(ls->vht_cap.vht_mcs.tx_highest);
	}
	if (ls->he_cap.has_he) {
		const struct ieee80211_he_mcs_nss_supp *m = &ls->he_cap.he_mcs_nss_supp;

		req.flags |= STA_HE_CAPA;
		memcpy(req.he_cap.mac_cap_info, ls->he_cap.he_cap_elem.mac_cap_info,
		       min(sizeof(req.he_cap.mac_cap_info), sizeof(ls->he_cap.he_cap_elem.mac_cap_info)));
		memcpy(req.he_cap.phy_cap_info, ls->he_cap.he_cap_elem.phy_cap_info,
		       min(sizeof(req.he_cap.phy_cap_info), sizeof(ls->he_cap.he_cap_elem.phy_cap_info)));
		req.he_cap.mcs_supp.rx_mcs_80 = le16_to_cpu(m->rx_mcs_80);
		req.he_cap.mcs_supp.tx_mcs_80 = le16_to_cpu(m->tx_mcs_80);
		req.he_cap.mcs_supp.rx_mcs_160 = le16_to_cpu(m->rx_mcs_160);
		req.he_cap.mcs_supp.tx_mcs_160 = le16_to_cpu(m->tx_mcs_160);
		req.he_cap.mcs_supp.rx_mcs_80p80 = le16_to_cpu(m->rx_mcs_80p80);
		req.he_cap.mcs_supp.tx_mcs_80p80 = le16_to_cpu(m->tx_mcs_80p80);
	}

	err = client ? 0 : smac_set_bss_info(s, sta->addr);
	if (err)
		return err;
	/* the request's layout is the vendor's; our firmware reads it by offset */
	BUILD_BUG_ON(offsetof(struct me_sta_add_req, ht_cap) != 0x14);
	BUILD_BUG_ON(offsetof(struct me_sta_add_req, vht_cap) != 0x34);
	BUILD_BUG_ON(offsetof(struct me_sta_add_req, he_cap) != 0x40);
	BUILD_BUG_ON(offsetof(struct me_sta_add_req, flags) != 0x78);
	BUILD_BUG_ON(offsetof(struct me_sta_add_req, vif_idx) != 0x81);
	err = smac_fw_req(s, AICFW_STA_ADD_REQ, &req, sizeof(req), &res);
	smac_dbg("station %pM: %d, status %u, firmware station %u (flags 0x%x, %u rates, aid %u)\n",
		 sta->addr, err, res >> 8, res & 0xff, req.flags, req.rate_set.length, req.aid);
	if (err)
		return err;
	if (res >> 8)
		return -ENOSPC;
	ss->fw_idx = res & 0xff;
	ss->umac = true;

	if (client) {
		ss->datapath = s->ap_on;
		return 0;
	}
	/* in this order: activating reads the beacon interval off the station */
	err = aic_smac_send_msg(s->rwnx_hw, MM_SET_BEACON_INT_REQ, TASK_MM, &bcn, sizeof(bcn),
				1, MM_SET_BEACON_INT_CFM, NULL);
	if (!err)
		err = aic_smac_send_msg(s->rwnx_hw, MM_SET_VIF_STATE_REQ, TASK_MM, &act, sizeof(act),
					1, MM_SET_VIF_STATE_CFM, NULL);
	smac_dbg("interface active, beacon interval %u: %d\n", bcn.beacon_int, err);
	ss->datapath = !err;
	return 0;
}

static void smac_sta_del(struct aic_smac *s, struct ieee80211_vif *vif, struct ieee80211_sta *sta)
{
	struct smac_sta *ss = (struct smac_sta *)sta->drv_priv;

	if (s->vif_idx == 0xff) {	/* the chip was started anew and has none of this */
		ss->umac = false;
		ss->datapath = false;
		ss->fw_idx = 0xff;
		return;
	}
	smac_dbg("station %pM: firmware station %u removed\n", sta->addr, ss->fw_idx);
	if (ss->umac) {
		struct mm_set_vif_state_req act = { .active = false, .inst_nbr = s->vif_idx };
		struct aicfw_sta_del_req req = { .sta_idx = ss->fw_idx };

		if (ss->datapath && vif->type == NL80211_IFTYPE_STATION)
			aic_smac_send_msg(s->rwnx_hw, MM_SET_VIF_STATE_REQ, TASK_MM, &act, sizeof(act),
					  1, MM_SET_VIF_STATE_CFM, NULL);
		ss->datapath = false;
		ss->umac = false;
		/* what our firmware holds for the station, then the lower MAC's entry */
		smac_fw_req(s, AICFW_STA_DEL_REQ, &req, sizeof(req), NULL);
	}
	{
		struct mm_sta_del_req req = { .sta_idx = ss->fw_idx };

		aic_smac_send_msg(s->rwnx_hw, MM_STA_DEL_REQ, TASK_MM, &req, sizeof(req),
				  1, MM_STA_DEL_CFM, NULL);
	}
	if (ss->fw_idx < SMAC_KEY_STATIONS)
		__clear_bit(ss->fw_idx, &s->chip_keys);
	ss->fw_idx = 0xff;
	smac_chip_decrypts(s, s->chip_keys != 0);	/* an access point's other clients */
}

static int smac_sta_state(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta, enum ieee80211_sta_state old_state,
			  enum ieee80211_sta_state new_state)
{
	struct aic_smac *s = hw_to_smac(hw);
	struct smac_sta *ss = (struct smac_sta *)sta->drv_priv;

	if (old_state == IEEE80211_STA_NOTEXIST) {
		ss->fw_idx = 0xff;
		ss->umac = false;
		ss->datapath = false;
		ss->tx_ba_asked = 0;
		ss->tx_ba_holdoff = jiffies;
	} else if (old_state == IEEE80211_STA_AUTH && new_state == IEEE80211_STA_ASSOC) {
		return aic_smac_datapath ? smac_sta_add_umac(s, vif, sta) : smac_sta_add_lmac(s, sta);
	} else if (old_state == IEEE80211_STA_ASSOC && new_state == IEEE80211_STA_AUTH &&
		   ss->fw_idx != 0xff) {
		smac_sta_del(s, vif, sta);
	}
	return 0;
}

/*
 * Block Ack sessions.
 *
 * Receiving: mac80211 answers the peer's ADDBA and reorders; the hardware
 * sends the BlockAcks (see above). The agreement is also registered with the
 * firmware (MM_BA_ADD_REQ), which resets the hardware's record of what it
 * has received (bit 7 of 0x40320054, self-clearing). That is all it does in
 * our firmware; the vendor's also took one of 16 reorder structures of its
 * upper MAC, which had to be given back by hand. Nothing is sent when the
 * session ends.
 *
 * Transmitting: mac80211 negotiates (the firmware cannot: its ADDBA request
 * would go out unprotected), asked to by smac_tx() on the first QoS data
 * frame of a TID. The result is entered into the firmware's Block Ack
 * manager (AICFW_BA_TX_ADD_REQ); from there on the firmware aggregates the
 * frames of that TID, keeps the window and retransmits. Needs the firmware
 * data path.
 */

/* as this firmware reads it: the vendor header still has an 8-bit bufsz */
struct smac_ba_add_req {
	u8 type;		/* BA_AGMT_TX / BA_AGMT_RX */
	u8 sta_idx;
	u8 tid;
	u8 pad;
	u16 bufsz;
	u16 ssn;
} __packed;

static int smac_ampdu_action(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			     struct ieee80211_ampdu_params *params)
{
	struct aic_smac *s = hw_to_smac(hw);
	struct smac_sta *ss = (struct smac_sta *)params->sta->drv_priv;

	switch (params->action) {
	case IEEE80211_AMPDU_RX_START: {
		struct smac_ba_add_req req = {
			.type = BA_AGMT_RX,
			.sta_idx = ss->fw_idx,
			.tid = params->tid,
			.bufsz = params->buf_size,
			.ssn = params->ssn,
		};
		struct mm_ba_add_cfm cfm = { 0 };
		int err;

		if (!aic_smac_rx_ampdu || ss->fw_idx == 0xff)
			return -EOPNOTSUPP;
		err = aic_smac_send_msg(s->rwnx_hw, MM_BA_ADD_REQ, TASK_MM, &req, sizeof(req),
					1, MM_BA_ADD_CFM, &cfm);
		smac_dbg("rx ba start: tid %u ssn %u buf %u: %d, status %u\n", params->tid,
			 params->ssn, params->buf_size, err, cfm.status);
		if (err)
			return err;
		if (cfm.status)
			return -EBUSY;
		return 0;
	}
	case IEEE80211_AMPDU_RX_STOP:
		smac_dbg("rx ba stop: tid %u\n", params->tid);
		return 0;
	case IEEE80211_AMPDU_TX_START:
		clear_bit(params->tid, &ss->tx_hold);
		if (!aic_smac_tx_ampdu || !ss->datapath || params->tid >= IEEE80211_NUM_TIDS)
			return -EOPNOTSUPP;
		set_bit(params->tid, &ss->tx_ba_asked);
		/* The request goes the way of the TID's frames, behind those the
		 * bus layer still has, and mac80211 waits a second for the answer.
		 * Without a session they go out one by one: more than a second's
		 * worth is easily there, and then no request is ever in time. */
		smac_tx_drain(s, params->tid, false);
		/* the first frame mac80211 will give us under the agreement;
		 * it holds that TID's frames back until TX_OPERATIONAL */
		ss->tx_ssn[params->tid] = params->ssn;
		return IEEE80211_AMPDU_TX_START_IMMEDIATE;
	case IEEE80211_AMPDU_TX_OPERATIONAL: {
		struct aicfw_ba_tx_add_req req = {
			.sta_idx = ss->fw_idx,
			.tid = params->tid,
			.ssn = ss->tx_ssn[params->tid],
			.bufsz = params->buf_size,
		};
		u32 idx = AICFW_NONE;
		int err;

		if (!ss->datapath)
			return 0;
		err = smac_fw_req(s, AICFW_BA_TX_ADD_REQ, &req, sizeof(req), &idx);
		smac_dbg("tx ba: tid %u ssn %u buf %u: %d, firmware agreement %u\n", params->tid,
			 ss->tx_ssn[params->tid], params->buf_size, err, idx);
		/* without the firmware's agreement the frames go out one by one,
		 * which the peer's side of the session takes just as well */
		return 0;
	}
	case IEEE80211_AMPDU_TX_STOP_CONT:
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT: {
		struct aicfw_ba_req req = { .sta_idx = ss->fw_idx, .tid = params->tid };
		u32 idx = AICFW_NONE;
		int err = -ENODEV;
		bool again = test_and_clear_bit(params->tid, &ss->tx_ba_again) &&
			     params->action == IEEE80211_AMPDU_TX_STOP_CONT && ss->datapath;

		/* For a new key: what is queued goes out in A-MPDUs still, and no
		 * new frame before the session is there again (smac_wake_tx_queue()). */
		if (again)
			smac_tx_drain(s, params->tid, true);
		if (ss->datapath && s->vif_idx != 0xff)
			err = smac_fw_req(s, AICFW_BA_TX_DEL_REQ, &req, sizeof(req), &idx);
		smac_dbg("tx ba stop: tid %u: %d, firmware agreement 0x%x\n", params->tid, err, idx);
		ss->tx_ba_holdoff = jiffies + 5 * HZ;
		if (again) {
			ss->tx_hold_until = jiffies + HZ;
			set_bit(params->tid, &ss->tx_hold);
		}
		clear_bit(params->tid, &ss->tx_ba_asked);
		if (params->action == IEEE80211_AMPDU_TX_STOP_CONT)
			ieee80211_stop_tx_ba_cb_irqsafe(vif, params->sta->addr, params->tid);
		return 0;
	}
	default:
		return -EOPNOTSUPP;
	}
}

static void smac_sw_scan_start(struct ieee80211_hw *hw, struct ieee80211_vif *vif, const u8 *mac_addr)
{
	struct aic_smac *s = hw_to_smac(hw);

	smac_dbg("scan start\n");
	s->scanning = true;
	smac_ps_update(s);
}

static void smac_sw_scan_complete(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct aic_smac *s = hw_to_smac(hw);

	s->scanning = false;
	smac_ps_update(s);
	smac_dbg("scan complete: rx %lu (dropped %lu, flagged not successful %lu) tx %lu (acked %lu, not %lu, too long %lu)\n",
		 s->rx_frames, s->rx_dropped, s->rx_unsuccessful, s->tx_frames, s->tx_acked, s->tx_noack,
		 s->tx_too_long);
}

/* ---- TX ---- */

/* Report a frame that was waiting for its confirmation back to mac80211.
 * skb still has our header pushed in front. */
static void smac_tx_done(struct aic_smac *s, struct sk_buff *skb, bool acked)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);

	skb_pull(skb, sizeof(struct rwnx_txhdr));
	ieee80211_tx_info_clear_status(info);
	if (acked) {
		info->flags |= IEEE80211_TX_STAT_ACK;
		s->tx_acked++;
	} else if (info->flags & IEEE80211_TX_CTL_NO_ACK) {
		info->flags |= IEEE80211_TX_STAT_NOACK_TRANSMITTED;
	} else {
		s->tx_noack++;
	}
	ieee80211_tx_status_ni(s->hw, skb);
}

/* With s->lock held: one frame fewer is pending; true if the queues should
 * be woken. */
static bool smac_tx_unpend(struct aic_smac *s, struct sk_buff *skb)
{
	__skb_unlink(skb, &s->pending);
	if (skb_queue_empty(&s->pending))
		wake_up(&s->flushed);
	if (s->queues_stopped && skb_queue_len(&s->pending) <= SMAC_WAKE_PENDING) {
		s->queues_stopped = false;
		return true;
	}
	return false;
}

/* What the bus layer still has of an access category: it queues by TID. */
static u32 smac_tx_backlog(struct aic_smac *s, unsigned int ac)
{
	static const u8 tids[IEEE80211_NUM_ACS][2] = {
		[IEEE80211_AC_VO] = { 6, 7 }, [IEEE80211_AC_VI] = { 4, 5 },
		[IEEE80211_AC_BE] = { 0, 3 }, [IEEE80211_AC_BK] = { 1, 2 },
	};
	struct sk_buff_head *q = s->rwnx_hw->sdiodev->tx_priv->txq.queuelist;

	return skb_queue_len_lockless(&q[tids[ac][0]]) + skb_queue_len_lockless(&q[tids[ac][1]]);
}

/*
 * A frame went to the bus layer. When that has enough of the access category,
 * mac80211 keeps the next ones, where TCP sees them, where flows get their
 * turns, and where a management frame does not wait behind them. Without this
 * up to 645 were seen waiting (60 ms) and nobody knew of them.
 */
static void smac_tx_full(struct aic_smac *s, unsigned int ac)
{
	u32 high = READ_ONCE(aic_smac_tx_high);

	if (!high || smac_tx_backlog(s, ac) < high)
		return;
	spin_lock_bh(&s->lock);
	set_bit(ac, &s->tx_full);
	smp_mb();	/* pairs with aic_smac_tx_room(): it sees the bit, or we see the room */
	if (smac_tx_backlog(s, ac) >= high) {
		ieee80211_stop_queue(s->hw, ac);
		s->tx_stops++;
	} else {
		clear_bit(ac, &s->tx_full);
	}
	spin_unlock_bh(&s->lock);
}

static void smac_tx_turns(struct aic_smac *s, unsigned int ac);

static void smac_tx_wake(struct work_struct *work)
{
	struct aic_smac *s = container_of(work, struct aic_smac, tx_wake);
	unsigned long full = READ_ONCE(s->tx_full);
	bool woken;
	int ac;

	for_each_set_bit(ac, &full, IEEE80211_NUM_ACS) {
		if (smac_tx_backlog(s, ac) > READ_ONCE(aic_smac_tx_low))
			continue;
		spin_lock_bh(&s->lock);
		/* with queues_stopped they all wait for confirmations, and are
		 * all woken after that */
		woken = test_and_clear_bit(ac, &s->tx_full) && !s->queues_stopped && s->registered;
		if (woken)
			ieee80211_wake_queue(s->hw, ac);
		spin_unlock_bh(&s->lock);
		/* (mac80211 wakes only who was there when it stopped) */
		if (woken)
			smac_tx_turns(s, ac);
	}
}

/*
 * The bus thread has taken a frame out of its queue. Waking mac80211 means
 * that it encrypts the next frames where it is woken, in a tasklet. Woken from
 * here, in the bus thread, the chip waited for that: on the board the uplink
 * was a sixth slower than with a workqueue.
 */
void aic_smac_tx_room(struct rwnx_hw *rwnx_hw)
{
	struct aic_smac *s = rwnx_hw->smac;
	unsigned long full;
	int ac;

	if (!s)
		return;
	smp_mb();	/* the frame is out before we look: smac_tx_full() */
	full = READ_ONCE(s->tx_full);
	for_each_set_bit(ac, &full, IEEE80211_NUM_ACS) {
		if (smac_tx_backlog(s, ac) > READ_ONCE(aic_smac_tx_low))
			continue;
		queue_work(system_unbound_wq, &s->tx_wake);
		return;
	}
}

/*
 * A new pairwise key ends the Block Ack sessions at the access point, and
 * nobody tells us. Its mac80211 tears them down as it replaces a key that is
 * in hardware (ieee80211_pairwise_rekey()), but marks the old key as unusable
 * first, so that its own DELBA is dropped on the way out. Ours leaves the
 * sessions alone when the key is not in the chip (all but CCMP), and does not call
 * the driver. The firmware would go on aggregating, and the access point take
 * the frames without putting them into order any more: 4 of 10 TCP segments
 * out of order until the next association.
 *
 * The first frame under a key has the packet number 1. When one comes by
 * while there are sessions, they are ended (TX_STOP_CONT in
 * smac_ampdu_action()) and asked for again (smac_wake_tx_queue()), but only
 * SMAC_BA_RENEW_DELAY later. An access point may give the new session the number of
 * the old one, and clears that number's state out 200 ms after the old one
 * ended: a session set up in between is there, answers, and puts nothing into
 * order. The access point ends the old one
 * when it installs the key, up to 150 ms after us.
 */
static bool smac_first_under_key(struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	unsigned int hdrlen = ieee80211_hdrlen(hdr->frame_control);
	const u8 *iv = skb->data + hdrlen;	/* CCMP, GCMP: PN0 PN1 0 key PN2 PN3 PN4 PN5 */

	return ieee80211_has_protected(hdr->frame_control) && skb_headlen(skb) >= hdrlen + 8 &&
	       (iv[3] & BIT(5)) && iv[0] == 1 && !iv[1] && !get_unaligned((const u32 *)(iv + 4));
}

static void smac_tx_ba_renew(struct ieee80211_sta *sta, struct smac_sta *ss)
{
	unsigned long asked = READ_ONCE(ss->tx_ba_asked);
	int tid;

	for_each_set_bit(tid, &asked, IEEE80211_NUM_TIDS) {
		int err;

		set_bit(tid, &ss->tx_ba_again);
		err = ieee80211_stop_tx_ba_session(sta, tid);
		if (err)
			clear_bit(tid, &ss->tx_ba_again);
		smac_dbg("new pairwise key: tx ba of tid %d to be set up again: %d\n", tid, err);
	}
}

/*
 * A frame goes to the bus layer the way the FullMAC driver hands it over:
 * struct rwnx_txhdr in front of the frame, its sw_hdr describing the frame to
 * the firmware (hostdesc). TXU_CNTRL_MGMT selects the firmware path that sends
 * the frame as it is.
 *
 * The bus layer frees what it is given once the bytes are in its aggregation
 * buffer, or when it drops the frame, and tells nobody. So it gets a copy.
 * mac80211's own skb is returned at once when no TX status is wanted;
 * otherwise it waits in s->pending, registered in the host's confirmation
 * table (hostid bit 31 makes the firmware confirm the frame), until
 * aic_smac_tx_cfm() or the sweep takes it out again.
 */
static void smac_tx(struct ieee80211_hw *hw, struct ieee80211_tx_control *control, struct sk_buff *skb)
{
	struct aic_smac *s = hw_to_smac(hw);
	struct rwnx_hw *rwnx_hw = s->rwnx_hw;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct sk_buff *stale = NULL, *out;
	struct rwnx_sw_txhdr *sw;
	struct rwnx_txhdr *txhdr;
	struct smac_sta *ss = control->sta ? (struct smac_sta *)control->sta->drv_priv : NULL;
	unsigned int frame_len = skb->len;
	/* mac80211: queue 0 is VO */
	unsigned int ac = min_t(u16, skb_get_queue_mapping(skb), 3);
	bool need_cfm, datapath, plain, copy;

	if (!s->running || s->vif_idx == 0xff || frame_len < 10)
		goto drop;
	/* mac80211 takes big packets apart (smac_add_interface()): one that comes whole is a
	 * fault, and longer than anything the length fields here can say */
	if (WARN_ON_ONCE(skb_is_gso(skb)))
		goto drop;
	/* the chip is to encrypt it, and adds the MIC */
	plain = info->control.hw_key && ieee80211_has_protected(hdr->frame_control);
	if (frame_len + (plain ? IEEE80211_CCMP_MIC_LEN : 0) > smac_max_frame(s)) {
		/* a longer one does not get through, and nothing says so */
		s->tx_too_long++;
		goto drop;
	}

	/*
	 * The firmware's data path, for data frames with a payload to a
	 * station its UMAC knows: the station's rate-control table instead
	 * of a fixed rate, and aggregation under a Block Ack agreement. The
	 * magic in eth_src_addr tells the firmware (fw/src/softmac.rs) that
	 * the frame is complete: no header, sequence number or security
	 * header from it.
	 *
	 * EAPOL goes the same way. On the management path the LMAC gives a
	 * frame a sequence number of its own; mac80211 has numbered it within
	 * its TID, so with a Block Ack agreement on that TID the peer would
	 * get a frame from outside its window (a PTK rekey request on the
	 * board got no answer), and the firmware's own window would keep a
	 * slot for a number it never sees sent.
	 */
	datapath = ss && ss->datapath && ieee80211_is_data_present(hdr->frame_control);
	/* On the fast path the header says "protected" from the time it was made, and
	 * leaves the encryption to the chip. A frame that has waited until the chip has no
	 * key any more (a rekey that ended in software, a key that went) is in the clear. */
	if ((info->control.flags & IEEE80211_TX_CTRL_FAST_XMIT) && !plain &&
	    ieee80211_has_protected(hdr->frame_control)) {
		s->tx_no_key++;
		goto drop;
	}
	if (plain && !datapath)
		goto drop;		/* any other way it would go out in the clear */
	if (ss && ss->tx_ba_asked && smac_first_under_key(skb)) {
		ss->tx_ba_renew_at = jiffies + SMAC_BA_RENEW_DELAY;
		set_bit(0, &ss->tx_ba_renew);
		smac_dbg("new pairwise key\n");
	} else if (ss && ss->tx_ba_renew && time_after_eq(jiffies, ss->tx_ba_renew_at) &&
		   test_and_clear_bit(0, &ss->tx_ba_renew)) {
		smac_tx_ba_renew(control->sta, ss);
	}

	need_cfm = (!aic_smac_txrate && !datapath) || !ieee80211_is_data(hdr->frame_control) ||
		   (info->flags & IEEE80211_TX_CTL_REQ_TX_STATUS) ||
		   (info->control.flags & IEEE80211_TX_CTRL_PORT_CTRL_PROTO);
	if (need_cfm && skb_headroom(skb) < sizeof(*txhdr))
		goto drop;

	/* The bus layer copies the frame for the chip, puts its pieces together and makes its
	 * checksum on the way (patches/0007, hw->netdev_features), and frees it. One that
	 * mac80211 wants back it gets as a copy. The others leave their socket here, as they
	 * did when all were copied: else TCP waits for the bus, by its limit on what is
	 * queued below it, and the uplink was 120 Mbit/s instead of 134. */
	copy = need_cfm || skb_headroom(skb) < sizeof(*txhdr);
	sw = kmem_cache_zalloc(rwnx_hw->sw_txhdr_cache, GFP_ATOMIC);
	out = copy ? dev_alloc_skb(sizeof(*txhdr) + frame_len) : skb;
	if (!sw || !out) {
		if (sw)
			kmem_cache_free(rwnx_hw->sw_txhdr_cache, sw);
		if (copy)
			dev_kfree_skb_any(out);
		goto drop;
	}
	if (copy) {
		skb_reserve(out, sizeof(*txhdr));
		skb_copy_and_csum_dev(skb, skb_put(out, frame_len));
		out->priority = skb->priority;
	} else {
		skb_orphan(skb);
	}

	txhdr = skb_push(out, sizeof(*txhdr));
	txhdr->sw_hdr = sw;
	txhdr->hw_hdr.cfm.status.value = 0;

	sw->rwnx_vif = &s->txvif;
	sw->skb = out;
	sw->frame_len = frame_len;
	sw->headroom = sizeof(*txhdr);
	sw->need_cfm = 0;		/* the bus layer frees it by itself */
	sw->desc.host.packet_len = frame_len;
	sw->desc.host.vif_idx = s->vif_idx;
	sw->desc.host.staid = 0xff;
	sw->desc.host.tid = 0xff;
	sw->desc.host.ac = 3 - ac;	/* firmware: access category 0 is BK */
	sw->desc.host.flags = TXU_CNTRL_MGMT;
	if (datapath) {
		u32 magic = plain ? AICFW_TX_PLAIN_MAGIC : AICFW_TX_RAW_MAGIC;

		sw->desc.host.staid = ss->fw_idx;
		sw->desc.host.flags = 0;
		memcpy(&sw->desc.host.eth_src_addr, &magic, sizeof(magic));
		if (plain) {
			u16 generation = READ_ONCE(s->key_generation[ss->fw_idx % SMAC_KEY_STATIONS]);

			memcpy((u8 *)&sw->desc.host.eth_src_addr + sizeof(magic), &generation, sizeof(generation));
		}
		if (ieee80211_is_data_qos(hdr->frame_control)) {
			u8 tid = ieee80211_get_tid(hdr);

			/* the firmware keeps the frame's own sequence number and
			 * looks for a Block Ack agreement of this TID */
			sw->desc.host.tid = tid;
			/* a session is asked for by ordinary traffic, not by a handshake */
			if (aic_smac_tx_ampdu && time_after_eq(jiffies, ss->tx_ba_holdoff) &&
			    !(info->control.flags & IEEE80211_TX_CTRL_PORT_CTRL_PROTO) &&
			    !test_and_set_bit(tid, &ss->tx_ba_asked) &&
			    ieee80211_start_tx_ba_session(control->sta, tid, 0)) {
				clear_bit(tid, &ss->tx_ba_asked);
				ss->tx_ba_holdoff = jiffies + HZ;
			}
		}
	}
	if (info->flags & (IEEE80211_TX_CTL_SEND_AFTER_DTIM | IEEE80211_TX_CTL_NO_PS_BUFFER)) {
		__le16 marks = cpu_to_le16((info->flags & IEEE80211_TX_CTL_SEND_AFTER_DTIM ? AICFW_TX_AFTER_DTIM : 0) |
					   (info->flags & IEEE80211_TX_CTL_NO_PS_BUFFER ? AICFW_TX_THOUGH_ASLEEP : 0));

		memcpy(&sw->desc.host.eth_dest_addr, &marks, sizeof(marks));
	}
	s->tx_frames++;

	if (!need_cfm) {
		sw->desc.host.hostid = datapath ? 0 : BIT(30) | (aic_smac_txrate & 0x387f);
		aicwf_frame_tx((void *)rwnx_hw->sdiodev, out);
		smac_tx_full(s, ac);
		if (copy)
			ieee80211_free_txskb(hw, skb);
		return;
	}

	/* Our header goes on mac80211's skb too, unused: it keeps the frame at
	 * the same offset in everything that is registered in the host's
	 * confirmation table, as the bus layer's own users of that table have it. */
	txhdr = skb_push(skb, sizeof(*txhdr));
	memset(txhdr, 0, sizeof(*txhdr));

	spin_lock_bh(&rwnx_hw->tx_lock);
	spin_lock(&s->lock);
	smac_tx_cb(skb)->idx = rwnx_hw->sdio_env.txdesc_free_idx[0];
	smac_tx_cb(skb)->slot = smac_tx_cb(skb)->idx % SDIO_TXDESC_CNT;
	smac_tx_cb(skb)->stamp = jiffies;
	/* the table wraps without looking: whatever still sits in this slot
	 * has lost its confirmation */
	stale = (struct sk_buff *)rwnx_hw->sdio_env.tx_host_id[0][smac_tx_cb(skb)->slot];
	if (stale)
		smac_tx_unpend(s, stale);
	sw->desc.host.hostid = BIT(31) | rwnx_hw->sdio_env.txdesc_free_idx[0];
	aicwf_sdio_host_txdesc_push(&rwnx_hw->sdio_env, 0, (long)skb);
	__skb_queue_tail(&s->pending, skb);
	if (skb_queue_len(&s->pending) >= SMAC_MAX_PENDING && !s->queues_stopped) {
		s->queues_stopped = true;
		ieee80211_stop_queues(hw);
	}
	spin_unlock(&s->lock);
	aicwf_frame_tx((void *)rwnx_hw->sdiodev, out);
	spin_unlock_bh(&rwnx_hw->tx_lock);
	smac_tx_full(s, ac);

	if (stale)
		smac_tx_done(s, stale, false);
	schedule_delayed_work(&s->sweep, SMAC_CFM_TIMEOUT);
	return;

drop:
	ieee80211_free_txskb(hw, skb);
}

/*
 * mac80211 has frames for us. After a session was ended for a new key this is
 * how it says that the old one is gone: ask for the new one, and take no frame
 * of the TID until mac80211 has stopped it for that (TX_START, which clears
 * tx_hold). It wakes the queue again when the session is up or has failed.
 */
static bool smac_tx_held(struct ieee80211_txq *txq)
{
	struct smac_sta *ss = txq->sta ? (struct smac_sta *)txq->sta->drv_priv : NULL;
	int err;

	if (!ss || txq->tid >= IEEE80211_NUM_TIDS || !test_bit(txq->tid, &ss->tx_hold))
		return false;
	/* -EAGAIN: the old one is not gone yet, or the new one asked for */
	err = time_before(jiffies, ss->tx_hold_until) ?
	      ieee80211_start_tx_ba_session(txq->sta, txq->tid, 0) : -ETIMEDOUT;
	if (!err || err == -EAGAIN)
		return true;
	clear_bit(txq->tid, &ss->tx_hold);
	smac_dbg("tx ba: tid %u not asked for again: %d\n", txq->tid, err);
	return false;
}

/*
 * The frames of an access category, by turns: SMAC_TX_TURN of a station's, then the
 * next one's. When the queue stops, the turn stops where it is, and the next one
 * begins with who is behind. (mac80211's own ieee80211_handle_wake_tx_queue() goes on
 * through all the others, who get nothing any more, and so begins with the same
 * station each time: one client of an access point got 8 Mbit/s beside another's 132,
 * and its pings waited for 7 s.) A turn is what a queue takes when it is woken
 * (smac_tx_high less smac_tx_low): with half of that the A-MPDUs were short, and two
 * clients had 90 Mbit/s together where one alone has 135.
 */
#define SMAC_TX_TURN		32

static void smac_tx_turns(struct aic_smac *s, unsigned int ac)
{
	struct ieee80211_hw *hw = s->hw;
	struct ieee80211_txq *txq;
	bool more;

	rcu_read_lock();
	spin_lock_bh(&s->turns);
	do {
		more = false;
		ieee80211_txq_schedule_start(hw, ac);
		while (!ieee80211_queue_stopped(hw, ac) && (txq = ieee80211_next_txq(hw, ac))) {
			struct ieee80211_tx_control control = { .sta = txq->sta };
			struct sk_buff *skb = NULL;
			unsigned int n;

			/* (of a queue that has stopped it takes none, but notes that
			 * this one is to be woken with it) */
			for (n = 0; !smac_tx_held(txq) &&
				    (n < SMAC_TX_TURN || ieee80211_queue_stopped(hw, ac)); n++) {
				skb = ieee80211_tx_dequeue(hw, txq);
				if (!skb)
					break;
				smac_tx(hw, &control, skb);
			}
			more |= !!skb;
			ieee80211_return_txq(hw, txq, false);
		}
		ieee80211_txq_schedule_end(hw, ac);
	} while (more && !ieee80211_queue_stopped(hw, ac));
	spin_unlock_bh(&s->turns);
	rcu_read_unlock();
}

static void smac_wake_tx_queue(struct ieee80211_hw *hw, struct ieee80211_txq *txq)
{
	smac_tx_turns(hw_to_smac(hw), txq->ac);
}

/*
 * The firmware confirmed a frame: used_idx is the index we put in its hostid,
 * status the firmware's status word. Called from the bus RX thread.
 *
 * Invariant: a non-zero entry of sdio_env.tx_host_id[0][] is an skb on
 * s->pending. Entries are set (smac_tx), replaced (smac_tx, a stale one),
 * and cleared (here, the sweep, unregister) only with rwnx_hw->tx_lock and
 * s->lock held, and whoever clears one owns the skb from then on. So a
 * confirmation that races with the sweep finds either the frame or an empty
 * slot, never a frame that is being reported elsewhere.
 */
void aic_smac_tx_cfm(struct rwnx_hw *rwnx_hw, u32 used_idx, u32 status_word)
{
	struct aic_smac *s = rwnx_hw->smac;
	u32 slot = used_idx % SDIO_TXDESC_CNT;
	union rwnx_hw_txstatus status = { .value = status_word };
	struct sk_buff *skb;
	bool wake = false;

	if (!s)
		return;

	spin_lock_bh(&rwnx_hw->tx_lock);
	spin_lock(&s->lock);
	skb = (struct sk_buff *)rwnx_hw->sdio_env.tx_host_id[0][slot];
	if (skb) {
		rwnx_hw->sdio_env.tx_host_id[0][slot] = 0;
		wake = smac_tx_unpend(s, skb);
	}
	spin_unlock(&s->lock);
	spin_unlock_bh(&rwnx_hw->tx_lock);

	if (!skb) {
		smac_dbg("tx cfm for an empty slot: index 0x%x status 0x%x\n", used_idx, status_word);
		return;
	}
	smac_dbg("tx cfm: index 0x%x (queued as 0x%x) status 0x%x fc %04x\n", used_idx,
		 smac_tx_cb(skb)->idx, status_word,
		 le16_to_cpu(((struct ieee80211_hdr *)(skb->data + sizeof(struct rwnx_txhdr)))->frame_control));

	smac_tx_done(s, skb, status.acknowledged);
	if (wake)
		ieee80211_wake_queues(s->hw);
}

/* Frames whose confirmation did not come: take them out of the host's table
 * and report them unacknowledged. */
static void smac_tx_sweep(struct work_struct *work)
{
	struct aic_smac *s = container_of(work, struct aic_smac, sweep.work);
	struct rwnx_hw *rwnx_hw = s->rwnx_hw;
	struct sk_buff_head dead;
	struct sk_buff *skb, *tmp;
	bool wake = false, more;

	__skb_queue_head_init(&dead);
	spin_lock_bh(&rwnx_hw->tx_lock);
	spin_lock(&s->lock);
	skb_queue_walk_safe(&s->pending, skb, tmp) {
		u32 slot = smac_tx_cb(skb)->slot;

		if (time_before(jiffies, smac_tx_cb(skb)->stamp + SMAC_CFM_TIMEOUT))
			break;		/* queued in order: the rest is younger */
		if ((struct sk_buff *)rwnx_hw->sdio_env.tx_host_id[0][slot] == skb)
			rwnx_hw->sdio_env.tx_host_id[0][slot] = 0;
		wake |= smac_tx_unpend(s, skb);
		__skb_queue_tail(&dead, skb);
	}
	more = !skb_queue_empty(&s->pending);
	spin_unlock(&s->lock);
	spin_unlock_bh(&rwnx_hw->tx_lock);

	while ((skb = __skb_dequeue(&dead))) {
		smac_dbg("tx: no confirmation for a frame (fc %04x)\n",
			 le16_to_cpu(((struct ieee80211_hdr *)(skb->data + sizeof(struct rwnx_txhdr)))->frame_control));
		smac_tx_done(s, skb, false);
	}
	if (wake)
		ieee80211_wake_queues(s->hw);
	if (more)
		schedule_delayed_work(&s->sweep, SMAC_CFM_TIMEOUT / 2);
}

/* How long mac80211 is kept waiting in flush(): a management frame's
 * confirmation comes within a few milliseconds when the peer answers, and a
 * frame that gets none is the sweep's (SMAC_CFM_TIMEOUT). */
#define SMAC_FLUSH_TIMEOUT	msecs_to_jiffies(100)

/*
 * mac80211 wants what it has handed over to be on the air before it goes on:
 * above all a deauthentication, before it takes the station, the keys and
 * the channel away behind it. What can be waited for is the confirmations of
 * the frames that get one (s->pending), every management frame among them; a
 * data frame on the firmware's data path has none. Nothing can be taken back
 * from the firmware, so there is nothing to do when frames are to be dropped.
 */
static bool aic_smac_flush = true;
module_param_named(smac_flush, aic_smac_flush, bool, 0644);
MODULE_PARM_DESC(smac_flush, "SoftMAC: flush waits for the confirmations of the frames handed to the firmware (default 1)");

static void smac_flush(struct ieee80211_hw *hw, struct ieee80211_vif *vif, u32 queues, bool drop)
{
	struct aic_smac *s = hw_to_smac(hw);
	unsigned long start, left;

	s->flushes++;
	if (drop || !s->running || !aic_smac_flush || skb_queue_empty_lockless(&s->pending))
		return;
	s->flushes_waited++;
	start = jiffies;
	left = wait_event_timeout(s->flushed, skb_queue_empty_lockless(&s->pending), SMAC_FLUSH_TIMEOUT);
	s->flush_wait_ms += jiffies_to_msecs(jiffies - start);
	if (!left) {
		s->flushes_timed_out++;
		smac_dbg("flush: %u frames still without a confirmation\n", skb_queue_len(&s->pending));
	}
}

/* ---- RX ---- */

static void smac_rx_rate(struct hw_rxhdr *rxhdr, struct ieee80211_rx_status *st)
{
	struct rx_vector_1 *v = &rxhdr->hwvect.rx_vect1;
	int idx;

	switch (v->ch_bw) {
	case 1:
		st->bw = RATE_INFO_BW_40;
		break;
	case 2:
		st->bw = RATE_INFO_BW_80;
		break;
	default:
		st->bw = RATE_INFO_BW_20;
		break;
	}

	switch (v->format_mod) {
	case FORMATMOD_HT_MF:
	case FORMATMOD_HT_GF:
		if (v->ht.mcs > 76)
			break;
		st->encoding = RX_ENC_HT;
		st->rate_idx = v->ht.mcs;
		if (v->ht.short_gi)
			st->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		return;
	case FORMATMOD_VHT:
		if (v->vht.mcs > 9)
			break;
		st->encoding = RX_ENC_VHT;
		st->rate_idx = v->vht.mcs;
		st->nss = v->vht.nss + 1;
		if (v->vht.short_gi)
			st->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		return;
	case FORMATMOD_HE_SU:
	case FORMATMOD_HE_MU:
	case FORMATMOD_HE_ER:
	case FORMATMOD_HE_TB:
		if (v->he.mcs > 11)
			break;
		st->encoding = RX_ENC_HE;
		st->rate_idx = v->he.mcs;
		st->nss = v->he.nss + 1;
		st->he_gi = min_t(u8, v->he.gi_type, NL80211_RATE_INFO_HE_GI_3_2);
		return;
	default:
		break;
	}

	/* non-HT, or something we could not make sense of */
	st->encoding = RX_ENC_LEGACY;
	st->bw = RATE_INFO_BW_20;
	idx = legrates_lut[v->leg_rate].idx;
	if (idx < 0)
		idx = st->band == NL80211_BAND_5GHZ ? 4 : 0;
	if (st->band == NL80211_BAND_5GHZ)
		idx = idx >= 4 ? idx - 4 : 0;	/* the 5 GHz table has no CCK rates */
	st->rate_idx = idx;
}

/* Does the length the firmware reports include the FCS? Checked on the first
 * frames by computing it; then the answer is kept. */
static bool smac_rx_has_fcs(struct aic_smac *s, const u8 *frame, int len)
{
	if (s->fcs_included < 0 && len > 14) {
		u32 crc = ~crc32_le(~0, frame, len - 4);

		if (crc == get_unaligned_le32(frame + len - 4))
			s->fcs_votes_yes++;
		else
			s->fcs_votes_no++;
		if (s->fcs_votes_yes + s->fcs_votes_no >= 32) {
			s->fcs_included = s->fcs_votes_yes > s->fcs_votes_no;
			pr_info("aic_smac: received length %s the FCS (%d of %d frames end in their CRC)\n",
				s->fcs_included ? "includes" : "does not include",
				s->fcs_votes_yes, s->fcs_votes_yes + s->fcs_votes_no);
		} else {
			return crc == get_unaligned_le32(frame + len - 4);
		}
	}
	return s->fcs_included > 0;
}

/* smac_rx_rates: one received frame. */
static void smac_rx_seen(struct aic_smac *s, const u8 *frame, const struct ieee80211_rx_status *st)
{
	const struct ieee80211_hdr *hdr = (const struct ieee80211_hdr *)frame;
	struct smac_rx_seen *r = &s->rx_seen;
	u16 sn, ahead;
	int w;

	if (st->encoding != RX_ENC_HE || !ieee80211_is_data_qos(hdr->frame_control) ||
	    !ieee80211_is_data_present(hdr->frame_control) || is_multicast_ether_addr(hdr->addr1) ||
	    (*ieee80211_get_qos_ctl((struct ieee80211_hdr *)hdr) & IEEE80211_QOS_CTL_TID_MASK))
		return;
	w = st->bw == RATE_INFO_BW_80 ? 2 : st->bw == RATE_INFO_BW_40 ? 1 : 0;
	r->frames[w][st->rate_idx]++;
	if (ieee80211_has_retry(hdr->frame_control))
		r->retried[w][st->rate_idx]++;
	sn = IEEE80211_SEQ_TO_SN(le16_to_cpu(hdr->seq_ctrl));
	ahead = ieee80211_sn_sub(sn, r->last);
	if (!r->any || ahead == 0) {
		r->twice += r->any;
		r->any = true;
		r->last = sn;
	} else if (ahead < 2048) {
		r->fresh++;
		r->missing += ahead - 1;
		r->last = sn;
	} else {
		r->filled++;
	}
}

/*
 * Received frames go to mac80211 in batches, from a NAPI poll, as in any driver
 * that wants GRO: the bus layer reads up to 32 KB from the chip at a time, some
 * twenty frames, and the network stack can take the TCP segments among them as
 * one. One by one TCP acknowledged every second of them, and the
 * acknowledgements took the downlink's time on the air and on the bus.
 *
 */
/* As many frames may wait; the bus thread waits for room, as it did for
 * mac80211 when it called that itself. */
#define SMAC_RX_BACKLOG		256

/* What a frame that the chip decrypted brings along to the poll: which key, and how many
 * of that key's kind had gone by then. */
#define SMAC_MARK_SLOT		0x3f
static u32 smac_key_mark(struct aic_smac *s, unsigned int slot)
{
	return READ_ONCE(s->key_epoch[slot % SMAC_KEY_SLOTS]) << 6 | slot;
}

static int smac_poll(struct napi_struct *napi, int budget)
{
	struct aic_smac *s = container_of(napi, struct aic_smac, napi);
	struct sk_buff *skb;
	int n = 0;

	s->rx_polls++;
	while (n < budget && (skb = skb_dequeue(&s->rxq))) {
		struct ieee80211_rx_status *st = IEEE80211_SKB_RXCB(skb);

		n++;
		if (!READ_ONCE(s->running)) {	/* mac80211 takes none then */
			dev_kfree_skb_any(skb);
			continue;
		}
		if (st->flag & RX_FLAG_DECRYPTED) {
			unsigned int slot = skb->mark & SMAC_MARK_SLOT;

			/* The key is gone, or a chip that has been given up may still
			 * have one that is. Whoever changes the key waits for this
			 * poll: smac_key_remove(). */
			if (skb->mark != smac_key_mark(s, slot) || smac_fw_dead(s)) {
				s->rx_stale_key++;
				dev_kfree_skb_any(skb);
				continue;
			}
			skb->mark = 0;		/* the network stack's from here on */
			s->rx_decrypted++;
		}
		ieee80211_rx_napi(s->hw, NULL, skb, napi);
	}
	if (n < budget && napi_complete_done(napi, n) && !skb_queue_empty_lockless(&s->rxq))
		napi_schedule(napi);
	return n;
}

/* The bus thread is through with what it has read in one go. */
void aic_smac_rx_done(struct rwnx_hw *rwnx_hw)
{
	struct aic_smac *s = rwnx_hw->smac;

	if (!s || skb_queue_empty_lockless(&s->rxq))
		return;
	mutex_lock(&s->rx_lock);
	if (READ_ONCE(s->running)) {
		local_bh_disable();
		napi_schedule(&s->napi);
		local_bh_enable();	/* the poll runs here, unless it has to be ksoftirqd's */
	}
	while (READ_ONCE(s->running) && skb_queue_len_lockless(&s->rxq) > SMAC_RX_BACKLOG) {
		s->rx_waits++;
		usleep_range(100, 200);
	}
	mutex_unlock(&s->rx_lock);
}

/* With running off: nothing is on its way to mac80211 any more. */
static void smac_rx_stop(struct aic_smac *s)
{
	mutex_lock(&s->rx_lock);
	napi_synchronize(&s->napi);
	skb_queue_purge(&s->rxq);
	mutex_unlock(&s->rx_lock);
}

/* One received data packet from the bus layer: struct hw_rxhdr, 4 bytes, the
 * 802.11 frame. With the RX hook in the firmware every frame arrives raw.
 * Called from the bus RX thread; skb is ours. */
void aic_smac_rx(struct rwnx_hw *rwnx_hw, struct sk_buff *skb)
{
	struct aic_smac *s = rwnx_hw->smac;
	struct hw_rxhdr *rxhdr = (struct hw_rxhdr *)skb->data;
	struct ieee80211_rx_status *st;
	struct hw_rxhdr hdr;
	unsigned long flags;
	bool queued;
	u32 status;
	u16 len;

	if (!s || !s->running || skb->len < SMAC_RX_FRAME_OFFSET + 10)
		goto drop;
	hdr = *rxhdr;		/* the status below goes into skb->cb, but be safe about aliasing */
	len = hdr.hwvect.len;
	if (len < 10 || skb->len < SMAC_RX_FRAME_OFFSET + len) {
		if (s->rx_short++ < 8)
			smac_dbg("rx short: frame length %u, %u bytes from the bus\n", len, skb->len);
		goto drop;
	}
	/*
	 * "Not successful" also covers a protected frame the hardware had no
	 * key for (decryption status all ones), which is exactly what we want
	 * to see: only frames with a PHY or FCS error go.
	 *
	 * The status word is tested by bit, not through struct hw_vect: this
	 * firmware's decryption status is five bits wide (2..6), and the
	 * vendor header still names bits 5 and 6 rx_fifo_oflow and undef_err.
	 */
	status = get_unaligned_le32(skb->data + SMAC_RX_STATUS_OFFSET);
	if (!(status & SMAC_RX_STATUS_SUCCESS)) {
		if (s->rx_unsuccessful++ < 8)
			smac_dbg("rx not successful: status 0x%08x len %u fc %02x%02x\n", status, len,
				 skb->data[SMAC_RX_FRAME_OFFSET + 1], skb->data[SMAC_RX_FRAME_OFFSET]);
		if (status & SMAC_RX_STATUS_PHY_ERR)
			s->rx_phy_err++;
		if (status & SMAC_RX_STATUS_FCS_ERR) {
			s->rx_fcs_err++;
			s->rx_seen.fcs++;
		}
		if (status & (SMAC_RX_STATUS_PHY_ERR | SMAC_RX_STATUS_FCS_ERR))
			goto drop;
	}

	skb_pull(skb, SMAC_RX_FRAME_OFFSET);
	skb_trim(skb, len);
	if (smac_rx_has_fcs(s, skb->data, skb->len))
		skb_trim(skb, skb->len - 4);

	if (unlikely(aic_smac_rx_trace > 0) && skb->len >= 26 && (skb->data[0] & 0x0c) == 0x08) {
		const u8 *f = skb->data;

		aic_smac_rx_trace--;
		pr_info("aic_smac: rx trace: len %u ampdu %u.%u status 0x%08x fc %02x%02x seq %u qos %02x%02x fmt %u tsf %u (err: phy %lu fcs %lu short %lu)\n",
			len, hdr.hwvect.ampdu_cnt, hdr.hwvect.mpdu_cnt, status, f[1], f[0],
			get_unaligned_le16(f + 22) >> 4, f[25], f[24], hdr.hwvect.rx_vect1.format_mod,
			le32_to_cpu(hdr.hwvect.tsf_lo), s->rx_phy_err, s->rx_fcs_err, s->rx_short);
	}

	st = IEEE80211_SKB_RXCB(skb);
	memset(st, 0, sizeof(*st));
	st->band = hdr.phy_info.phy_band == PHY_BAND_5G ? NL80211_BAND_5GHZ : NL80211_BAND_2GHZ;
	st->freq = hdr.phy_info.phy_prim20_freq;
	st->signal = (s8)hdr.hwvect.rx_vect1.rssi_leg;
	smac_rx_rate(&hdr, st);
	if (skb->len >= sizeof(struct ieee80211_qos_hdr))
		smac_rx_seen(s, skb->data, st);
	/* the chip had the key, and the MIC was right: it is gone, the CCMP
	 * header is there */
	if ((status & SMAC_RX_STATUS_SUCCESS) &&
	    (status & SMAC_RX_STATUS_DECR) == SMAC_RX_STATUS_DECR_CCMP) {
		bool group = is_multicast_ether_addr(((struct ieee80211_hdr *)skb->data)->addr1);
		/* (entry 16 + n of the key RAM is the firmware's station n) */
		unsigned int slot = group ? SMAC_KEY_GROUP :
				    (((status >> 15) & 0x1ff) - 16) % SMAC_KEY_STATIONS;
		u16 generation;

		st->flag |= RX_FLAG_DECRYPTED | RX_FLAG_MIC_STRIPPED;
		/* for smac_poll(); the control block is mac80211's. Before the
		 * generation: a key that goes in between makes it an old one. */
		skb->mark = smac_key_mark(s, slot);
		smp_rmb();
		generation = READ_ONCE(s->key_generation[slot]);
		if (generation == SMAC_KEY_GENERATION_NONE ||
		    !!(status & AICFW_RX_GENERATION) != (generation & 1)) {
			s->rx_stale_key++;
			goto drop;
		}
	}

	/* in one with smac_rx_stop(): nothing comes into the queue behind it */
	spin_lock_irqsave(&s->rxq.lock, flags);
	queued = s->running;
	if (queued)
		__skb_queue_tail(&s->rxq, skb);
	spin_unlock_irqrestore(&s->rxq.lock, flags);
	if (!queued)
		goto drop;
	s->rx_frames++;
	return;

drop:
	if (s)
		s->rx_dropped++;
	dev_kfree_skb(skb);
}

/* Everything the firmware sends that is not data: confirms have already
 * completed their command; indications are only noted for now. */
int aic_smac_msg_ind(struct rwnx_hw *rwnx_hw, struct rwnx_cmd *cmd, struct ipc_e2a_msg *msg)
{
	smac_dbg("fw msg 0x%04x (task %u, index %u), %u bytes\n", msg->id, MSG_T(msg->id),
		 MSG_I(msg->id), msg->param_len);
	return 0;
}

static const struct ieee80211_ops aic_smac_ops = {
	.tx = smac_tx,
	.wake_tx_queue = smac_wake_tx_queue,
	.start = smac_start,
	.stop = smac_stop,
	.add_interface = smac_add_interface,
	.remove_interface = smac_remove_interface,
	.config = smac_config,
	.configure_filter = smac_configure_filter,
	.bss_info_changed = smac_bss_info_changed,
	.conf_tx = smac_conf_tx,
	.set_key = smac_set_key,
	.set_tim = smac_set_tim,
	.set_rts_threshold = smac_set_rts_threshold,
	.sta_state = smac_sta_state,
	.flush = smac_flush,
	.ampdu_action = smac_ampdu_action,
	.sw_scan_start = smac_sw_scan_start,
	.sw_scan_complete = smac_sw_scan_complete,
	.add_chanctx = ieee80211_emulate_add_chanctx,
	.remove_chanctx = ieee80211_emulate_remove_chanctx,
	.change_chanctx = ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx,
};

/* ------------------------------------------------------------------------
 * Called from the vendor driver's init and exit paths
 */

/* Our state lives right behind struct rwnx_hw in the hw's private area, so
 * it is there for as long as rwnx_hw is: the bus threads can still be running
 * when mac80211 has been unregistered, and they reach us through rwnx_hw. */
struct ieee80211_hw *aic_smac_alloc_hw(void)
{
	return ieee80211_alloc_hw(sizeof(struct rwnx_hw) + sizeof(struct aic_smac), &aic_smac_ops);
}

/* The bus thread may still come by; with running off it finds nothing to do. */
static void smac_napi_end(struct aic_smac *s)
{
	smac_rx_stop(s);
	mutex_lock(&s->rx_lock);
	napi_disable(&s->napi);
	netif_napi_del(&s->napi);
	free_netdev(s->napi_dev);
	s->napi_dev = NULL;
	mutex_unlock(&s->rx_lock);
}

/* The vendor init has talked to the firmware (reset, RF calibration, version,
 * ME_CONFIG) and filled wiphy->bands; register with mac80211. */
int aic_smac_register(struct rwnx_hw *rwnx_hw, const u8 *mac_addr)
{
	struct ieee80211_hw *hw = rwnx_hw->hw;
	struct aic_smac *s = (struct aic_smac *)(rwnx_hw + 1);
	int err;

	s->rwnx_hw = rwnx_hw;
	s->hw = hw;
	s->vif_idx = 0xff;
	s->chan_idx = 0xff;
	s->fcs_included = -1;
	s->txvif.rwnx_hw = rwnx_hw;
	spin_lock_init(&s->lock);
	skb_queue_head_init(&s->pending);
	init_waitqueue_head(&s->flushed);
	INIT_DELAYED_WORK(&s->sweep, smac_tx_sweep);
	INIT_WORK(&s->tx_wake, smac_tx_wake);
	spin_lock_init(&s->turns);
	INIT_WORK(&s->tim_work, smac_tim_work);
	INIT_DELAYED_WORK(&s->health, smac_health);
	skb_queue_head_init(&s->rxq);
	mutex_init(&s->rx_lock);
	s->napi_dev = alloc_netdev_dummy(0);
	if (!s->napi_dev)
		return -ENOMEM;
	netif_napi_add(s->napi_dev, &s->napi, smac_poll);
	napi_enable(&s->napi);
	rwnx_hw->smac = s;

	SET_IEEE80211_DEV(hw, rwnx_hw->dev);
	SET_IEEE80211_PERM_ADDR(hw, mac_addr);

	ieee80211_hw_set(hw, SIGNAL_DBM);
	ieee80211_hw_set(hw, MFP_CAPABLE);
	ieee80211_hw_set(hw, SUPPORTS_PS);		/* smac_ps_update() */
	ieee80211_hw_set(hw, SUPPORTS_DYNAMIC_PS);
	/* a pairwise key can be replaced under traffic: smac_key_remove() */
	wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_CAN_REPLACE_PTK0);
	ieee80211_hw_set(hw, HAS_RATE_CONTROL);		/* rates are the firmware's */
	ieee80211_hw_set(hw, AMPDU_AGGREGATION);	/* receiving only, see smac_ampdu_action() */
	/* the header once per station, not per frame; smac_tx() has the condition */
	ieee80211_hw_set(hw, SUPPORT_FAST_XMIT);
	/* TCP's segments come in one through the stack, and are taken apart in mac80211. The
	 * checksum is made while the frame is copied, smac_tx(); for a cipher of the host's
	 * mac80211 makes both itself (ieee80211_tx_skb_fixup()). */
	hw->netdev_features = NETIF_F_SG | NETIF_F_HW_CSUM | NETIF_F_GSO_SOFTWARE;
	hw->queues = 4;
	hw->sta_data_size = sizeof(struct smac_sta);
	/* what the firmware asks of an HE peer for agreements of its own */
	hw->max_tx_aggregation_subframes = IEEE80211_MAX_AMPDU_BUF_HE;
	hw->extra_tx_headroom = sizeof(struct rwnx_txhdr) + 8;
	/*
	 * A full-size IP packet is a frame of 1558 bytes with QoS header, LLC
	 * and GCMP, and a host packet of 1590 with the bus header and the
	 * hostdesc. The firmware takes that since its interface version 8.
	 * Before, the chip's SDIO controller dropped a host packet above 1544
	 * bytes (the FullMAC driver never comes near that: its frames are
	 * 802.3 payloads of at most 1500), and the interface's MTU had to
	 * give: smac_add_interface() still sees to that for such a firmware,
	 * which is not known here yet.
	 * (802.11 fragmentation instead was tried then: the AP acknowledged
	 * both fragments and the packet still did not arrive; not
	 * investigated.)
	 */
	if (aic_smac_max_frame && (aic_smac_max_frame < 256 || aic_smac_max_frame > 2304))
		aic_smac_max_frame = 0;
	hw->max_mtu = smac_max_mtu(NULL);

	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	if (aic_smac_ap)
		hw->wiphy->interface_modes |= BIT(NL80211_IFTYPE_AP);
	/* One interface at a time is what cfg80211 assumes without any
	 * combination; it refuses a combination of fewer than two interfaces.
	 * (The vendor init may have counted one for radar detection.) */
	hw->wiphy->iface_combinations = NULL;
	hw->wiphy->n_iface_combinations = 0;
	/* what the vendor init claimed for its FullMAC firmware features
	 * (rwnx_handle_dynparams) and nothing here implements */
	hw->wiphy->flags &= ~(WIPHY_FLAG_SUPPORTS_TDLS | WIPHY_FLAG_TDLS_EXTERNAL_SETUP |
			      WIPHY_FLAG_AP_UAPSD | WIPHY_FLAG_PS_ON_BY_DEFAULT);
	/* (mac80211's own: hostapd does not start an access point without it) */
	if (!aic_smac_ap)
		hw->wiphy->flags &= ~WIPHY_FLAG_REPORTS_OBSS;

	/* before frames can come: a queue stopped with this unset would never
	 * be woken (aic_smac_tx_room()) */
	s->registered = true;
	err = ieee80211_register_hw(hw);
	if (err) {
		s->registered = false;
		pr_err("aic_smac: ieee80211_register_hw failed: %d\n", err);
		smac_napi_end(s);
		return err;
	}
	mutex_lock(&smac_the_lock);
	smac_the = s;
	mutex_unlock(&smac_the_lock);
	pr_info("aic_smac: registered %s, address %pM\n", wiphy_name(hw->wiphy), mac_addr);
	return 0;
}

void aic_smac_unregister(struct rwnx_hw *rwnx_hw)
{
	struct aic_smac *s = rwnx_hw->smac;

	struct sk_buff *skb;

	if (!s || !s->registered)
		return;
	mutex_lock(&smac_the_lock);
	if (smac_the == s)
		smac_the = NULL;
	mutex_unlock(&smac_the_lock);
	disable_delayed_work_sync(&s->health);
	spin_lock_bh(&s->lock);
	s->registered = false;		/* aic_smac_tx_room() */
	spin_unlock_bh(&s->lock);
	ieee80211_unregister_hw(rwnx_hw->hw);
	disable_work_sync(&s->tx_wake);	/* the bus thread may still have frames */
	s->running = false;
	smac_napi_end(s);
	cancel_delayed_work_sync(&s->sweep);
	/* nothing confirms these any more */
	spin_lock_bh(&rwnx_hw->tx_lock);
	memset(rwnx_hw->sdio_env.tx_host_id, 0, sizeof(rwnx_hw->sdio_env.tx_host_id));
	spin_unlock_bh(&rwnx_hw->tx_lock);
	while ((skb = skb_dequeue(&s->pending))) {	/* nobody else touches it any more */
		skb_pull(skb, sizeof(struct rwnx_txhdr));
		ieee80211_free_txskb(rwnx_hw->hw, skb);
	}
}
