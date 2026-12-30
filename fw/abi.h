/* SPDX-License-Identifier: MIT */
/*
 * The interface between our firmware (fw/) and its host driver (driver/smac),
 * for C. It mirrors fw/src/info.rs, fw/src/proto.rs and fw/src/log.rs: change
 * one and the other, and AICFW_ABI with them. fw/mkimage.py checks the values
 * marked [checked] against the built firmware.
 *
 * The host reads the info block with the debug task's memory-read message
 * (any firmware answers that; ours says who it is). Everything else is
 * messages: the vendor's own for the lower MAC, and the ones below to a
 * kernel task of ours, each answered by a confirm with the next id. The
 * transport is the vendor's.
 */
#ifndef AICFW_ABI_H
#define AICFW_ABI_H

/* 2: the log; 3: messages, no gate; 4: nothing to release for an RX agreement;
 * 5: stations by messages of ours; 6: the firmware's own rate control, and
 * AICFW_RATE_FIX_REQ; 7: AICFW_MEM_WRITE_REQ; 8: a data packet may carry an
 * 802.11 frame of AICFW_FRAME_MAX bytes (1512 before); 9:
 * AICFW_POWER_LIMIT_REQ, and AICFW_MAGIC_FAULT after a fault; 10:
 * AICFW_KEY_SET_REQ, AICFW_KEY_DEL_REQ and AICFW_TX_PLAIN_MAGIC; 11:
 * AICFW_PS_SET_REQ; 12: an access point: AICFW_AP_BEACON_REQ, AICFW_AP_TIM_REQ */
#define AICFW_ABI		12		/* [checked] */
/* The oldest firmware a driver built with this file drives: a 5 has every
 * message but AICFW_RATE_FIX_REQ (6), AICFW_MEM_WRITE_REQ (7) and
 * AICFW_POWER_LIMIT_REQ (9), which it would not answer, and takes the shorter
 * frames only. */
#define AICFW_ABI_OLDEST	5

/* The longest 802.11 frame (without FCS) in a data packet from the host: an
 * IP packet of 1500 bytes behind a QoS header (26) and LLC/SNAP (8), with
 * GCMP's header (8) and MIC (16). With the 28-byte hostdesc in front of it
 * that is what a data block of the firmware's packet memory holds. */
#define AICFW_FRAME_MAX		1558

/* struct aicfw_info sits here in the chip's RAM, written at every start */
#define AICFW_INFO_ADDR		0x00173fe0	/* [checked] */
#define AICFW_INFO_WORDS	8
#define AICFW_MAGIC		0x54535552	/* "RUST" */
/* in its place after a fault: the firmware still answers messages, so that its
 * log can be read, and does nothing else (since version 9; before that the
 * block did not say) */
#define AICFW_MAGIC_FAULT	0x44414544	/* "DEAD" */

struct aicfw_info {
	u32 magic;		/* AICFW_MAGIC: this is our firmware */
	u32 abi;		/* AICFW_ABI */
	u32 boots;
	u32 rom_sp;		/* what the boot ROM entered the firmware with */
	u32 rom_lr;
	u32 chip_id;
	u32 log;		/* struct aicfw_log, in the chip's RAM */
	u32 task;		/* AICFW_TASK */
};

/*
 * The firmware's log: lines of text in a ring (fw/src/log.rs). Read it with
 * AICFW_LOG_READ_REQ; the address is for a firmware that no longer answers.
 */
#define AICFW_LOG_MAGIC		0x31474f4c	/* "LOG1" */

struct aicfw_log {
	u32 magic;		/* AICFW_LOG_MAGIC */
	u32 size;		/* bytes of text kept: a power of two */
	u32 written;		/* bytes written since the firmware started */
	u8 data[];		/* the next byte goes to data[written % size] */
};

/* The kernel task that takes our messages: a slot the vendor leaves empty. */
#define AICFW_TASK		3
#define AICFW_MSG(i)		((AICFW_TASK << 10) | (i))

enum aicfw_msg {
	/* struct aicfw_log_read_req -> struct aicfw_log_read_cfm */
	AICFW_LOG_READ_REQ = AICFW_MSG(0),
	AICFW_LOG_READ_CFM = AICFW_MSG(1),
	/* struct aicfw_chan_ctxt_create_req -> channel context index, or
	 * 0xffffff00 + status */
	AICFW_CHAN_CTXT_CREATE_REQ = AICFW_MSG(2),
	AICFW_CHAN_CTXT_CREATE_CFM = AICFW_MSG(3),
	/* struct aicfw_bss_set_req -> 0 */
	AICFW_BSS_SET_REQ = AICFW_MSG(4),
	AICFW_BSS_SET_CFM = AICFW_MSG(5),
	/* struct aicfw_ba_tx_add_req -> agreement index, or AICFW_NONE */
	AICFW_BA_TX_ADD_REQ = AICFW_MSG(6),
	AICFW_BA_TX_ADD_CFM = AICFW_MSG(7),
	/* struct aicfw_ba_req -> agreement index, or AICFW_NONE */
	AICFW_BA_TX_DEL_REQ = AICFW_MSG(8),
	AICFW_BA_TX_DEL_CFM = AICFW_MSG(9),
	/* the vendor's struct me_sta_add_req (who the peer is, its rates and
	 * capabilities) -> station index | status << 8; status 0: added */
	AICFW_STA_ADD_REQ = AICFW_MSG(10),
	AICFW_STA_ADD_CFM = AICFW_MSG(11),
	/* struct aicfw_sta_del_req -> 0. Then remove the station from the lower
	 * MAC with the vendor's MM_STA_DEL_REQ. */
	AICFW_STA_DEL_REQ = AICFW_MSG(12),
	AICFW_STA_DEL_CFM = AICFW_MSG(13),
	/* struct aicfw_rate_fix_req -> 0, or 1: no such station, or it has no
	 * such rate. For tests. Not before interface version 6. */
	AICFW_RATE_FIX_REQ = AICFW_MSG(14),
	AICFW_RATE_FIX_CFM = AICFW_MSG(15),
	/* struct aicfw_mem_write_req -> what the word reads back. For
	 * experiments: nothing checks the address. Not before interface
	 * version 7. (The vendor's DBG_MEM_WRITE_REQ is confirmed by the
	 * running firmware and writes nothing.) */
	AICFW_MEM_WRITE_REQ = AICFW_MSG(16),
	AICFW_MEM_WRITE_CFM = AICFW_MSG(17),
	/* struct aicfw_power_limit_req -> 0. No frame louder than this from
	 * now on; before the first one there is no limit but the tables' */
	AICFW_POWER_LIMIT_REQ = AICFW_MSG(18),
	AICFW_POWER_LIMIT_CFM = AICFW_MSG(19),
	/* A CCMP-128 key for the MAC hardware: struct aicfw_key_req ->
	 * AICFW_KEY_DONE and the generation, or AICFW_KEY_REFUSED (one that is
	 * there has to go first) */
	AICFW_KEY_SET_REQ = AICFW_MSG(20),
	AICFW_KEY_SET_CFM = AICFW_MSG(21),
	/* struct aicfw_key_req, without the key itself -> AICFW_KEY_DONE and
	 * the next generation, or how many frames are in the way: the host's
	 * that are to go out under the key, or received ones. Then ask again */
	AICFW_KEY_DEL_REQ = AICFW_MSG(22),
	AICFW_KEY_DEL_CFM = AICFW_MSG(23),
	/* struct aicfw_ps_set_req -> 0. Off after the firmware's start */
	AICFW_PS_SET_REQ = AICFW_MSG(24),
	AICFW_PS_SET_CFM = AICFW_MSG(25),
	/* struct aicfw_ap_beacon_req -> 0, or 1: it does not fit */
	AICFW_AP_BEACON_REQ = AICFW_MSG(26),
	AICFW_AP_BEACON_CFM = AICFW_MSG(27),
	/* struct aicfw_ap_tim_req -> 0, or 1: no such station can be */
	AICFW_AP_TIM_REQ = AICFW_MSG(28),
	AICFW_AP_TIM_CFM = AICFW_MSG(29),
};

#define AICFW_KEY_GROUP		0xff		/* sta_idx: the interface's group key */
#define AICFW_KEY_REFUSED	0xffffffff
/* The answer "done". Bits 0-14: the generation of keys, which each one that goes ends,
 * for each station's pairwise key and for the group keys apart (interface 10 and 11: 0 or 1,
 * and one for all pairwise keys). Bit 24 of a received frame's status word is bit 0 of the
 * generation the MAC has decrypted it under; one of another generation than the last answer
 * said was decrypted under a key that is gone, and is to be dropped: its packet
 * number says nothing about the key that is there now. */
#define AICFW_KEY_DONE		0x80000000
#define AICFW_KEY_GENERATION	0x00007fff
#define AICFW_RX_GENERATION	0x01000000

struct aicfw_key_req {
	u32 sta_idx;
	u32 vif_idx;
	u32 key_idx;
	u32 what;		/* AICFW_KEY_DEL_REQ only: */
#define AICFW_KEY_FIRST		0	/* the first time */
#define AICFW_KEY_AGAIN		1	/* asking again */
#define AICFW_KEY_FORCE		2	/* the host's frames are not waited for: discarded */
	u8 key[16];
};

/* An access point's beacon: what goes before the TIM and what goes behind it, one
 * after the other, in as many messages as it takes, in order. It takes the place of
 * the one before with the last of them. The firmware adds the TIM, the sequence
 * number and the time stamp, and sends it by itself once the interface is active
 * (the vendor's MM_ADD_IF_REQ with type 2, MM_SET_BEACON_INT_REQ,
 * MM_SET_VIF_STATE_REQ). */
#define AICFW_AP_CHUNK		240
#define AICFW_AP_BEACON_MAX	704		/* head and tail together */

struct aicfw_ap_beacon_req {
	u32 vif_idx;
	u32 dtim_period;
	u32 head_len;
	u32 tail_len;
	u32 pos;
	u32 len;
	u8 data[AICFW_AP_CHUNK];
};

struct aicfw_ap_tim_req {
	u32 vif_idx;
	u32 aid;
	u32 on;
};

/* Power save of an associated station: the firmware tells the access point when
 * it sleeps and when not, by the traffic, wakes for the beacons and fetches what
 * they announce. The host sends and receives as ever. Not while scanning: the
 * firmware does not know then that it is on another channel than its access
 * point. */
struct aicfw_ps_set_req {
	u32 vif_idx;
	u32 on;
	u32 aid;
	u32 beacon_int;		/* TU */
	u32 idle_ms;		/* asleep after so long without traffic */
};

struct aicfw_power_limit_req {
	s32 dbm;
};

struct aicfw_mem_write_req {
	u32 addr;		/* of a word: a register, or memory */
	u32 value;
};

struct aicfw_sta_del_req {
	u32 sta_idx;
};

/* Every data frame to the station at one rate, or the rate control's choice
 * again. A rate is the low 14 bits of the lower MAC's rate word: format in
 * bits 11-13 (0 legacy, 2 HT, 4 VHT, 5 HE), HE guard interval in bits 9-10
 * (HT, VHT: bit 9 the short one), width in bits 7-8 (0: 20 MHz), then for
 * VHT and HE streams - 1 in bits 4-6 and the MCS in bits 0-3, for HT streams
 * - 1 in bits 3-4 and the MCS in bits 0-2, for a legacy rate its index (0-3:
 * 1, 2, 5.5, 11 Mbit/s; 4-11: 6 to 54) and bit 10 for the long preamble.
 * Bit 14: the same rate sent more quietly (from MCS 5 on, one stream; the
 * firmware's rate control chooses between the two; earlier
 * firmware ignores the bit). */
#define AICFW_RATE_FREE		0xffffffff

struct aicfw_rate_fix_req {
	u32 sta_idx;
	u32 rate;		/* or AICFW_RATE_FREE */
};

/* The confirm of every request but AICFW_LOG_READ_REQ */
struct aicfw_cfm {
	u32 result;
};

#define AICFW_NONE		0x21

/* The log from `pos` on, a count of bytes as `written` is. The confirm's
 * `pos` is later than the request's when the ring no longer has the bytes. */
#define AICFW_LOG_CHUNK		240

struct aicfw_log_read_req {
	u32 pos;
};

struct aicfw_log_read_cfm {
	u32 written;
	u32 pos;		/* of text[0] */
	u32 len;		/* bytes of text, at most AICFW_LOG_CHUNK */
	u8 text[AICFW_LOG_CHUNK];
};

struct aicfw_chan_ctxt_create_req {
	u32 vif_idx;
	u8 chan[10];		/* struct mac_chan_op */
	u8 pad[2];
};

/* What the firmware is told about the BSS of a station interface */
struct aicfw_bss_set_req {
	u32 vif_idx;
	u8 bssid[6];
	u8 pad[2];
	u8 chan[10];		/* struct mac_chan_op */
	u8 pad2[2];
};

struct aicfw_ba_tx_add_req {
	u32 sta_idx;
	u32 tid;
	u32 ssn;
	u32 bufsz;
};

struct aicfw_ba_req {
	u32 sta_idx;
	u32 tid;
};

/* hostdesc.eth_src_addr of a data-path frame that is complete as sent:
 * "SMAC". The firmware adds no header and keeps the frame's sequence number. */
#define AICFW_TX_RAW_MAGIC	0x43414d53
/* "SMAK": the same, but the MAC is to encrypt it with the station's key: the
 * CCMP header is there, the 8 bytes of the MIC are not. The two bytes behind the
 * magic (little endian) are the generation of the pairwise key its packet number
 * belongs to (AICFW_KEY_DONE): a frame of another one is discarded */
#define AICFW_TX_PLAIN_MAGIC	0x4b414d53

/* hostdesc.eth_dest_addr, its first two bytes (little endian), of an access point's
 * frames: a group frame that sleeping clients are to hear, behind the next DTIM beacon;
 * a frame that goes to its client although that sleeps, which has asked for it */
#define AICFW_TX_AFTER_DTIM	0x0001
#define AICFW_TX_THOUGH_ASLEEP	0x0002

#endif
