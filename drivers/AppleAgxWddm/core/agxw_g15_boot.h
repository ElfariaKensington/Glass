/* SPDX-License-Identifier: MIT */
#ifndef AGXW_G15_BOOT_H
#define AGXW_G15_BOOT_H
/*
 * J516c (T6031, M3 Max, G15C, macOS 27.2 / 26B123 / RTKit-3514.41.1)
 * single-ASC GPU firmware startup and runtime transport, polled and WDK-free.
 *
 * Uses the exact T6031 G15C 26B123 firmware ABI verified on live J516c
 * hardware and public Linux asahi g15/g16 backends
 * (GPL-2.0-only OR MIT, MIT option used).
 */
#include <stddef.h>
#include <stdint.h>
#include "agxw_agx3_boot.h"

#if defined(__cplusplus)
extern "C" {
#endif

/* G15C 26B123 InitData inventory object IDs (31 objects). */
enum agxw_g15_init_id {
    AGXW_G15_ID_ROOT = 0,
    AGXW_G15_ID_BRN = 1,
    AGXW_G15_ID_RUNTIME = 2,
    AGXW_G15_ID_GLOBALS = 3,
    AGXW_G15_ID_CONTROL = 4,
    AGXW_G15_ID_FIRMWARE_DATA = 5,
    AGXW_G15_ID_POWER = 6,
    AGXW_G15_ID_DYNAMIC = 7,
    AGXW_G15_ID_MAIN = 8,
    AGXW_G15_ID_POWER_PERFORMANCE = 9,
    AGXW_G15_ID_TIMER = 10,
    AGXW_G15_ID_ACTIVITY_TILER = 11,
    AGXW_G15_ID_ACTIVITY_FRAGMENT = 12,
    AGXW_G15_ID_ACTIVITY_COMPUTE = 13,
    AGXW_G15_ID_ACTIVITY_RECOVERY = 14,
    AGXW_G15_ID_LOG_STATE = 15,
    AGXW_G15_ID_LOG_ENTRIES = 16,
    AGXW_G15_ID_LOG_DATA = 17,
    AGXW_G15_ID_FWCTL = 18,
    AGXW_G15_ID_DEVCTRL_STATE = 19,
    AGXW_G15_ID_DEVCTRL_RING = 20,
    AGXW_G15_ID_KTRACE_STATE = 21,
    AGXW_G15_ID_KTRACE_DATA = 22,
    AGXW_G15_ID_STATISTICS_STATE = 23,
    AGXW_G15_ID_STATISTICS_DATA = 24,
    AGXW_G15_ID_TEMPERATURE = 25,
    AGXW_G15_ID_EVENT_STATE = 26,
    AGXW_G15_ID_EVENT_DATA = 27,
    AGXW_G15_ID_RETENTION = 28,
    AGXW_G15_ID_UMA = 29,
    AGXW_G15_ID_PARAMETER = 30,
    AGXW_G15_ID_COUNT = 31
};

#define AGXW_G15_SUBMIT_CHANNELS 12u
#define AGXW_G15_CHANNEL_TA 0u
#define AGXW_G15_CHANNEL_FS 1u
#define AGXW_G15_CHANNEL_COMPUTE 2u

#define AGXW_G15_EVENT_TA 0x70u
#define AGXW_G15_EVENT_FS 0x71u
#define AGXW_G15_EVENT_COMPUTE 15u

#define AGXW_G15_RING_SLOTS 256u
#define AGXW_G15_DOORBELL_BASE UINT64_C(0x0083000000000000)
#define AGXW_G15_DEVCTL_DOORBELL UINT64_C(0x0084000000000011)

/* Firmware-side object handle allocated in host window [0xfffffc2000000000..0xfffffc2ff8000000). */
struct agxw_g15_fw_obj {
    struct agxw_g17_buffer buf;
    uint64_t va;
    uint64_t lower_va;
    uint32_t bytes;
    uint32_t mapped;
};

/* Per-boot G15C runtime state stored in boot->g15 (allocated via graph_ops). */
struct agxw_g15_boot_state {
    struct agxw_g17_buffer self_buf;
    uint64_t fw_next;    /* bump cursor in [0xfffffc2000000000, 0xfffffc2ff8000000) */
    uint64_t lower_next; /* bump cursor in [0x70f1000000, 0x70ff000000) */

    struct agxw_g15_fw_obj init[AGXW_G15_ID_COUNT];
    struct agxw_g15_fw_obj ch_state[AGXW_G15_SUBMIT_CHANNELS];
    struct agxw_g15_fw_obj ch_ring[AGXW_G15_SUBMIT_CHANNELS];
    struct agxw_g15_fw_obj log_buffer;
    struct agxw_g15_fw_obj devctl_gen;

    uint32_t ch_producer[3];     /* TA, FS, Compute submit ring producers */
    uint8_t ch_queue_seen[3];    /* 0 -> new_queue=1 on first submit, then 0 */
    uint8_t pad0;
    uint32_t devctl_producer;    /* DevCtl ring producer (mod 256) */
    uint32_t devctl_tally;       /* total submitted DevCtl records */
    uint32_t pstate_cap;         /* current GLOBALS p-state selector (100..800) */
    uint32_t last_stats_pstate;  /* newest STATS ring tag 0x0b power-state index */
    uint8_t has_stats_pstate;
    uint8_t pad1[3];
    uint32_t event_stage_bits[4];/* cumulative 128-bit stage event mask */
    uint32_t stage_events;
    uint32_t compute_events;
    uint32_t recovery_events;
    uint32_t error_events;
    uint32_t last_error_words[18];
    /* Hardware GMMU fault banks (T6031: SGX +0xd800 bank 0..15 -> +0xd8c0/+0xd8c8 << 6)
     * and hardware engine busy words (+0xc020 TA, +0xc120 FS) captured before SGX power-off. */
    uint64_t fault_status[4];
    uint64_t fault_addr[4];
    uint64_t first_fault_bank;
    uint64_t first_fault_status;
    uint64_t first_fault_addr;
    uint64_t hw_busy[2];
    /* Live SGX RT/SCS registers + cp_descriptor cursors captured when 0 GMMU faults occur. */
    uint64_t scs_regs[8];
    /* Live SGX CDM/DM2 registers + per-core USC CDM PCs (0xa0a8/0xa0b0) captured on fault. */
    uint64_t cdm_regs[16];
    uint64_t usc_cdm[80];
    /* Job-layer diagnostic snapshot populated on timeout/fault before boot_fault() or recovery. */
    uint64_t diag_words[8];
    uint64_t last_recovery_gen;
    uint32_t recoveries_succeeded;
    uint32_t recoveries_failed;
    uint8_t has_fault_snapshot;
    uint8_t halted;
    uint8_t crashlog_echoed;
    uint8_t log_buffer_sent;
    uint8_t boot_ready;
    uint8_t pad_tail[3];
};

/* Core boot/lifecycle entrypoints dispatched from agxw_agx3_boot.c when config.is_g15c != 0. */
int agxw_g15_boot_run(struct agxw_g17_boot *b, const struct agxw_g17_boot_ops *ops,
                      const struct agxw_g17_boot_config *config);
int agxw_g15_boot_poll(struct agxw_g17_boot *b);
int agxw_g15_boot_reports_pending(struct agxw_g17_boot *b);
int agxw_g15_boot_reports_need_wake(struct agxw_g17_boot *b);
int agxw_g15_boot_send_control(struct agxw_g17_boot *b, uint32_t role, uint64_t payload);
int agxw_g15_boot_publish_context(struct agxw_g17_boot *b, uint32_t ctx, uint64_t ttb0,
                                  uint64_t ttb1);
int agxw_g15_boot_replace_context(struct agxw_g17_boot *b, uint32_t ctx, uint64_t ttb0,
                                  uint64_t ttb1);
int agxw_g15_boot_redirect_context(struct agxw_g17_boot *b, uint32_t ctx, uint64_t ttb0,
                                   uint64_t ttb1);
void agxw_g15_boot_fault(struct agxw_g17_boot *b, int status, uint64_t detail);
int agxw_g15_boot_stop_retained(struct agxw_g17_boot *b);
int agxw_g15_boot_gpu_off(struct agxw_g17_boot *b, struct agxw_g17_gpu_off_result *out);
int agxw_g15_boot_set_effort(struct agxw_g17_boot *b, uint32_t effort);
int agxw_g15_boot_read_perf(const struct agxw_g17_boot *b, struct agxw_g17_perf_snapshot *out);
void agxw_g15_boot_read_stopped(struct agxw_g17_boot *b, struct agxw_g17_stopped_regs *out);
void agxw_g15_boot_copy_xray(const struct agxw_g17_boot *b, uint8_t *dst, size_t dst_cap);
void agxw_g15_boot_read_live(struct agxw_g17_boot *b, struct agxw_g17_stopped_regs *out);

/* Helpers for agxw_g15_job.c */
uint64_t agxw_g15_boot_reserve_fw_va(struct agxw_g15_boot_state *s, uint64_t bytes);
uint64_t agxw_g15_boot_reserve_lower_va(struct agxw_g15_boot_state *s, uint64_t bytes);
int agxw_g15_boot_map_fw(struct agxw_g17_boot *b, uint64_t va, uint64_t physical,
                         uint32_t pages, uint32_t prot_class);
int agxw_g15_boot_map_lower(struct agxw_g17_boot *b, uint64_t va, uint64_t physical,
                            uint32_t pages);
int agxw_g15_boot_submit_channel(struct agxw_g17_boot *b, uint32_t channel, uint64_t qinfo_va,
                                 uint32_t kind, uint16_t head, uint8_t event);
int agxw_g15_boot_channel_idle(struct agxw_g17_boot *b, uint32_t channel);
uint32_t agxw_g15_boot_channel_producer(const struct agxw_g17_boot *b, uint32_t channel);
int agxw_g15_boot_channel_passed(const struct agxw_g17_boot *b, uint32_t channel, uint32_t start,
                                 uint32_t record);
int agxw_g15_boot_halted(struct agxw_g17_boot *b);
uint32_t agxw_g15_boot_phase(const struct agxw_g17_boot *b);
int agxw_g15_boot_has_fault_snapshot(const struct agxw_g17_boot *b);
void agxw_g15_boot_clear_fault_capture(struct agxw_g17_boot *b);
void agxw_g15_boot_capture_fault_snapshot(struct agxw_g17_boot *b);
int agxw_g15_boot_drain_recovery_rings(struct agxw_g17_boot *b);
int agxw_g15_boot_recover(struct agxw_g17_boot *b, int has_inflight,
                          void (*on_phase1)(void *ctx), void *ctx);

/* Protection classes for agxw_g15_boot_map_fw() */
#define AGXW_G15_PROT_FW 0u            /* 0x00c000000000044b */
#define AGXW_G15_PROT_SHARED 1u        /* 0x00e000000000040b */
#define AGXW_G15_PROT_FW_CACHED 2u     /* 0x00c0000000000443 */
#define AGXW_G15_PROT_SHARED_CACHED 3u /* 0x00e0000000000403 */
#define AGXW_G15_PROT_MMIO_RW 4u       /* 0x00c0000000000447 */
#define AGXW_G15_PROT_MMIO_RO 5u       /* 0x0080000000000447 */

#if defined(__cplusplus)
}
#endif
#endif /* AGXW_G15_BOOT_H */
