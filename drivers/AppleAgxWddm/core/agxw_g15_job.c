/* SPDX-License-Identifier: MIT */
/*
 * J516c (T6031, M3 Max, G15C, macOS 27.2 / 26B123 / RTKit-3514.41.1)
 * render & compute job engine, WDK-free and polled.
 *
 * Byte-verified against live J516c 26B123 hardware/firmware ABI and public Linux
 * asahi g15/g16/m3 backends (GPL-2.0-only OR MIT, MIT option used):
 *   - QueueInfo 26B123: +0x18=qinfo+0x80, +0x44=2, +0x48=0xffffffff, +0x4c=uuid, +0x78=sched_ctx
 *   - PB manager 26B123: +0x00=0, +0x08=slot, +0x0c=id, +0x10=0, +0x14=0,
 *     +0x1c=pages_fw, +0x24=pages_gpu, +0x2c=0x8000, +0x30=pages, +0x34=4096,
 *     +0x40=blocks_fw, +0x48=block_ctl_fw, +0x50=8191, +0x54=0x20000,
 *     +0x60=counter_fw, +0x78=+0x7c=8192
 *   - UMA manager 26B123: 0xa0 bytes, +0x00=self, +0x08=slot (1/33), +0x10=2,
 *     +0x14=state_gva, +0x1c=16384, +0x24=8192, +0x2c=8192, +0x30=list_gva,
 *     +0x40=4, +0x48=128, +0x4c=submitted_fw, +0x54=completed, +0x5c=excl (1/0),
 *     +0x84=1, +0x94=2
 *   - TA/FS/Compute V26B123 work containers (8-byte generation at 0x917/0xc5f/0x88b;
 *     completion at 0x91f/0xc67/0x893; auxiliary at 0x92f/0xc77/0x8a3; FS flag 0xc8b;
 *     Compute target 0x8b3, cached 0x8e0)
 *   - T6031 G15C 4-cluster compute regs (fresh=true, ptc=0x6000400020, dupm=0x3c000000140,
 *     0x1a0e9=0, 0x10071=usc_base) and native AGX3 TA/FS regs (0x10061/0x10069=usc_base)
 *   - USC window base = 0x100_0000_0000 (1 TiB, matching Mesa AGX_CHIP_G15C)
 */
#include "agxw_g15_job.h"
#include "agxw_g15_boot.h"
#include "agxw_profile.h"

#include <string.h>

/* ---- Constants --------------------------------------------------------------------- */

#define PAGE_SIZE UINT64_C(0x4000)
#define CHUNK_4M UINT64_C(0x400000)
#define CHUNK_4M_PAGES 256u

#define G15_USC_BASE UINT64_C(0x10000000000) /* 1 TiB: Mesa AGX_G17P_USC_WINDOW_BASE */
#define G15_COMPACT_BASE UINT64_C(0x1000000000)
#define G15_COMPACT_END UINT64_C(0x9000000000)
#define G15_VM_START UINT64_C(0x4000)
#define G15_VM_END ((UINT64_C(1) << 42) - UINT64_C(0x8000))

#define G15_QUEUE_CAP 256u
#define G15_UNITS 4u    /* Depth-4 hardware render pipelining (shared PB + UMA) */
#define G15_CP_UNITS 8u /* Depth-8 hardware compute pipelining (independent of G17 depth-16) */

/* Shared PB configuration: 64 MiB heap = 512 blocks of 128 KiB (4 x 32 KiB pages),
 * managed by one single parameter_id=0 PB manager across all pipelined render slots
 * (matching macOS/Linux AGX; TA allocates blocks into per-slot scene/scene_list and
 * FS_FINALIZE returns them cleanly to the shared freelist). */
#define G15_PB_PAGE_BYTES UINT64_C(0x8000)
#define G15_PB_PAGES_PER_BLOCK 4u
#define G15_PB_BLOCK_BYTES UINT64_C(0x20000)
#define G15_PB_BLOCKS 512u
#define G15_PB_HEAP_CHUNKS 16u /* 16 x 4 MiB = 64 MiB */
#define G15_PB_MAX_BLOCKS 2048u
#define G15_PB_MAX_PAGES 8192u
#define G15_PB_K 4096u
#define G15_PB_PAGE_LIST_SIZE 0x8000u
#define G15_PB_BLOCK_LIST_SIZE 0x8000u

/* Render pass geometry capacities: 16 MiB TPC (4 x 4 MiB), 8 MiB Tilemap (2 x 4 MiB). */
#define G15_TPC_CHUNKS 4u
#define G15_TPC_BYTES (G15_TPC_CHUNKS * CHUNK_4M)
#define G15_TILEMAP_CHUNKS 2u
#define G15_TILEMAP_BYTES (G15_TILEMAP_CHUNKS * CHUNK_4M)
/* Shared render UMA allocator (slot 33): 16 x 4 MiB = 64 MiB (16384 seeded 4 KiB pages),
 * serving all depth-4 pipelined render passes without slot-number collision. */
#define G15_R_UMA_POOL_CHUNKS 16u
#define G15_R_UMA_STATE_BYTES 0x40000u
/* T6031 G15C (40 cores, 4 clusters): large compute workgroups (>576 threads) draw
 * pages from the compute UMA freelist. 32 MiB (8192 pages) exhausts on the 11th
 * concurrent >576-thread workgroup and stalls hardware (malik-na/linux-aurora#69,
 * commit 73047c7e). Give the shared compute UMA pool 32 x 4 MiB = 128 MiB (32768
 * seeded 4 KiB pages, 64 x 2 MiB pool-table rows, 512 KiB / 65536-entry freelist). */
#define G15_CP_UMA_POOL_CHUNKS 32u /* Compute: 32 x 4 MiB = 128 MiB (32768 pages) */
#define G15_CP_UMA_STATE_BYTES 0x80000u

/* Client-VM VA placements (every one inside J516c driver range 0 or range 1). */
#define VA_CPOOL_BASE UINT64_C(0x7050000000)
#define VA_CPOOL(i) (VA_CPOOL_BASE + (uint64_t)(i) * CHUNK_4M)
#define VA_CSTATE (VA_CPOOL_BASE + UINT64_C(0x08000000))
#define VA_CLIST (VA_CPOOL_BASE + UINT64_C(0x08100000))
#define VA_CSLOT_BASE(k) (UINT64_C(0x7059000000) + (uint64_t)(k) * UINT64_C(0x00100000))
#define VA_CPREEMPT(k) (VA_CSLOT_BASE(k) + UINT64_C(0x000000))
#define VA_CAUX(k) (VA_CSLOT_BASE(k) + UINT64_C(0x010000))
#define VA_CCTX(k) (VA_CSLOT_BASE(k) + UINT64_C(0x020000))

#define VA_RPOOL_BASE UINT64_C(0x7010000000)
#define VA_RPOOL(i) (VA_RPOOL_BASE + (uint64_t)(i) * CHUNK_4M)
#define VA_RSTATE (VA_RPOOL_BASE + UINT64_C(0x04000000))
#define VA_RLIST (VA_RPOOL_BASE + UINT64_C(0x04100000))
#define VA_RAUX(k) (VA_RPOOL_BASE + UINT64_C(0x04200000) + (uint64_t)(k) * UINT64_C(0x10000))

#define VA_PB_HEAP(i) (UINT64_C(0x70c0000000) + (uint64_t)(i) * CHUNK_4M)
#define VA_CP_WORK(k) (UINT64_C(0x70e0100000) + (uint64_t)(k) * UINT64_C(0x10000))
#define VA_TA_WORK(k) (UINT64_C(0x70e0040000) + (uint64_t)(k) * UINT64_C(0x10000))
#define VA_FS_WORK(k) (UINT64_C(0x70e0080000) + (uint64_t)(k) * UINT64_C(0x10000))
#define VA_PB_PAGES UINT64_C(0x1074000000)
#define VA_SCENE_LIST(k) (UINT64_C(0x1074040000) + (uint64_t)(k) * UINT64_C(0x10000))

#define VA_TPC(k, i) \
    (UINT64_C(0x7040000000) + (uint64_t)(k) * UINT64_C(0x04000000) + (uint64_t)(i) * CHUNK_4M)
#define VA_TILEMAP(k, i) \
    (UINT64_C(0x7042000000) + (uint64_t)(k) * UINT64_C(0x04000000) + (uint64_t)(i) * CHUNK_4M)
#define VA_PASS_AUX(k) (UINT64_C(0x7020160000) + (uint64_t)(k) * UINT64_C(0x100000))
#define VA_PASS_COMPACT_STRIDE UINT64_C(0x120000)
#define VA_PRE0(k) (UINT64_C(0x1006080000) + (uint64_t)(k) * VA_PASS_COMPACT_STRIDE)
#define VA_PRE1(k) (UINT64_C(0x1006098000) + (uint64_t)(k) * VA_PASS_COMPACT_STRIDE)
#define VA_PRE2(k) (UINT64_C(0x10060b0000) + (uint64_t)(k) * VA_PASS_COMPACT_STRIDE)
#define VA_HEAP_META(k) (UINT64_C(0x1006140000) + (uint64_t)(k) * VA_PASS_COMPACT_STRIDE)
#define VA_SCENE_USER(k) (UINT64_C(0x1006158000) + (uint64_t)(k) * VA_PASS_COMPACT_STRIDE)

/* Work & sequence sizes (26B123). */
#define TA_WORK_SIZE 0x940u
#define TA_SEQ_SIZE 0x300u
#define TA_REGS_OFF 0x40u
#define TA_GENERATION_OFF 0x917u
#define TA_COMPLETION_OFF 0x91fu
#define TA_AUXILIARY_OFF 0x92fu
#define TA_FINALIZE_OFF 0x268u

#define FS_WORK_SIZE 0xca0u
#define FS_SEQ_SIZE 0x370u
#define FS_REGS_OFF 0x80u
#define FS_GENERATION_OFF 0xc5fu
#define FS_COMPLETION_OFF 0xc67u
#define FS_AUXILIARY_OFF 0xc77u
#define FS_FLAG_OFF 0xc8bu
#define FS_FINALIZE_OFF 0x280u

#define CP_WORK_SIZE 0x2000u
#define CP_WORK_COPY_BYTES 0xc00u /* Active work header + embedded microsequence (0..0xc00) */
#define CP_SEQ_SIZE 0x300u
#define CP_REGS_OFF 0x20u
#define CP_SEQ_EMBED_OFF 0x900u
#define CP_NOTIFIER_OFF 0xc00u
#define CP_DESCRIPTOR_SIZE 0xa0u
#define CP_GENERATION_OFF 0x88bu
#define CP_COMPLETION_OFF 0x893u
#define CP_AUXILIARY_OFF 0x8a3u
#define CP_TARGET_OFF 0x8b3u
#define CP_FINALIZE_OFF 0x258u

#define SCENE_SIZE 0x4000u
#define SCENE_COPY_BYTES 0x700u /* Active scene header + initbm/barrier + timestamps (0..0x640) */
#define BARRIER_SIZE 0x40u
#define INITBM_SIZE 0x20u
#define QINFO_SIZE 0x24c0u
#define QSTATE_READ 0x30u
#define QSTATE_WRITE 0x40u
#define QSTATE_CAP 0x50u
#define NOTIFIER_TA_REC 0x000u
#define NOTIFIER_FS_REC 0x200u
#define NOTIFIER_CP_REC 0x400u
#define NOTIFIER_TA_STAMP 0x620u
#define NOTIFIER_FS_STAMP 0x630u
#define NOTIFIER_CP_STAMP 0x648u
#define UMA_COMPLETED_OFF 0x54u

/* Timeouts in microseconds (matching J813/Linux). */
#define REGISTER_TIMEOUT_US UINT64_C(2000000)
#define FIRST_RENDER_TIMEOUT_US UINT64_C(200000000)
#define NEXT_RENDER_TIMEOUT_US UINT64_C(10000000)
#define COMPUTE_TIMEOUT_US UINT64_C(10000000)

/* Must match AgxwG17rObjectProt in km/AppleAgxWddmUnifiedRender.c (LEAF_NC). */
static const struct ntasi_agx_uat_prot g15_user_prot = {1u, 2u, 1u, 0u, 2u, 0u, 1u};

/* ---- Register selector tables (T6031 G15C 4-cluster + 26B123 native AGX3) ---------- */

static const uint32_t g15_ta_sel[79] = {
    0x1748u,  0x10141u, 0x1c039u, 0x1c9c8u, 0x1c041u, 0x1c9d0u, 0x1c0a1u, 0x1c031u, 0x1c9c0u,
    0x1c051u, 0x1c061u, 0x10149u, 0x10139u, 0x10111u, 0x1c9b0u, 0x10119u, 0x1c9b8u, 0x1c958u,
    0x1c950u, 0x1c930u, 0x1c880u, 0x1c948u, 0x1c888u, 0x1c890u, 0x1c918u, 0x1c079u, 0x1c9d8u,
    0x1c089u, 0x1c9e0u, 0x16c41u, 0x1ca40u, 0x1c9a8u, 0x1c920u, 0x10151u, 0x1c199u, 0x1c1a1u,
    0x1c1a9u, 0x1c1b1u, 0x1c1b9u, 0x1c8f8u, 0x1c0b1u, 0x1c850u, 0x10131u, 0x10121u, 0x10129u,
    0x101b9u, 0x1c069u, 0x1c071u, 0x1c081u, 0x1c0a9u, 0x10171u, 0x10169u, 0xa309u,  0x1c8e0u,
    0x1c8e8u, 0x1c898u, 0x101e1u, 0x1c9e8u, 0x1a099u, 0x1a0a1u, 0x1a069u, 0x1a071u, 0x1a0c9u,
    0x1a0d1u, 0x101c9u, 0xd471u,  0x1a0f1u, 0x10799u, 0x1c830u, 0x1ca30u, 0x16c39u, 0x1c910u,
    0xa5a1u,  0xd419u,  0x1ca10u, 0x14a1u,  0xa349u,  0x10061u, 0x14308u,
};

static const uint32_t g15_fs_sel[84] = {
    0x1739u,  0x10009u, 0x15379u, 0x15381u, 0x15369u, 0x15371u, 0x15131u, 0x15139u, 0x100a1u,
    0x15069u, 0x15071u, 0x16058u, 0x10019u, 0x100b1u, 0x16030u, 0x100d9u, 0xa301u,  0x10791u,
    0x16098u, 0x15109u, 0x15101u, 0x15021u, 0x15211u, 0x15049u, 0x10051u, 0x15321u, 0x15301u,
    0x15309u, 0x15311u, 0x15319u, 0x15349u, 0x15351u, 0x15329u, 0x15331u, 0x15339u, 0x15341u,
    0x15231u, 0x15221u, 0x15239u, 0x15229u, 0x15401u, 0x15421u, 0x15409u, 0x15429u, 0x153c1u,
    0x15411u, 0x153c9u, 0x15431u, 0x153d1u, 0x15419u, 0x153d9u, 0x15439u, 0x16429u, 0x16060u,
    0x16431u, 0x10039u, 0x16020u, 0x16451u, 0x15359u, 0x100b8u, 0x16461u, 0x16090u, 0x101e9u,
    0x160a8u, 0x16068u, 0x160b8u, 0x1a0a9u, 0x1a0b1u, 0x1a079u, 0x1a081u, 0x1a0d9u, 0x1a0e1u,
    0x101c1u, 0xd469u,  0x1a0f9u, 0xa5a9u,  0xd429u,  0x160e0u, 0x1499u,  0xa341u,  0x1c838u,
    0x1ca28u, 0x10069u, 0x14048u,
};

static const uint32_t g15_cp_sel[35] = {
    0x1a510u, 0x1a420u, 0x1a4d0u, 0x1a4d8u, 0x1a4e0u, 0x1a4e8u, 0x1a440u, 0x1a458u, 0x101d9u,
    0x1a089u, 0x1a091u, 0x1a059u, 0x1a061u, 0x1a0b9u, 0x1a0c1u, 0x101d1u, 0xd479u,  0x1a0e9u,
    0x107a1u, 0xa599u,  0xd411u,  0x1a540u, 0x14a9u,  0xa351u,
    /* macOS 27.2 / 26B123 compute HOST_RECORDS (context key x2, UMA slot, aux|1,
     * and 6 context-store operand-state bases; linux baaadcf87647). */
    0x10201u, 0x10428u, 0x14028u, 0x14070u, 0x10099u, 0x10091u, 0xa5c1u,  0xa5c9u,  0x10229u,
    0x140a8u,
    0x10071u,
};

/* ---- State structures -------------------------------------------------------------- */

struct g15_kobj {
    struct agxw_g17_job_memory mem;
    uint64_t va;
    uint64_t lower_va;
};

struct g15_queue {
    struct g15_kobj qinfo;
    struct g15_kobj qstate;
    struct g15_kobj ring;
    struct g15_kobj job_list;
    struct g15_kobj fw_stamp;
    uint32_t head;
    uint32_t target_stamp;
};

struct g15_compute_unit {
    struct agxw_g17_job_object preempt;
    struct agxw_g17_job_object aux;
    struct agxw_g17_job_object ctx_store;
    struct agxw_g17_job_object work_user;
    uint64_t aux_fw;
    struct g15_kobj work;
    struct g15_kobj its;
    uint32_t last_gen;
    uint32_t pad_cu;
};

struct g15_inflight_compute {
    uint32_t generation;
    uint32_t unit;
    uint32_t cp_stamp;
    uint32_t cp_start;
    uint32_t cp_head;
    uint32_t cp_ch_start;
    uint32_t cp_ch_prod;
    uint32_t polls;
    uint64_t uma_target;
    uint64_t tag;
    uint64_t since;
};

struct g15_render_unit {
    /* Per-pass inline UMA aux & PB scene list */
    struct agxw_g17_job_object aux;
    struct agxw_g17_job_object scene_list;
    uint64_t aux_fw;

    /* Pass slot */
    struct agxw_g17_job_object tpc[G15_TPC_CHUNKS];
    struct agxw_g17_job_object tilemap[G15_TILEMAP_CHUNKS];
    struct agxw_g17_job_object pass_aux;
    struct agxw_g17_job_object pre[3];
    struct agxw_g17_job_object heap_meta;
    struct agxw_g17_job_object scene_user;
    struct agxw_g17_job_object ta_work_user;
    struct agxw_g17_job_object fs_work_user;
    uint64_t tpc_fw;
    uint64_t scratch_fw;
    struct g15_kobj ta_work;
    struct g15_kobj fs_work;
    struct g15_kobj ta_seq;
    struct g15_kobj fs_seq;
    struct g15_kobj scene;
    struct g15_kobj own_barrier;
    struct g15_kobj prev_barrier;
    uint64_t tpc_dirty;
    uint64_t tilemap_dirty;
    uint32_t last_gen;
    uint8_t clean;
    uint8_t pad_ru[3];
};

struct g15_geometry {
    uint32_t tx, ty, bx, by, sx, sy;
    uint32_t pixels, screen, blocks, tiles;
    uint32_t region_stride, tpc_stride, isp_blocks, utile_config;
    uint32_t layer_mode, tilebuffer_control, tile_mode, isp_control;
    uint64_t e, x_blocks, y_blocks, tilemap_bytes, tpc_bytes, layer_metadata, native_tiles;
};

struct g15_inflight_render {
    uint32_t generation;
    uint32_t unit;
    uint32_t ta_stamp;
    uint32_t fs_stamp;
    uint32_t ta_start;
    uint32_t ta_head;
    uint32_t fs_start;
    uint32_t fs_head;
    uint32_t ta_ch_start;
    uint32_t ta_ch_prod;
    uint32_t fs_ch_start;
    uint32_t fs_ch_prod;
    uint64_t uma_target;
    uint64_t tag;
    uint64_t since;
    uint32_t polls;
    uint32_t pad;
};

struct agxw_g15_job_state {
    struct agxw_g17_job_memory self_mem;

    /* Shared queue graph (context-0 only) */
    struct g15_kobj sched_ctx;
    struct g15_kobj render_notifier;
    struct g15_kobj render_threshold;
    struct g15_kobj compute_notifier;
    struct g15_kobj compute_threshold;
    struct g15_kobj legacy_empty;
    struct g15_kobj reg_barrier;
    struct g15_queue q_ta;
    struct g15_queue q_fs;
    struct g15_queue q_cp;

    /* Shared 64 MiB PB heap & single PB manager (parameter_id = 0, initbm once) */
    struct agxw_g17_job_object pb_heap[G15_PB_HEAP_CHUNKS];
    struct agxw_g17_job_object pb_pages;
    uint64_t pb_pages_fw;
    struct g15_kobj pb_records; /* +0x000 mgr, +0x100 ctl, +0x200 cnt, +0x300 misc, +0x400 initbm */
    struct g15_kobj pb_blocks;
    uint8_t pb_exposed;
    uint8_t pad_pb[7];

    /* Shared 64 MiB render UMA allocator (slot 33, 16384 seeded pages) */
    struct agxw_g17_job_object r_pool[G15_R_UMA_POOL_CHUNKS];
    struct agxw_g17_job_object r_state;
    struct agxw_g17_job_object r_list;
    struct g15_kobj r_descriptor;
    struct g15_kobj r_submitted_obj;
    uint64_t r_uma_submitted;
    uint8_t r_uma_exposed;
    uint8_t pad_r_uma[7];

    /* Shared 128 MiB compute UMA allocator (slot 1, 32768 seeded pages) */
    struct agxw_g17_job_object cp_pool[G15_CP_UMA_POOL_CHUNKS];
    struct agxw_g17_job_object cp_state;
    struct agxw_g17_job_object cp_list;
    struct g15_kobj cp_descriptor;
    struct g15_kobj cp_counter;
    uint64_t cp_submitted;
    uint8_t cp_exposed;
    uint8_t pad_cp_uma[7];

    /* Pipelined compute work slots (depth 8) and pipelined render pass slots (depth 4) */
    struct g15_compute_unit compute[G15_CP_UNITS];
    struct g15_render_unit render[G15_UNITS];

    /* Runtime sequencing */
    uint8_t binding_generation; /* 1..255, incremented per VM switch */
    uint8_t next_render_unit;
    uint8_t next_compute_unit;
    uint8_t inflight_is_compute;
    uint8_t inflight_unit;
    uint8_t has_cached_render;
    uint8_t pad0[2];
    uint32_t draw_ordinal;
    uint32_t compute_ordinal;
    uint32_t inflight_head;
    uint32_t inflight_count;
    struct g15_inflight_render inflight[G15_UNITS];
    uint32_t cp_inflight_head;
    uint32_t cp_inflight_count;
    struct g15_inflight_compute cp_inflight[G15_CP_UNITS];
    uint32_t inflight_cp_stamp;
    uint64_t inflight_uma_target;
    uint32_t inflight_cp_head;

    /* Cached parsed commands */
    struct agxw_g17_render_command last_render;
    struct agxw_g17_compute_command last_compute;

    /* Flat census of all user-VM objects (<= 165, within AGXW_G17_JOB_MAX_USER_OBJECTS) */
    struct agxw_g17_job_object *all_objects[AGXW_G17_JOB_MAX_USER_OBJECTS];
    uint32_t all_object_count;

    /* Cached host-RAM scratch buffers (never on kernel stack, never uncached WC) */
    uint8_t scratch_ta_work[TA_WORK_SIZE];
    uint8_t scratch_ta_seq[TA_SEQ_SIZE];
    uint8_t scratch_fs_work[FS_WORK_SIZE];
    uint8_t scratch_fs_seq[FS_SEQ_SIZE];
    uint8_t scratch_cp_work[CP_WORK_SIZE];
    uint8_t scratch_cp_seq[CP_SEQ_SIZE];
    uint8_t scratch_scene[SCENE_COPY_BYTES];
    uint8_t scratch_old_desc[CP_DESCRIPTOR_SIZE];
};

/* ---- Little-endian & volatile shared-memory helpers -------------------------------- */

static inline void put8(uint8_t *b, size_t o, uint8_t v) { b[o] = v; }
static inline void put16(uint8_t *b, size_t o, uint16_t v)
{
    b[o + 0] = (uint8_t)(v & 0xffu);
    b[o + 1] = (uint8_t)(v >> 8);
}
static inline void put32(uint8_t *b, size_t o, uint32_t v)
{
    b[o + 0] = (uint8_t)(v & 0xffu);
    b[o + 1] = (uint8_t)((v >> 8) & 0xffu);
    b[o + 2] = (uint8_t)((v >> 16) & 0xffu);
    b[o + 3] = (uint8_t)((v >> 24) & 0xffu);
}
static inline void put64(uint8_t *b, size_t o, uint64_t v)
{
    put32(b, o, (uint32_t)(v & 0xffffffffu));
    put32(b, o + 4u, (uint32_t)(v >> 32));
}
static inline uint32_t get32_v(const uint8_t *b, size_t o)
{
    const volatile uint32_t *p = (const volatile uint32_t *)(const void *)(b + o);
    return *p;
}
static inline void put32_v(uint8_t *b, size_t o, uint32_t v)
{
    volatile uint32_t *p = (volatile uint32_t *)(void *)(b + o);
    *p = v;
}
static inline uint64_t get64_unaligned_v(const uint8_t *b, size_t o)
{
    /* Stable hi/lo/hi read of an unaligned firmware-owned u64 (e.g. +0x54). */
    for (unsigned i = 0; i < 4u; i++)
    {
        uint32_t hi1 = get32_v(b, o + 4u);
        uint32_t lo = get32_v(b, o);
        uint32_t hi2 = get32_v(b, o + 4u);
        if (hi1 == hi2)
            return ((uint64_t)hi1 << 32) | (uint64_t)lo;
    }
    return ((uint64_t)get32_v(b, o + 4u) << 32) | (uint64_t)get32_v(b, o);
}
static inline void put64_v(uint8_t *b, size_t o, uint64_t v)
{
    volatile uint64_t *p = (volatile uint64_t *)(void *)(b + o);
    *p = v;
}

static inline uint64_t div_round_up64(uint64_t n, uint64_t d) { return (n + d - 1u) / d; }
static inline uint64_t align64(uint64_t n, uint64_t a) { return (n + a - 1u) & ~(a - 1u); }
static inline uint64_t compact_va(uint64_t gva) { return gva - G15_COMPACT_BASE; }
static inline uint32_t stamp_of(uint32_t ordinal) { return ordinal * 0x100u; }

static inline int stamp_reached(uint32_t obs, uint32_t own, uint32_t tail)
{
    return (uint32_t)(obs - own) <= (uint32_t)(tail - own);
}

static inline int ring_passed(uint32_t cur, uint32_t start, uint32_t head, uint32_t tail,
                              uint32_t cap)
{
    uint32_t dc = (cur + cap - start) % cap;
    uint32_t dh = (head + cap - start) % cap;
    uint32_t dt = (tail + cap - start) % cap;
    return dh <= dc && dc <= dt;
}

static uint32_t u32_log2(uint32_t v)
{
    uint32_t r = 0u;
    while (v > 1u)
    {
        v >>= 1u;
        r++;
    }
    return r;
}

static uint64_t now_counter(const struct agxw_g17_boot *b)
{
    return (b != NULL && b->ops.counter != NULL) ? b->ops.counter(b->ops.context) : 0u;
}

static void mem_barrier(struct agxw_g17_boot *b)
{
    if (b != NULL && b->ops.barrier != NULL)
        b->ops.barrier(b->ops.context);
}

static int deadline_expired(const struct agxw_g17_boot *b, uint64_t since, uint64_t budget_us,
                            uint32_t polls, uint32_t max_polls)
{
    if (b != NULL && b->ops.counter != NULL && b->ticks_per_us != 0u)
    {
        uint64_t now = b->ops.counter(b->ops.context);
        uint64_t budget_ticks = budget_us * (uint64_t)b->ticks_per_us;
        if (now - since >= budget_ticks)
            return 1;
    }
    return polls >= max_polls;
}

static void job_fault(struct agxw_g17_job *j, enum agxw_g17_job_stage stage, int status,
                      uint64_t detail)
{
    j->trace.stage = (uint32_t)stage;
    if (j->trace.status == 0)
    {
        j->trace.failed_stage = (uint32_t)stage;
        j->trace.status = status;
        j->trace.detail = detail;
    }
    if (j->published)
    {
        struct agxw_g15_job_state *gs = (struct agxw_g15_job_state *)j->g15;
        struct agxw_g15_boot_state *bs =
            (j->boot != NULL) ? (struct agxw_g15_boot_state *)j->boot->g15 : NULL;
        if (gs != NULL && bs != NULL && gs->inflight_is_compute)
        {
            bs->diag_words[4] = gs->last_compute.control_stream_base;
            bs->diag_words[5] = gs->last_compute.control_stream_end;
            bs->diag_words[6] = ((uint64_t)get32_v(gs->q_cp.fw_stamp.mem.cpu, 0u) << 32) |
                                (uint64_t)gs->inflight_cp_stamp;
            bs->diag_words[7] =
                ((uint64_t)get32_v(gs->q_cp.qstate.mem.cpu, QSTATE_READ) << 48) |
                ((uint64_t)get32_v(gs->q_cp.qstate.mem.cpu, QSTATE_WRITE) << 32) |
                (get64_unaligned_v(gs->cp_descriptor.mem.cpu, UMA_COMPLETED_OFF) & 0xffffffffu);
        }
        j->faulted = 1u;
        j->trace.faulted = 1u;
        j->trace.retained = 1u;
        if (j->boot != NULL)
            agxw_g15_boot_fault(j->boot, AGXW_G17_BOOT_ERR_REPORT, detail);
    }
}

/* ---- Allocation & UAT mapping helpers ---------------------------------------------- */

static int alloc_mem(struct agxw_g17_job *j, uint32_t purpose, uint64_t bytes,
                     struct agxw_g17_job_memory *out)
{
    memset(out, 0, sizeof(*out));
    if (j->ops.allocate == NULL || bytes == 0u || (bytes & (PAGE_SIZE - 1u)) != 0u)
        return AGXW_G17_JOB_ERR_ALLOCATION;
    if (j->ops.allocate(j->ops.context, purpose, bytes, out) != 0)
        return AGXW_G17_JOB_ERR_ALLOCATION;
    if (out->cpu == NULL || out->bytes != bytes || (out->physical & (PAGE_SIZE - 1u)) != 0u)
        return AGXW_G17_JOB_ERR_ALLOCATION;
    if ((j->ops.flags & AGXW_G17_JOB_ZEROED) == 0u)
        memset(out->cpu, 0, (size_t)bytes);
    j->trace.allocations++;
    j->trace.allocated_bytes += bytes;
    return 0;
}

static int alloc_kobj(struct agxw_g17_job *j, uint64_t bytes, uint32_t prot_class, int need_lower,
                      struct g15_kobj *out)
{
    struct agxw_g15_boot_state *bs = (struct agxw_g15_boot_state *)j->boot->g15;
    uint32_t pages = (uint32_t)(bytes / PAGE_SIZE);
    int st;

    memset(out, 0, sizeof(*out));
    st = alloc_mem(j, AGXW_G17_JOB_MEM_KERNEL, bytes, &out->mem);
    if (st != 0)
        return st;
    out->va = agxw_g15_boot_reserve_fw_va(bs, bytes);
    if (out->va == 0u)
        return AGXW_G17_JOB_ERR_MAPPING;
    if (agxw_g15_boot_map_fw(j->boot, out->va, out->mem.physical, pages, prot_class) != 0)
        return AGXW_G17_JOB_ERR_MAPPING;
    j->trace.kernel_mappings++;
    if (need_lower)
    {
        out->lower_va = agxw_g15_boot_reserve_lower_va(bs, bytes);
        if (out->lower_va == 0u)
            return AGXW_G17_JOB_ERR_MAPPING;
        if (agxw_g15_boot_map_lower(j->boot, out->lower_va, out->mem.physical, pages) != 0)
            return AGXW_G17_JOB_ERR_MAPPING;
        j->trace.kernel_mappings++;
    }
    return 0;
}

static int map_user_obj_into(struct agxw_g17_job *j, struct agxw_kernel_uat_mapper *mapper,
                             const struct agxw_g17_job_object *o, int allow_aliased)
{
    static const struct ntasi_agx_uat_params geometry = {42u, 42u};
    uint32_t pages = (uint32_t)(o->bytes / PAGE_SIZE);
    if (pages == 0u || pages > AGXW_G17_JOB_JOURNAL)
        return AGXW_G17_JOB_ERR_MAPPING;

    for (uint32_t p = 0; p < pages; p++)
        j->pages[p] = o->memory.physical + (uint64_t)p * PAGE_SIZE;

    if (allow_aliased)
    {
        int all_match = 1;
        for (uint32_t p = 0; p < pages; p++)
        {
            uint64_t va = o->va + (uint64_t)p * PAGE_SIZE;
            uint64_t pa = 0u, pte = 0u, expected_pte = 0u;
            if (ntasi_agx_uat_pte_encode(&geometry, j->pages[p], &g15_user_prot, &expected_pte) != 0)
                return AGXW_G17_JOB_ERR_MAPPING;
            if (agxw_kernel_uat_translate(mapper, va, &pa, &pte) != AGXW_KERNEL_UAT_OK ||
                pa != j->pages[p] || pte != expected_pte)
            {
                all_match = 0;
                break;
            }
        }
        if (all_match)
        {
            if (agxw_kernel_uat_adopt_mapping(mapper, o->va, pages) != 0)
                return AGXW_G17_JOB_ERR_MAPPING;
            return 0;
        }
    }

    int st = agxw_kernel_uat_map_pages(mapper, o->va, j->pages, pages, &g15_user_prot, j->journal,
                                       pages);
    if (st == AGXW_KERNEL_UAT_ERR_CONFLICT && allow_aliased)
    {
        st = agxw_kernel_uat_adopt_mapping(mapper, o->va, pages);
        if (st == 0)
            st = agxw_kernel_uat_reconcile_pages(mapper, o->va, j->pages, pages, &g15_user_prot,
                                                 j->journal, pages);
    }
    if (st != 0)
        return AGXW_G17_JOB_ERR_MAPPING;
    return 0;
}

static int alloc_user_obj(struct agxw_g17_job *j, struct agxw_g15_job_state *gs, uint32_t purpose,
                          uint64_t va, uint64_t bytes, uint32_t guards,
                          struct agxw_g17_job_object *out)
{
    int st;
    memset(out, 0, sizeof(*out));
    if (gs->all_object_count >= AGXW_G17_JOB_MAX_USER_OBJECTS)
        return AGXW_G17_JOB_ERR_MAPPING;
    st = alloc_mem(j, purpose, bytes, &out->memory);
    if (st != 0)
        return st;
    out->va = va;
    out->bytes = bytes;
    out->guards = guards;
    out->flags = AGXW_G17_BUNDLE_RW;
    st = map_user_obj_into(j, j->vm, out, 0);
    if (st != 0)
        return st;
    out->mapped = 1u;
    j->trace.user_mappings++;
    gs->all_objects[gs->all_object_count++] = out;
    return 0;
}

static int map_obj_fw_alias(struct agxw_g17_job *j, const struct agxw_g17_job_object *objs,
                            uint32_t count, uint32_t prot_class, uint64_t *out_fw_va)
{
    struct agxw_g15_boot_state *bs = (struct agxw_g15_boot_state *)j->boot->g15;
    uint64_t total = 0u;
    for (uint32_t i = 0; i < count; i++)
        total += objs[i].bytes;
    uint64_t base = agxw_g15_boot_reserve_fw_va(bs, total);
    if (base == 0u)
        return AGXW_G17_JOB_ERR_MAPPING;
    uint64_t cur = base;
    for (uint32_t i = 0; i < count; i++)
    {
        uint32_t pages = (uint32_t)(objs[i].bytes / PAGE_SIZE);
        if (agxw_g15_boot_map_fw(j->boot, cur, objs[i].memory.physical, pages, prot_class) != 0)
            return AGXW_G17_JOB_ERR_MAPPING;
        cur += objs[i].bytes;
        j->trace.kernel_mappings++;
    }
    *out_fw_va = base;
    return 0;
}

static int alloc_work_obj(struct agxw_g17_job *j, struct agxw_g15_job_state *gs, uint64_t va,
                          struct agxw_g17_job_object *uobj, struct g15_kobj *kobj)
{
    uint64_t fw_va = 0u;
    int st;

    memset(kobj, 0, sizeof(*kobj));
    st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_KERNEL, va, PAGE_SIZE, 1u, uobj);
    if (st != 0)
        return st;
    st = map_obj_fw_alias(j, uobj, 1u, AGXW_G15_PROT_SHARED_CACHED, &fw_va);
    if (st != 0)
        return st;
    /* Also alias into ctx0 lower VA at the identical GVA so either client or ctx0 DMA resolves it. */
    if (agxw_g15_boot_map_lower(j->boot, uobj->va, uobj->memory.physical, 1u) != 0)
        return AGXW_G17_JOB_ERR_MAPPING;
    j->trace.kernel_mappings++;
    kobj->mem = uobj->memory;
    kobj->va = fw_va;
    kobj->lower_va = uobj->va;
    return 0;
}

/* ---- VM coverage validation -------------------------------------------------------- */

static int mapper_covers(struct agxw_kernel_uat_mapper *mapper, uint64_t va, uint64_t size,
                         int write)
{
    if (mapper == NULL || size == 0u || va < G15_VM_START || va >= G15_VM_END ||
        size > G15_VM_END - va)
        return 0;
    uint64_t cur = va & ~(PAGE_SIZE - 1u);
    uint64_t end = align64(va + size, PAGE_SIZE);
    if (end < cur || end > G15_VM_END + PAGE_SIZE)
        return 0;
    while (cur < end)
    {
        uint64_t pa = 0u, pte = 0u;
        if (agxw_kernel_uat_translate(mapper, cur, &pa, &pte) != AGXW_KERNEL_UAT_OK ||
            ((pte >> 6) & 3u) != 2u || ((pte >> 55) & 1u) == 0u || ((pte >> 11) & 1u) == 0u)
            return 0;
        if (write && ((pte >> 54) & 1u) == 0u && ((pte >> 53) & 1u) == 0u)
            return 0;
        cur += PAGE_SIZE;
    }
    return 1;
}

static int check_range(struct agxw_g17_job *j, struct agxw_kernel_uat_mapper *mapper, uint64_t va,
                       uint64_t size, int write)
{
    if (j != NULL && j->vm_covers != NULL)
        return j->vm_covers(j->vm_covers_context, va, size, write) != 0;
    return mapper_covers(mapper, va, size, write);
}

/* ---- Geometry, PB/UMA initialization, and work encoders ---------------------------- */

static void compute_geometry(const struct agxw_g17_render_command *u, uint64_t heap_gva,
                             uint32_t clusters, struct g15_geometry *g)
{
    uint32_t w = u->width;
    uint32_t h = u->height;
    uint32_t l = u->layers;
    uint32_t empty = (u->flags & AGXW_G17_RENDER_PROCESS_EMPTY_TILES) != 0u ? 1u : 0u;
    uint32_t log2s = u32_log2(u->samples > 0u ? u->samples : 1u);

    memset(g, 0, sizeof(*g));
    g->tx = (uint32_t)div_round_up64(w, 32u);
    g->ty = (uint32_t)div_round_up64(h, 32u);
    g->bx = (uint32_t)align64(div_round_up64(g->tx, 4u), 4u);
    g->by = (uint32_t)align64(div_round_up64(g->ty, 4u), 4u);
    g->sx = g->bx * (u->utile_width == 16u ? 2u : 1u);
    g->sy = g->by * (u->utile_height == 16u ? 2u : 1u);
    g->e = (4u * (uint64_t)g->sx) * (4u * (uint64_t)g->sy);
    g->pixels = (w - 1u) | ((h - 1u) << 16);
    g->screen = (g->tx - 1u) | ((g->ty - 1u) << 12);
    g->x_blocks = ((uint64_t)g->bx << 10) | ((uint64_t)g->bx << 18) | (3u * (uint64_t)g->bx);
    g->y_blocks = ((uint64_t)g->by << 18) | ((uint64_t)g->by << 10) | (3u * (uint64_t)g->by);
    g->blocks = g->bx * g->by;
    g->tiles = g->tx * g->ty;
    g->region_stride = (uint32_t)((5u * g->e) / 64u);
    g->tpc_stride = (uint32_t)(g->e / 8u);
    g->isp_blocks = ((g->sx & 0x3fdu) << 16) | (g->sy & 0x3fdu);
    g->utile_config =
        (u->utile_width == 32u ? 0x2000u : 0x1000u) | (u->utile_height == 32u ? 0x8000u : 0x4000u) |
        log2s;
    g->tilemap_bytes = align64(5u * g->e * (uint64_t)l, 0x1000u);
    /* T6031 G15C has 4 clusters; T6030 G15S has 2 clusters. */
    g->tpc_bytes = (uint64_t)clusters * g->e * 8u * (uint64_t)l;
    g->layer_metadata = heap_gva + (l > 1u ? 0x200u : 0u);
    g->layer_mode = (l == 1u) ? 0x8000u : (0xc000u | (empty ? 0x2000u : 0x1000u) | (l - 1u));
    g->tilebuffer_control =
        (uint32_t)div_round_up64((uint64_t)u->sample_size * u->utile_width * u->utile_height *
                                     u->samples,
                                 2048u) |
        (log2s << 17);
    g->tile_mode = 0x280u | (l > 1u ? 1u : 0u) | (empty ? (1u << 16) : 0u);
    g->isp_control = 0xc000u | (u->flags & (1u << 18));
    /* G15C multi-cluster tile-state base 0x36011 (221201, matching Linux g15/encode.rs
     * and g17/fw/render.rs TILE_STATE_BASE_25G83). Single-cluster 0x3717f stalls FS on
     * large passes (>80 tiles wide and >4096 tiles, e.g. 3456x2048 and 3456x2234). */
    g->native_tiles = UINT64_C(0x36011) | ((uint64_t)(l > 1u ? 1u : 0u) << 32) |
                      ((uint64_t)(g->tx - 1u) << 44) | ((uint64_t)(g->ty - 1u) << 53) |
                      UINT64_C(137438953472) | ((uint64_t)(g->utile_config & 0xf000u) << 28);
}

static uint64_t prog_addr(uint64_t usc_base, const struct agxw_g17_uapi_program *p)
{
    return usc_base + (uint64_t)(p->usc & ~63u);
}

static uint64_t prog_rsrc(const struct agxw_g17_render_command *u,
                          const struct agxw_g17_uapi_program *p)
{
    if ((u->flags & AGXW_G17_RENDER_RSRC_SPEC_HI) != 0u)
        return p->resource_spec;
    return p->resource_spec & UINT64_C(0xffffffff);
}

static void init_uma_pool(uint8_t *state_cpu, uint32_t state_bytes, uint8_t *list_cpu,
                          uint64_t pool_gva, uint32_t pool_chunks)
{
    uint32_t seed_pages = pool_chunks * 1024u; /* 4 MiB / 4 KiB = 1024 pages per chunk */
    uint32_t rows = pool_chunks * 2u;          /* 4 MiB / 2 MiB = 2 rows per chunk */
    memset(state_cpu, 0, state_bytes);
    memset(list_cpu, 0, 0x4000u);
    for (uint32_t i = 0; i < seed_pages; i++)
        put64(state_cpu, (size_t)i * 8u, pool_gva + (uint64_t)i * 0x1000u);
    for (uint32_t i = 0; i < rows; i++)
        put64(list_cpu, (size_t)i * 64u, (UINT64_C(1) << 61) | (pool_gva + (uint64_t)i * 0x200000u));
}

static void encode_uma_manager(uint8_t *out, uint64_t self_va, uint32_t slot, uint64_t state_gva,
                               uint32_t state_bytes, uint32_t pool_chunks, uint64_t list_gva,
                               uint64_t submitted_fw, uint32_t compute_excl)
{
    uint32_t state_entries = state_bytes / 8u;
    uint32_t seed_pages = pool_chunks * 1024u;
    uint32_t rows = pool_chunks * 2u;
    memset(out, 0, CP_DESCRIPTOR_SIZE);
    put64(out, 0x00u, self_va);
    put32(out, 0x08u, slot);
    put32(out, 0x10u, 2u);
    put64(out, 0x14u, state_gva);
    put32(out, 0x1cu, state_entries);
    put32(out, 0x24u, seed_pages);
    put32(out, 0x2cu, seed_pages);
    put64(out, 0x30u, list_gva);
    put32(out, 0x40u, 4u);
    put32(out, 0x48u, rows * 8u);
    put64(out, 0x4cu, submitted_fw);
    put32(out, 0x5cu, compute_excl);
    put32(out, 0x84u, 1u);
    put32(out, 0x94u, 2u);
}

static void init_pb_shared(struct agxw_g15_job_state *gs, uint64_t heap_gva)
{
    uint8_t *pages_cpu = gs->pb_pages.memory.cpu;
    uint8_t *blocks_cpu = gs->pb_blocks.mem.cpu;
    uint8_t *rec = gs->pb_records.mem.cpu;
    uint64_t rec_va = gs->pb_records.va;
    uint32_t num_pages = G15_PB_BLOCKS * G15_PB_PAGES_PER_BLOCK;

    memset(pages_cpu, 0, G15_PB_PAGE_LIST_SIZE);
    for (uint32_t i = 0; i < num_pages; i++)
    {
        uint32_t v = (uint32_t)(compact_va(heap_gva + (uint64_t)i * G15_PB_PAGE_BYTES) /
                                G15_PB_PAGE_BYTES);
        put32(pages_cpu, (size_t)i * 4u, v);
    }
    memset(blocks_cpu, 0, G15_PB_BLOCK_LIST_SIZE);
    for (uint32_t b = 0; b < G15_PB_BLOCKS; b++)
    {
        uint32_t v = (uint32_t)(compact_va(heap_gva + (uint64_t)b * G15_PB_BLOCK_BYTES) /
                                G15_PB_PAGE_BYTES);
        put64(blocks_cpu, (size_t)b * 8u, (uint64_t)v);
    }

    memset(rec, 0, 0x500u);
    /* block_ctl at +0x100: [0]=blocks, [4]=producer=blocks */
    put32(rec, 0x100u, G15_PB_BLOCKS);
    put32(rec, 0x104u, G15_PB_BLOCKS);
    /* counter at +0x200: 1 */
    put64(rec, 0x200u, 1u);

    /* J516c 26B123 pb_manager layout. */
    put32(rec, 0x00u, 0u);
    put32(rec, 0x08u, 0u); /* slot = 0 (single shared PB manager) */
    put32(rec, 0x0cu, 0u); /* parameter_id = 0 */
    put32(rec, 0x10u, 0u);
    put32(rec, 0x14u, 0u);
    put64(rec, 0x1cu, gs->pb_pages_fw);
    put64(rec, 0x24u, gs->pb_pages.va);
    put32(rec, 0x2cu, G15_PB_PAGE_LIST_SIZE);
    put32(rec, 0x30u, num_pages);
    put32(rec, 0x34u, G15_PB_K);
    put32(rec, 0x38u, 0u);
    put32(rec, 0x3cu, 0u);
    put64(rec, 0x40u, gs->pb_blocks.va);
    put64(rec, 0x48u, rec_va + 0x100u);
    put32(rec, 0x50u, G15_PB_MAX_PAGES - 1u);
    put32(rec, 0x54u, (uint32_t)G15_PB_BLOCK_BYTES);
    put64(rec, 0x60u, rec_va + 0x200u);
    put32(rec, 0x78u, G15_PB_MAX_PAGES);
    put32(rec, 0x7cu, G15_PB_MAX_PAGES);
}

static void encode_initbm(uint8_t *out, uint32_t ctx, uint32_t param_id, uint64_t pb_mgr_va,
                          uint32_t target_stamp)
{
    memset(out, 0, INITBM_SIZE);
    put32(out, 0x00u, 6u); /* INIT_BM */
    put32(out, 0x04u, ctx);
    put32(out, 0x08u, param_id);
    put32(out, 0x0cu, 0u); /* start_block = 0 */
    put32(out, 0x10u, 0u); /* mode = 0 (full rebuild) */
    put64(out, 0x14u, pb_mgr_va);
    put32(out, 0x1cu, target_stamp);
}

static void encode_barrier(uint8_t *out, uint64_t stamp_va, uint32_t wait, uint32_t event,
                           uint32_t own, uint32_t uuid, uint32_t type)
{
    memset(out, 0, BARRIER_SIZE);
    put32(out, 0x00u, 4u); /* BARRIER */
    put64(out, 0x04u, stamp_va);
    put64(out, 0x0cu, stamp_va);
    put32(out, 0x14u, wait);
    put32(out, 0x20u, event);
    put32(out, 0x24u, own);
    put32(out, 0x28u, uuid);
    put32(out, 0x3cu, type);
}

static void init_queue_26b123(struct g15_queue *q, uint64_t sched_ctx_va, uint32_t uuid)
{
    uint8_t *qi = q->qinfo.mem.cpu;
    uint8_t *qs = q->qstate.mem.cpu;
    uint8_t *jl = q->job_list.mem.cpu;

    memset(qi, 0, QINFO_SIZE);
    /* J516c 26B123 QueueInfo header layout:
     * +0x00 state, +0x08 ring, +0x10 job_list, +0x18 qinfo+0x80,
     * +0x2c 0xffffffff, +0x30 2, +0x34 2, +0x38 0xffff000000000000,
     * +0x44 2, +0x48 0xffffffff, +0x4c uuid, +0x78 sched_ctx. */
    put64(qi, 0x00u, q->qstate.va);
    put64(qi, 0x08u, q->ring.va);
    put64(qi, 0x10u, q->job_list.va);
    put64(qi, 0x18u, q->qinfo.va + 0x80u);
    put32(qi, 0x2cu, 0xffffffffu);
    put32(qi, 0x30u, 2u);
    put32(qi, 0x34u, 2u);
    put64(qi, 0x38u, UINT64_C(0xffff000000000000));
    put32(qi, 0x44u, 2u);
    put32(qi, 0x48u, 0xffffffffu);
    put32(qi, 0x4cu, uuid);
    put64(qi, 0x78u, sched_ctx_va);

    memset(qs, 0, 0x60u);
    put32(qs, QSTATE_CAP, G15_QUEUE_CAP);

    memset(jl, 0, 0x18u);
    put64(jl, 0x08u, q->job_list.va);
}

static void init_notifier_page(uint8_t *page, uint64_t threshold_va, uint32_t ctx, int is_compute)
{
    memset(page, 0, 0x1000u);
    for (uint32_t e = 0; e < 3u; e++)
    {
        size_t off = (size_t)e * 0x200u;
        uint64_t th = is_compute && e == 2u ? threshold_va : (threshold_va + (uint64_t)e * 8u);
        put64(page, off + 0x00u, th);
        put32(page, off + 0x10u, 0x50u);
        put32(page, off + 0x24u, ctx);
        memset(page + off + 0xa8u, 0xff, 8u);
        put32(page, off + 0x114u, 1u);
    }
}

static void encode_regs(uint8_t *dst, const uint32_t *sel, const uint64_t *val, uint32_t count)
{
    for (uint32_t i = 0; i < count; i++)
    {
        put32(dst, (size_t)i * 12u, sel[i]);
        put64(dst, (size_t)i * 12u + 4u, val[i]);
    }
}

static void encode_render_metadata(uint8_t *w, size_t off, uint64_t user_stamp, uint64_t fw_stamp,
                                   uint32_t target, uint32_t engine, uint32_t uuid)
{
    put64(w, off + 0x00u, user_stamp);
    put64(w, off + 0x08u, fw_stamp);
    put32(w, off + 0x10u, target);
    put32(w, off + 0x14u, 0x70u + engine);
    put32(w, off + 0x1cu, 1u);
    put32(w, off + 0x20u, uuid);
}

static void encode_inline_uma(uint8_t *q, size_t off, uint64_t uma_mgr, uint64_t uma_gpu,
                              uint64_t counter, uint32_t engine)
{
    put64(q, off + 0x00u, uma_mgr);
    put64(q, off + 0x18u, uma_gpu + (engine == 0u ? 0x100u : 0x200u));
    put64(q, off + 0x28u, counter);
    put32(q, off + 0x30u, 0x70u + engine);
    put8(q, off + 0x34u, (uint8_t)engine);
}

static void encode_render_timestamps(uint8_t *q, size_t off, uint64_t work, uint64_t queue,
                                     uint32_t uuid, uint32_t engine, uint32_t aux_off)
{
    uint64_t control = (engine == 0u) ? 0x8c0u : 0xc08u;
    uint64_t pair = (engine == 0u) ? 0x8c8u : 0xc10u;
    uint64_t context = (engine == 0u) ? 0x83cu : 0xb84u;

    for (uint32_t end = 0; end < 2u; end++)
    {
        size_t base = off + (end ? 0x50u : 0u);
        put32(q, base + 0x00u, end ? 3u : 0x80000003u);
        put64(q, base + 0x04u, work + control);
        put64(q, base + 0x0cu, work + pair);
        put64(q, base + 0x14u, work + pair + (end ? 8u : 0u));
        put64(q, base + 0x1cu, queue);
        put64(q, base + 0x24u, 0u);
        put64(q, base + 0x2cu, work + aux_off);
        put64(q, base + 0x34u, work + context);
        put64(q, base + 0x44u, (uint64_t)uuid);
    }
    put32(q, off + 0x4cu, 1u);
}

static void encode_ta_work(struct agxw_g15_boot_state *bs, struct agxw_g15_job_state *gs,
                           struct g15_render_unit *ru,
                           const struct agxw_g17_render_command *u, const struct g15_geometry *geo,
                           uint32_t ctx, uint32_t target, uint64_t ta_counter, uint32_t uuid)
{
    uint8_t *w = gs->scratch_ta_work;
    uint8_t *q = gs->scratch_ta_seq;
    uint64_t scratch = ru->scene_user.va;
    uint64_t scratch_word =
        1u | ((scratch + (((scratch & (UINT64_C(1) << 42)) != 0u) ? 0u : UINT64_C(0x7000000000))) &
              UINT64_C(0x7ffffffffe)) |
        ((scratch & (UINT64_C(1) << 42)) >> 3);
    uint64_t val[79] = {
        1u,
        0x200u,
        compact_va(ru->tilemap[0].va),
        compact_va(ru->tilemap[0].va),
        0u, /* 0x1c041 (G15C multi-cluster) */
        0u, /* 0x1c9d0 */
        compact_va(ru->tpc[0].va),
        compact_va(ru->heap_meta.va) | (UINT64_C(1) << 63),
        compact_va(ru->heap_meta.va) | (UINT64_C(1) << 63),
        UINT64_C(0x003a0012006b0003),
        1u,
        (uint64_t)geo->utile_config,
        u->multisample_control,
        compact_va(ru->pre[0].va),
        compact_va(ru->pre[0].va),
        compact_va(ru->pre[1].va),
        compact_va(ru->pre[1].va),
        1u,
        compact_va(ru->pre[2].va) | (UINT64_C(1) << 50),
        0u,
        compact_va(u->vdm_base) & ~UINT64_C(3),
        0u, /* 0x1c948 */
        0u, /* 0x1c888 */
        1u, /* 0x1c890: G15C non-clustered mode */
        0u, /* 0x1c918 */
        compact_va(geo->layer_metadata),
        compact_va(geo->layer_metadata),
        0u, /* 0x1c089 */
        0u, /* 0x1c9e0 */
        0u, /* 0x16c41 */
        0u, /* 0x1ca40 */
        (uint64_t)(G15_PB_BLOCKS * G15_PB_PAGES_PER_BLOCK), /* 0x1c9a8: PBREQ initial PB pages */
        0u, /* 0x1c920 */
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        0x8860u,
        (uint64_t)geo->region_stride,
        (uint64_t)geo->region_stride,
        0x88u,
        (uint64_t)(2u | (u->ppp_control & 0x201u)),
        (uint64_t)geo->pixels,
        (uint64_t)geo->screen,
        geo->x_blocks,
        geo->y_blocks,
        (uint64_t)geo->blocks,
        (uint64_t)geo->tpc_stride,
        0x100u,
        (uint64_t)geo->layer_mode,
        0u,
        UINT64_MAX,
        UINT64_MAX,
        0u,
        0x1cu,
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        8u,
        0xff0000u,
        0u, /* shared PB manager parameter_id = 0 */
        compact_va(ru->scene_list.va),
        compact_va(ru->scene_list.va),
        scratch_word,
        UINT64_C(0x6000400020),
        UINT64_C(0x200000001),
        (uint64_t)uuid,
        (uint64_t)uuid,
        (uint64_t)uuid,
        G15_USC_BASE,
        33u, /* 0x14308: 26B123 shared render UMA free-list slot */
    };
    uint64_t act_ta = bs->init[AGXW_G15_ID_ACTIVITY_TILER].va + 4u;
    uint64_t work = ru->ta_work.va;

    memset(w, 0, TA_WORK_SIZE);
    memset(q, 0, TA_SEQ_SIZE);

    encode_regs(w + TA_REGS_OFF, g15_ta_sel, val, 79u);
    put32(w, 0x00u, 0u); /* work_type::TA */
    put64(w, 0x04u, ta_counter);
    put32(w, 0x0cu, ctx);
    put64(w, 0x10u, gs->render_notifier.va + NOTIFIER_TA_REC);
    put32(w, 0x18u, 0u); /* parameter_id = 0 */
    put64(w, 0x20u, gs->pb_records.va);
    put64(w, 0x28u, ru->scene.va);
    put64(w, 0x30u, ru->scene.va + 0x100u);
    put64(w, 0x740u, ru->ta_work.lower_va + TA_REGS_OFF);
    put16(w, 0x748u, 79u);
    put16(w, 0x74au, (uint16_t)(79u * 12u));
    put64(w, 0x760u, ru->tpc_fw);
    put64(w, 0x768u, geo->tpc_bytes);
    put64(w, 0x770u, ru->ta_seq.va);
    put32(w, 0x778u, TA_SEQ_SIZE);
    put32(w, 0x77cu, 0x71u);
    put32(w, 0x780u, target);
    put64(w, 0x7a8u, compact_va(ru->pre[0].va));
    encode_render_metadata(w, 0x878u, gs->render_notifier.va + NOTIFIER_TA_STAMP,
                           gs->q_ta.fw_stamp.va, target, 0u, uuid);
    put64(w, 0x8c8u, ru->scene.va + 0x600u);
    put64(w, 0x8d0u, ru->scene.va + 0x608u);
    put64(w, 0x8feu, gs->r_descriptor.va);
    put8(w, 0x906u, 1u);
    put64(w, 0x90fu, ru->aux_fw + 0x100u);
    /* V26B123: 8-byte binding generation at 0x917 */
    put64(w, TA_GENERATION_OFF, (uint64_t)gs->binding_generation);

    /* TA microsequence */
    put32(q, 0x00u, 5u); /* TA_START */
    put64(q, 0x14u, work + 0x40u);
    put64(q, 0x1cu, gs->pb_records.va);
    put64(q, 0x24u, ru->scene.va);
    put64(q, 0x2cu, act_ta);
    put64(q, 0x34u, gs->q_ta.qinfo.va);
    put64(q, 0x3cu, work + 0x85cu);
    put32(q, 0x44u, ctx);
    put32(q, 0x48u, 1u);
    put32(q, 0x50u, 0u); /* parameter_id = 0 */
    put64(q, 0x64u, work + 0x784u);
    put64(q, 0x6cu, work + 0x8a8u);
    put32(q, 0x7cu, uuid);
    encode_inline_uma(q, 0x190u, gs->r_descriptor.va, ru->aux.va, ta_counter, 0u);
    encode_render_timestamps(q, 0x1ccu, work, gs->q_ta.qinfo.va, uuid, 0u, TA_AUXILIARY_OFF);
    {
        size_t f = TA_FINALIZE_OFF;
        put32(q, f + 0x00u, 6u); /* TA_FINALIZE */
        put64(q, f + 0x04u, ru->scene.va);
        put64(q, f + 0x0cu, gs->pb_records.va);
        put64(q, f + 0x14u, act_ta);
        put64(q, f + 0x1cu, gs->q_ta.qinfo.va);
        put64(q, f + 0x24u, work + 0x85cu);
        put32(q, f + 0x2cu, ctx);
        put64(q, f + 0x34u, work + 0x784u);
        put32(q, f + 0x40u, uuid);
        put64(q, f + 0x48u, gs->q_ta.fw_stamp.va);
        put32(q, f + 0x50u, target);
        put64(q, f + 0x78u, ru->ta_seq.va + 0x190u);
        put32(q, f + 0x80u, (uint32_t)(0u - (uint32_t)f));
        put64(q, f + 0x85u, work + TA_COMPLETION_OFF);
        put8(q, f + 0x8du, 1u);
        put32(q, f + 0x94u, 0x40000002u); /* END */
    }
}

static void encode_fs_work(struct agxw_g15_boot_state *bs, struct agxw_g15_job_state *gs,
                           struct g15_render_unit *ru,
                           const struct agxw_g17_render_command *u, const struct g15_geometry *geo,
                           uint32_t ctx, uint32_t target, uint64_t fs_counter, uint32_t uuid)
{
    uint8_t *w = gs->scratch_fs_work;
    uint8_t *q = gs->scratch_fs_seq;
    uint64_t eot_r = prog_rsrc(u, &u->end_of_tile);
    uint64_t eot_a = prog_addr(G15_USC_BASE, &u->end_of_tile);
    uint64_t bg_r = prog_rsrc(u, &u->background);
    uint64_t bg_a = prog_addr(G15_USC_BASE, &u->background);
    uint64_t pbg_r = prog_rsrc(u, &u->partial_background);
    uint64_t pbg_a = prog_addr(G15_USC_BASE, &u->partial_background);
    uint64_t peot_r = prog_rsrc(u, &u->partial_end_of_tile);
    uint64_t peot_a = prog_addr(G15_USC_BASE, &u->partial_end_of_tile);
    uint64_t val[84] = {
        1u,
        (uint64_t)geo->utile_config,
        eot_r,
        eot_a,
        bg_r,
        bg_a,
        (uint64_t)u->merge_upper_x,
        (uint64_t)u->merge_upper_y,
        0u,
        0u,
        0u,
        0u,
        u->multisample_control,
        (uint64_t)geo->isp_blocks,
        (uint64_t)geo->isp_blocks,
        (uint64_t)geo->screen,
        0u,
        0xff0200u,
        ru->heap_meta.va & ~UINT64_C(63),
        u->scissor_base & ~UINT64_C(3),
        u->depth_bias_base & ~UINT64_C(3),
        (uint64_t)geo->isp_control,
        ((uint64_t)u->height << 32) | (uint64_t)u->width,
        0x100000u,
        (uint64_t)geo->tilebuffer_control,
        (uint64_t)u->depth_dimensions,
        (uint64_t)u->depth_clear,
        (uint64_t)u->stencil_clear,
        u->occlusion_query_base & ~UINT64_C(15),
        u->zls_control,
        0x04040404u,
        0u,
        u->depth.base,
        u->depth.base,
        u->stencil.base,
        u->stencil.base,
        0u,
        0u,
        0u,
        0u,
        (uint64_t)u->depth.stride,
        (uint64_t)u->depth.stride,
        (uint64_t)u->stencil.stride,
        (uint64_t)u->stencil.stride,
        u->depth.compression_base,
        (uint64_t)u->depth.compression_stride,
        u->depth.compression_base,
        (uint64_t)u->depth.compression_stride,
        u->stencil.compression_base,
        (uint64_t)u->stencil.compression_stride,
        u->stencil.compression_base,
        (uint64_t)u->stencil.compression_stride,
        ru->tilemap[0].va,
        geo->layer_metadata,
        (uint64_t)geo->region_stride << 26,
        (uint64_t)geo->tile_mode,
        0u,
        0u,
        0u,
        0x8860u,
        ru->pass_aux.va,
        ru->pass_aux.va,
        0x1cu,
        0u,
        geo->native_tiles,
        0u, /* 0x160b8 (G15C multi-cluster) */
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        8u,
        UINT64_C(0x6000400020),
        UINT64_C(0x200000001),
        (uint64_t)uuid,
        (uint64_t)uuid,
        (uint64_t)uuid,
        0u, /* shared PB manager parameter_id = 0 */
        compact_va(ru->scene_list.va),
        G15_USC_BASE,
        33u, /* 0x14048: 26B123 shared render UMA free-list slot */
    };
    uint64_t act_fs = bs->init[AGXW_G15_ID_ACTIVITY_FRAGMENT].va + 8u;
    uint64_t work = ru->fs_work.va;

    memset(w, 0, FS_WORK_SIZE);
    memset(q, 0, FS_SEQ_SIZE);

    encode_regs(w + FS_REGS_OFF, g15_fs_sel, val, 84u);
    put32(w, 0x00u, 1u); /* work_type::FS */
    put64(w, 0x04u, fs_counter);
    put32(w, 0x0cu, ctx);
    put64(w, 0x14u, ru->fs_seq.va);
    put32(w, 0x1cu, FS_SEQ_SIZE);
    put64(w, 0x20u, gs->render_notifier.va + NOTIFIER_FS_REC);
    put64(w, 0x28u, gs->pb_records.va);
    put64(w, 0x30u, ru->scene.va);
    put64(w, 0x38u, ru->scene.va + 0x100u);
    put64(w, 0x40u, ru->tilemap[0].va);
    put32(w, 0x50u, 1u);
    put32(w, 0x54u, geo->isp_blocks);
    put32(w, 0x60u, (uint32_t)geo->x_blocks);
    put32(w, 0x64u, (uint32_t)geo->y_blocks);
    put32(w, 0x68u, geo->blocks);
    put32(w, 0x78u, geo->tiles);
    put64(w, 0x780u, ru->fs_work.lower_va + FS_REGS_OFF);
    put16(w, 0x788u, 84u);
    put16(w, 0x78au, (uint16_t)(84u * 12u));
    /* Firmware parameter mirrors */
    put64(w, 0x7a0u, u->depth_bias_base);
    put64(w, 0x7b0u, u->scissor_base);
    put64(w, 0x7c0u, u->occlusion_query_base);
    put64(w, 0x8f8u, bg_r);
    put64(w, 0x900u, bg_a);
    put64(w, 0x928u, pbg_r);
    put64(w, 0x930u, pbg_a);
    put64(w, 0x938u, u->zls_control);
    put64(w, 0x940u, 0x04040404u);
    put64(w, 0x948u, u->depth.base);
    put64(w, 0x950u, (uint64_t)u->depth.stride);
    put64(w, 0x958u, (uint64_t)u->depth.compression_stride);
    put64(w, 0x960u, u->depth.base);
    put64(w, 0x968u, u->depth.base);
    put64(w, 0x970u, u->depth.compression_base);
    put64(w, 0x978u, u->stencil.base);
    put64(w, 0x980u, (uint64_t)u->stencil.stride);
    put64(w, 0x988u, (uint64_t)u->stencil.compression_stride);
    put64(w, 0x990u, u->stencil.base);
    put64(w, 0x998u, u->stencil.base);
    put64(w, 0x9a0u, u->stencil.compression_base);
    put64(w, 0x9b8u, (uint64_t)geo->tilebuffer_control);
    put64(w, 0x9c0u, (uint64_t)geo->isp_control);
    put64(w, 0x9c8u, ((uint64_t)u->height << 32) | (uint64_t)u->width);
    put64(w, 0x9d0u, 0x100000u);
    put64(w, 0x9d8u, (uint64_t)geo->tile_mode);
    put64(w, 0x9f4u, eot_r);
    put64(w, 0x9fcu, eot_a);
    put64(w, 0xa14u, peot_r);
    put64(w, 0xa1cu, peot_a);
    put64(w, 0xa28u, ((uint64_t)u->stencil_clear << 32) | (uint64_t)u->depth_clear);
    put64(w, 0xa50u, (uint64_t)u->depth_dimensions);
    encode_render_metadata(w, 0xbc0u, gs->render_notifier.va + NOTIFIER_FS_STAMP,
                           gs->q_fs.fw_stamp.va, target, 1u, uuid);
    put64(w, 0xc10u, ru->scene.va + 0x620u);
    put64(w, 0xc18u, ru->scene.va + 0x628u);
    put64(w, 0xc46u, gs->r_descriptor.va);
    put8(w, 0xc4eu, 1u);
    put64(w, 0xc57u, ru->aux_fw + 0x200u);
    /* V26B123: 8-byte binding generation at 0xc5f, flag=1 at 0xc8b */
    put64(w, FS_GENERATION_OFF, (uint64_t)gs->binding_generation);
    put8(w, FS_FLAG_OFF, 1u);

    /* FS microsequence */
    put32(q, 0x00u, 7u); /* FS_START */
    put64(q, 0x14u, work + 0x80u);
    put64(q, 0x1cu, ru->scene.va);
    put64(q, 0x24u, act_fs);
    put64(q, 0x2cu, work + 0xb70u);
    put64(q, 0x34u, ru->scene.va + 0x54u);
    put64(q, 0x3cu, work + 0xbb0u);
    put64(q, 0x44u, work + 0xbb4u);
    put64(q, 0x4cu, gs->q_fs.qinfo.va);
    put64(q, 0x54u, work);
    put32(q, 0x5cu, ctx);
    put32(q, 0x60u, 1u);
    put32(q, 0x68u, 0u); /* parameter_id = 0 */
    put64(q, 0x7cu, work + 0xa58u);
    put64(q, 0x84u, work + 0xbf0u);
    put32(q, 0xa0u, uuid);
    encode_inline_uma(q, 0x1b0u, gs->r_descriptor.va, ru->aux.va, fs_counter, 1u);
    /* J516c 26B123 microsequence: FS_START advances by 4 + 0x1e0 = 0x1e4,
     * FS_FINALIZE at 0x280 advances by 0xb4 -> END at 0x334. */
    encode_render_timestamps(q, 0x1e4u, work, gs->q_fs.qinfo.va, uuid, 1u, FS_AUXILIARY_OFF);
    {
        size_t f = FS_FINALIZE_OFF;
        put32(q, f + 0x00u, 8u); /* FS_FINALIZE */
        put32(q, f + 0x04u, uuid);
        put64(q, f + 0x0cu, gs->q_fs.fw_stamp.va);
        put32(q, f + 0x14u, target);
        put64(q, f + 0x1cu, ru->scene.va);
        put64(q, f + 0x24u, gs->pb_records.va);
        put32(q, f + 0x2cu, 1u);
        put64(q, f + 0x30u, act_fs);
        put64(q, f + 0x38u, work + 0xbb0u);
        put64(q, f + 0x40u, work + 0xbb4u);
        put64(q, f + 0x48u, work + 0xb70u);
        put64(q, f + 0x50u, gs->q_fs.qinfo.va);
        put64(q, f + 0x58u, work);
        put32(q, f + 0x60u, ctx);
        put64(q, f + 0x64u, work + 0xa58u);
        put64(q, f + 0x98u, ru->fs_seq.va + 0x1b0u);
        put32(q, f + 0xa0u, (uint32_t)(0u - (uint32_t)f));
        put64(q, f + 0xa5u, work + FS_COMPLETION_OFF);
        put32(q, f + 0xadu, 1u);
        put8(q, f + 0xb1u, 1u);
        put16(q, f + 0xb2u, (uint16_t)AGXW_G15_EVENT_FS);
        put32(q, f + 0xb4u, 0x40000002u); /* END */
    }
}

static void encode_scene(struct agxw_g15_job_state *gs, struct g15_render_unit *ru,
                         uint32_t ctx, uint32_t target, uint64_t uma_submitted, int do_initbm)
{
    uint8_t *sc = gs->scratch_scene;
    memset(sc, 0, SCENE_COPY_BYTES);
    put64(sc, 0x00u, ru->scene_user.va);
    put64(sc, 0x08u, ru->scratch_fw);
    put64(sc, 0x28u, compact_va(ru->scene_list.va));
    put64(sc, 0x40u, ru->scene.va + 0x200u);
    put64(sc, 0x500u, uma_submitted);
    if (do_initbm)
        encode_initbm(sc + 0x300u, ctx, 0u, gs->pb_records.va, target);
    encode_barrier(sc + 0x340u, gs->q_ta.fw_stamp.va, target, AGXW_G15_EVENT_TA, target, 0u, 0u);
}

static void encode_compute_work(struct agxw_g15_boot_state *bs, struct agxw_g15_job_state *gs,
                                struct g15_compute_unit *cu,
                                const struct agxw_g17_compute_command *c, uint32_t ctx,
                                uint32_t ordinal, uint32_t target, int is_g15s)
{
    uint8_t *w = gs->scratch_cp_work;
    uint8_t *q = gs->scratch_cp_seq;
    uint64_t work = cu->work.va;
    uint64_t seq_va = work + CP_SEQ_EMBED_OFF;
    uint64_t stats_fw = bs->init[AGXW_G15_ID_ACTIVITY_COMPUTE].va;
    uint64_t pre = cu->preempt.va;
    uint64_t cs_va = cu->ctx_store.va;
    uint64_t ctx_key = ((uint64_t)ctx << 8) | ((uint64_t)(ordinal - 1u) & 0x3fu);
    /* T6031 G15C 4-cluster compute regs (t6031.rs: fresh=true, ptc=0x6000400020,
     * dupm=0x3c000000140, 0x1a0e9=0) + 26B123 HOST_RECORDS + 0x10071=USC_BASE. */
    uint64_t val[35] = {
        pre,
        c->control_stream_base,
        0u, /* fresh=true: zero saved-state pointers */
        0u,
        0u,
        0u,
        UINT64_C(0x154024201),
        UINT64_C(0x10c08860),
        0u, /* fresh=true: 0x101d9 = 0 */
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        0u,
        0u, /* t6031: 0x1a0e9 = 0 */
        0xff0000u,
        UINT64_C(0x6000400020),  /* t6031/t6030: UMA PTC */
        is_g15s ? UINT64_C(0x36000000120) : UINT64_C(0x3c000000140), /* DUPM: 9 cores/cluster on T6030, 10 on T6031 */
        1u,                      /* 0x1a540 */
        1u,                      /* 0x14a9 */
        1u,                      /* 0xa351 */
        ctx_key,                 /* 0x10201: context key */
        ctx_key,                 /* 0x10428: context key */
        1u,                      /* 0x14028: compute UMA free-list slot */
        cu->aux.va | 1u,         /* 0x14070: per-dispatch auxiliary | 1 */
        cs_va + 0xf405u,         /* 0x10099 */
        cs_va + 0x1e400u,        /* 0x10091 */
        cs_va + 0x5u,            /* 0xa5c1 */
        cs_va + 0xf000u,         /* 0xa5c9 */
        cs_va + 0x1e800u,        /* 0x10229 */
        cs_va + 0x1f000u,        /* 0x140a8 */
        G15_USC_BASE,            /* 0x10071: USC_EXEC_BASE_CP */
    };

    memset(w, 0, CP_WORK_COPY_BYTES);
    memset(q, 0, CP_SEQ_SIZE);

    encode_regs(w + CP_REGS_OFF, g15_cp_sel, val, 35u);
    put32(w, 0x00u, 3u); /* work_type::COMPUTE */
    put32(w, 0x0cu, ctx);
    put64(w, 0x10u, gs->compute_notifier.va + NOTIFIER_CP_REC);
    put64(w, 0x720u, cu->work.lower_va + CP_REGS_OFF);
    put16(w, 0x728u, 35u);
    put16(w, 0x72au, (uint16_t)(35u * 12u));
    put64(w, 0x760u, seq_va);
    put32(w, 0x768u, CP_SEQ_SIZE);
    put64(w, 0x798u, pre);
    put64(w, 0x7a0u, c->control_stream_end - 4u);
    put64(w, 0x7c8u, UINT64_C(0x154024201));
    put32(w, 0x7e8u, 0xffffffffu);
    put64(w, 0x800u, gs->compute_notifier.va + NOTIFIER_CP_STAMP);
    put64(w, 0x808u, gs->q_cp.fw_stamp.va);
    put32(w, 0x810u, target);
    put32(w, 0x814u, AGXW_G15_EVENT_COMPUTE);
    put32(w, 0x818u, 0u);
    put32(w, 0x81cu, 1u);
    put64(w, 0x820u, ((uint64_t)(ordinal - 1u) << 32) | 1u);
    put64(w, 0x834u, cu->its.va);
    put64(w, 0x83cu, cu->its.va + 8u);
    put64(w, 0x86au, gs->cp_descriptor.va);
    put8(w, 0x872u, 1u);
    put64(w, 0x873u, 0x1588000u);
    put64(w, 0x87bu, 0xef8000u);
    put64(w, 0x883u, cu->aux_fw);
    /* V26B123: 8-byte binding generation at 0x88b */
    put64(w, CP_GENERATION_OFF, (uint64_t)gs->binding_generation);

    /* Compute microsequence (embedded at work + 0x900) */
    put32(q, 0x00u, 0x0bu); /* COMPUTE_START */
    put64(q, 0x14u, work + 0x20u);
    put64(q, 0x1cu, stats_fw);
    put64(q, 0x24u, gs->q_cp.qinfo.va);
    put32(q, 0x2cu, ctx);
    put32(q, 0x30u, 1u); /* fault_mask */
    put32(q, 0x38u, ordinal - 1u);
    put32(q, 0x3cu, 0u);
    put64(q, 0x44u, work + 0x76cu);
    put32(q, 0x50u, 1u);
    put32(q, 0x158u, 0u); /* attachment count */
    put64(q, 0x160u, gs->cp_descriptor.va);
    put64(q, 0x178u, cu->aux.va);
    put64(q, 0x188u, cu->ctx_store.va);
    put64(q, 0x190u, cu->ctx_store.va + 0xf400u);
    put64(q, 0x198u, cu->ctx_store.va + 0x1e800u);
    put64(q, 0x1a0u, cu->ctx_store.va + 0x1f000u);
    put64(q, 0x1a8u, work + CP_TARGET_OFF);
    put32(q, 0x1b8u, AGXW_G15_EVENT_COMPUTE);
    /* Start & end timestamp records at 0x1bc & 0x20c */
    for (uint32_t end = 0; end < 2u; end++)
    {
        size_t off = end ? 0x20cu : 0x1bcu;
        put32(q, off + 0x00u, end ? 3u : 0x80000003u);
        put64(q, off + 0x04u, work + 0x82cu);
        put64(q, off + 0x0cu, work + 0x834u);
        put64(q, off + 0x14u, work + (end ? 0x83cu : 0x834u));
        put64(q, off + 0x1cu, gs->q_cp.qinfo.va);
        put64(q, off + 0x24u, 0u);
        put64(q, off + 0x2cu, work + CP_AUXILIARY_OFF);
        put64(q, off + 0x34u, work + 0x7dcu);
        put64(q, off + 0x44u, 1u);
    }
    put32(q, 0x208u, 1u);
    {
        size_t f = CP_FINALIZE_OFF;
        put32(q, f + 0x00u, 0x0cu); /* COMPUTE_FINALIZE */
        put64(q, f + 0x04u, stats_fw);
        put64(q, f + 0x0cu, gs->q_cp.qinfo.va);
        put32(q, f + 0x14u, ctx);
        put64(q, f + 0x18u, work + 0x76cu);
        put32(q, f + 0x24u, 1u);
        put64(q, f + 0x2cu, gs->q_cp.fw_stamp.va);
        put32(q, f + 0x34u, target);
        put64(q, f + 0x5cu, work + 0x86au);
        put32(q, f + 0x64u, (uint32_t)(0u - (uint32_t)f));
        put8(q, f + 0x68u, 0u);
        put64(q, f + 0x69u, work + CP_TARGET_OFF);
        put64(q, f + 0x71u, work + CP_COMPLETION_OFF);
        put32(q, 0x2d4u, 0x40000002u); /* END */
    }
    memcpy(w + CP_SEQ_EMBED_OFF, q, CP_SEQ_SIZE);
}

/* ---- Pass/Compute per-use scratch scrubs (NEVER reset allocator/list/PB state) ----- */

static void scrub_render_pass(struct g15_render_unit *ru)
{
    if (ru->tpc_dirty != 0u)
    {
        uint64_t rem = ru->tpc_dirty;
        for (uint32_t i = 0; i < G15_TPC_CHUNKS && rem > 0u; i++)
        {
            uint64_t n = rem < CHUNK_4M ? rem : CHUNK_4M;
            memset(ru->tpc[i].memory.cpu, 0, (size_t)n);
            rem -= n;
        }
        ru->tpc_dirty = 0u;
    }
    if (ru->tilemap_dirty != 0u)
    {
        uint64_t rem = ru->tilemap_dirty;
        for (uint32_t i = 0; i < G15_TILEMAP_CHUNKS && rem > 0u; i++)
        {
            uint64_t n = rem < CHUNK_4M ? rem : CHUNK_4M;
            memset(ru->tilemap[i].memory.cpu, 0, (size_t)n);
            rem -= n;
        }
        ru->tilemap_dirty = 0u;
    }
    memset(ru->aux.memory.cpu, 0, 0x4000u);
    memset(ru->scene_list.memory.cpu, 0, 0x4000u);
    memset(ru->pass_aux.memory.cpu, 0, 0x20000u);
    memset(ru->heap_meta.memory.cpu, 0, 0x4000u);
    memset(ru->scene_user.memory.cpu, 0, 0x10000u);
    memset(ru->scene.mem.cpu, 0, SCENE_SIZE);
    for (uint32_t i = 0; i < 3u; i++)
        memset(ru->pre[i].memory.cpu, 0, 0x4000u);
    ru->clean = 1u;
}

static void scrub_compute_unit(struct g15_compute_unit *cu)
{
    memset(cu->its.mem.cpu, 0, 16u);
    memset(cu->aux.memory.cpu, 0, 0x4000u);
    memset(cu->ctx_store.memory.cpu, 0, 0x40000u);
    /* Linux m3_compute.rs:202,258: preemption buffer requires 0xcc fill pattern. */
    memset(cu->preempt.memory.cpu, 0xcc, 0x4000u);
}

/* ---- Context registration (zero-stamp barrier on TA queue, matching g16/engine.rs) - */

static int register_sched_ctx(struct agxw_g17_job *j, struct agxw_g15_job_state *gs)
{
    struct agxw_g17_boot *b = j->boot;
    uint64_t zero_va = gs->legacy_empty.va;
    uint64_t start = now_counter(b);
    uint32_t polls = 0u;

    encode_barrier(gs->reg_barrier.mem.cpu, zero_va, 0u, 0x80u, 0u, 0u, 0u);
    put64_v(gs->q_ta.ring.mem.cpu, 0u, gs->reg_barrier.va);
    mem_barrier(b);
    put32_v(gs->q_ta.qstate.mem.cpu, QSTATE_WRITE, 1u);
    mem_barrier(b);

    if (agxw_g15_boot_submit_channel(b, AGXW_G15_CHANNEL_TA, gs->q_ta.qinfo.va, 0u, 1u, 0u) != 0)
        return AGXW_G17_JOB_ERR_FIRMWARE;
    j->trace.doorbells++;

    for (;;)
    {
        if (agxw_g15_boot_poll(b) != 0 || agxw_g15_boot_halted(b))
            return AGXW_G17_JOB_ERR_FIRMWARE;
        uint32_t sc0 = get32_v(gs->sched_ctx.mem.cpu, 0u);
        int registered = ((sc0 & 0xffu) != 0xffu) && (((sc0 >> 8) & 0xffu) != 0xffu) &&
                         (((sc0 >> 16) & 0xffu) == 4u);
        uint32_t rd = get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_READ);
        uint32_t wr = get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_WRITE);
        if (registered && rd == 1u && wr == 1u &&
            agxw_g15_boot_channel_idle(b, AGXW_G15_CHANNEL_TA))
        {
            gs->q_ta.head = 1u;
            return 0;
        }
        polls++;
        if (deadline_expired(b, start, REGISTER_TIMEOUT_US, polls, 4000u))
            return AGXW_G17_JOB_ERR_TIMEOUT;
        agxw_g17_boot_sleep(b, 500u);
    }
}

/* ---- Command validation ------------------------------------------------------------ */

static int validate_render_cmd(struct agxw_g17_job *j, struct agxw_kernel_uat_mapper *mapper,
                               const void *payload, size_t bytes,
                               struct agxw_g17_render_command *out,
                               struct agxw_g17_job_refusal *refusal)
{
    struct agxw_g17_render_command cmd;
    struct g15_geometry geo;
    int st;

    if (refusal != NULL)
        memset(refusal, 0, sizeof(*refusal));
    if (payload == NULL && bytes != 0u)
    {
        if (refusal != NULL)
            refusal->status = AGXW_G17_JOB_ERR_TRANSLATE;
        return AGXW_G17_JOB_ERR_TRANSLATE;
    }

    st = agxw_g17_parse_render_command((const uint8_t *)payload, bytes, &cmd);
    if (st != 0)
    {
        if (refusal != NULL)
        {
            refusal->status = AGXW_G17_JOB_ERR_TRANSLATE;
            refusal->translate_status = st;
            refusal->detail.step = AGXW_G17_TRANSLATE_STEP_PARSE;
        }
        return AGXW_G17_JOB_ERR_TRANSLATE;
    }
    if (cmd.prior_vdm != 0u || cmd.prior_cdm != 0u)
    {
        if (refusal != NULL)
        {
            refusal->status = AGXW_G17_JOB_ERR_TRANSLATE;
            refusal->translate_status = AGXW_G17_TRANSLATE_PRIOR_REFUSED;
            refusal->detail.step = AGXW_G17_TRANSLATE_STEP_PRIOR;
        }
        return AGXW_G17_JOB_ERR_TRANSLATE;
    }
    if (cmd.width == 0u || cmd.height == 0u || cmd.width > 16384u || cmd.height > 16384u ||
        cmd.layers == 0u || (cmd.utile_width != 16u && cmd.utile_width != 32u) ||
        (cmd.utile_height != 16u && cmd.utile_height != 32u) ||
        (cmd.samples != 1u && cmd.samples != 2u && cmd.samples != 4u) || cmd.sample_size == 0u)
    {
        if (refusal != NULL)
        {
            refusal->status = AGXW_G17_JOB_ERR_TRANSLATE;
            refusal->translate_status = AGXW_G17_TRANSLATE_DIMENSIONS;
            refusal->detail.step = AGXW_G17_TRANSLATE_STEP_COMMAND;
        }
        return AGXW_G17_JOB_ERR_TRANSLATE;
    }
    compute_geometry(&cmd, VA_HEAP_META(0),
                     (j->boot != NULL && j->boot->config.is_g15c == 2u) ? 2u : 4u, &geo);
    if (geo.tpc_bytes > G15_TPC_BYTES || geo.tilemap_bytes > G15_TILEMAP_BYTES)
    {
        if (refusal != NULL)
        {
            refusal->status = AGXW_G17_JOB_ERR_TRANSLATE;
            refusal->translate_status = AGXW_G17_TRANSLATE_DIMENSIONS;
            refusal->detail.step = AGXW_G17_TRANSLATE_STEP_COMMAND;
        }
        return AGXW_G17_JOB_ERR_TRANSLATE;
    }
    if ((cmd.vdm_base & 3u) != 0u || cmd.vdm_base < G15_COMPACT_BASE ||
        cmd.vdm_base >= G15_COMPACT_END || !check_range(j, mapper, cmd.vdm_base, 4u, 0))
    {
        if (refusal != NULL)
        {
            refusal->status = AGXW_G17_JOB_ERR_TRANSLATE;
            refusal->translate_status = AGXW_G17_TRANSLATE_ADDRESS_RANGE;
            refusal->detail.step = AGXW_G17_TRANSLATE_STEP_COMMAND;
            refusal->detail.range_refused = 1u;
            refusal->detail.range_address = cmd.vdm_base;
            refusal->detail.range_size = 4u;
        }
        return AGXW_G17_JOB_ERR_TRANSLATE;
    }
    {
        const struct {
            uint64_t va;
            uint64_t size;
            int write;
        } checks[7] = {
            { cmd.scissor_base != 0u ? (cmd.scissor_base & ~UINT64_C(3)) : 0u, 4u, 0 },
            { cmd.depth_bias_base != 0u ? (cmd.depth_bias_base & ~UINT64_C(3)) : 0u, 4u, 0 },
            { cmd.occlusion_query_base != 0u ? (cmd.occlusion_query_base & ~UINT64_C(15)) : 0u,
              16u, 1 },
            { cmd.background.usc != 0u ? prog_addr(G15_USC_BASE, &cmd.background) : 0u, 4u, 0 },
            { cmd.end_of_tile.usc != 0u ? prog_addr(G15_USC_BASE, &cmd.end_of_tile) : 0u, 4u, 0 },
            { cmd.partial_background.usc != 0u ? prog_addr(G15_USC_BASE, &cmd.partial_background)
                                               : 0u,
              4u, 0 },
            { cmd.partial_end_of_tile.usc != 0u ? prog_addr(G15_USC_BASE, &cmd.partial_end_of_tile)
                                                : 0u,
              4u, 0 },
        };
        for (size_t ci = 0u; ci < 7u; ci++)
        {
            if (checks[ci].va != 0u &&
                !check_range(j, mapper, checks[ci].va, checks[ci].size, checks[ci].write))
            {
                if (refusal != NULL)
                {
                    refusal->status = AGXW_G17_JOB_ERR_TRANSLATE;
                    refusal->translate_status = AGXW_G17_TRANSLATE_ADDRESS_RANGE;
                    refusal->detail.step = AGXW_G17_TRANSLATE_STEP_COMMAND;
                    refusal->detail.range_refused = 1u;
                    refusal->detail.range_address = checks[ci].va;
                    refusal->detail.range_size = checks[ci].size;
                }
                return AGXW_G17_JOB_ERR_TRANSLATE;
            }
        }
    }

    if (out != NULL)
        *out = cmd;
    return 0;
}

static int validate_compute_cmd(struct agxw_g17_job *j, struct agxw_kernel_uat_mapper *mapper,
                                const void *payload, size_t bytes,
                                struct agxw_g17_compute_command *out,
                                struct agxw_g17_job_refusal *refusal)
{
    struct agxw_g17_compute_command cmd;
    int st;

    if (refusal != NULL)
        memset(refusal, 0, sizeof(*refusal));
    if (payload == NULL && bytes != 0u)
        return AGXW_G17_JOB_ERR_TRANSLATE;

    st = agxw_g17_parse_compute_command((const uint8_t *)payload, bytes, &cmd);
    if (st != 0)
    {
        if (refusal != NULL)
            agxw_g17_job_compute_evidence(j, payload, bytes, AGXW_G17_JOB_COMPUTE_STEP_PARSE,
                                          AGXW_G17_JOB_ERR_TRANSLATE, st, refusal);
        return AGXW_G17_JOB_ERR_TRANSLATE;
    }
    if (cmd.prior_vdm != 0u || cmd.prior_cdm != 0u)
    {
        if (refusal != NULL)
            agxw_g17_job_compute_evidence(j, payload, bytes, AGXW_G17_JOB_COMPUTE_STEP_PRIOR,
                                          AGXW_G17_JOB_ERR_UNSUPPORTED,
                                          AGXW_G17_TRANSLATE_PRIOR_REFUSED, refusal);
        return AGXW_G17_JOB_ERR_UNSUPPORTED;
    }
    if ((cmd.control_stream_base & 3u) != 0u || (cmd.control_stream_end & 3u) != 0u ||
        cmd.control_stream_end <= cmd.control_stream_base ||
        cmd.control_stream_end - cmd.control_stream_base < 4u ||
        cmd.control_stream_end - cmd.control_stream_base > (UINT64_C(1) << 31))
    {
        if (refusal != NULL)
            agxw_g17_job_compute_evidence(j, payload, bytes, AGXW_G17_JOB_COMPUTE_STEP_TRANSLATE,
                                          AGXW_G17_JOB_ERR_TRANSLATE,
                                          AGXW_G17_TRANSLATE_ADDRESS_RANGE, refusal);
        return AGXW_G17_JOB_ERR_TRANSLATE;
    }
    /* G15C 26B123 executes full arbitrary-length CDM compute streams (no 48-byte ADD3 cap). */
    if (!check_range(j, mapper, cmd.control_stream_base,
                     cmd.control_stream_end - cmd.control_stream_base, 0))
    {
        if (refusal != NULL)
        {
            agxw_g17_job_compute_evidence(j, payload, bytes, AGXW_G17_JOB_COMPUTE_STEP_TRANSLATE,
                                          AGXW_G17_JOB_ERR_TRANSLATE,
                                          AGXW_G17_TRANSLATE_ADDRESS_RANGE, refusal);
            refusal->detail.range_refused = 1u;
            refusal->detail.range_address = cmd.control_stream_base;
            refusal->detail.range_size = cmd.control_stream_end - cmd.control_stream_base;
        }
        return AGXW_G17_JOB_ERR_TRANSLATE;
    }

    if (out != NULL)
        *out = cmd;
    return 0;
}

/* ---- Session open (shared by open and open_compute) -------------------------------- */

static int open_common(struct agxw_g17_job *j, struct agxw_g17_boot *boot,
                       const struct agxw_g17_job_ops *ops, const uint8_t *gfx_data_view,
                       const struct agxw_g17_job_vm *vm, const void *first, size_t first_bytes,
                       int is_compute)
{
    struct agxw_g17_job_memory state_mem;
    struct agxw_g15_job_state *gs;
    uint64_t ttbat_cur[2] = {0, 0};
    int st;

    if (j == NULL || boot == NULL || ops == NULL || vm == NULL || vm->mapper == NULL)
        return AGXW_G17_JOB_ERR_ARGUMENT;
    if (j->attempted)
        return AGXW_G17_JOB_ERR_STATE;
    if (!boot->running || boot->faulted || boot->g15 == NULL)
        return AGXW_G17_JOB_ERR_STATE;
    if (vm->context < 5u || vm->context > 62u)
        return AGXW_G17_JOB_ERR_ARGUMENT;
    if (boot->job_contexts != 0u)
    {
        j->trace.failed_stage = (uint32_t)AGXW_G17_JOB_STAGE_JOB_GRAPH;
        j->trace.status = AGXW_G17_JOB_ERR_BUSY;
        j->trace.detail = AGXW_G17_JOB_GRAPH_OWNED | (boot->job_contexts >> 5);
        return AGXW_G17_JOB_ERR_BUSY;
    }

    memset(j, 0, sizeof(*j));
    j->attempted = 1u;
    j->boot = boot;
    j->ops = *ops;
    j->gfx_data = gfx_data_view;
    j->vm = vm->mapper;
    j->external_vm = 1u;
    j->context = vm->context;
    j->vm_ttb[0] = vm->ttb0;
    j->vm_ttb[1] = vm->ttb1;
    j->trace.magic = AGXW_G17_JOB_TRACE_MAGIC;
    j->trace.version = AGXW_G17_JOB_TRACE_VERSION;
    j->trace.size = (uint32_t)sizeof(j->trace);
    j->trace.context_id = vm->context;
    j->trace.ttbat[0] = vm->ttb0;
    j->trace.ttbat[1] = vm->ttb1;
    j->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_ADMIT;

    /* Validate first command BEFORE allocating anything so refusals leave zero trace. */
    struct agxw_g17_render_command first_render;
    struct agxw_g17_compute_command first_compute;
    memset(&first_render, 0, sizeof(first_render));
    memset(&first_compute, 0, sizeof(first_compute));
    if (is_compute)
    {
        st = validate_compute_cmd(j, j->vm, first, first_bytes, &first_compute, &j->refusal);
        if (st != 0)
            return st;
    }
    else
    {
        st = validate_render_cmd(j, j->vm, first, first_bytes, &first_render, &j->refusal);
        if (st != 0)
            return st;
    }

    /* Check TTBAT[context] names vm->ttb0/ttb1. */
    if (agxw_g17_boot_read_context(boot, vm->context, ttbat_cur) != 0 ||
        ttbat_cur[0] != vm->ttb0 || ttbat_cur[1] != vm->ttb1)
        return AGXW_G17_JOB_ERR_STATE;

    /* Allocate G15C CPU-only job state struct from cached host RAM (aligned up to 16 KiB). */
    uint64_t state_bytes = align64(sizeof(*gs), PAGE_SIZE);
    st = alloc_mem(j, AGXW_G17_JOB_MEM_HOST, state_bytes, &state_mem);
    if (st != 0)
        return st;
    gs = (struct agxw_g15_job_state *)(void *)state_mem.cpu;
    memset(gs, 0, sizeof(*gs));
    gs->self_mem = state_mem;
    gs->binding_generation = 1u;
    if (is_compute)
    {
        gs->last_compute = first_compute;
    }
    else
    {
        gs->last_render = first_render;
        gs->has_cached_render = 1u;
    }
    j->g15 = gs;

    /* 1. Allocate context-0 queue graph objects. */
    j->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_JOB_GRAPH;
    if ((st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW_CACHED, 0, &gs->sched_ctx)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &gs->render_notifier)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &gs->render_threshold)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &gs->compute_notifier)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &gs->compute_threshold)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_SHARED, 0, &gs->legacy_empty)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW_CACHED, 0, &gs->reg_barrier)) != 0)
        return st;

    struct g15_queue *queues[3] = {&gs->q_ta, &gs->q_fs, &gs->q_cp};
    for (uint32_t q = 0; q < 3u; q++)
    {
        if ((st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW_CACHED, 0, &queues[q]->qinfo)) != 0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &queues[q]->qstate)) != 0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &queues[q]->ring)) != 0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW_CACHED, 0, &queues[q]->job_list)) !=
                0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_SHARED, 0, &queues[q]->fw_stamp)) != 0)
            return st;
    }

    /* Initialize sched_ctx, notifiers, thresholds, QueueInfos. */
    {
        uint8_t *sc = gs->sched_ctx.mem.cpu;
        sc[0x00u] = 0xffu;
        sc[0x01u] = 0xffu;
        sc[0x05u] = 1u;
        sc[0x26u] = 2u;
        sc[0x33u] = 0xffu;
    }
    init_notifier_page(gs->render_notifier.mem.cpu, gs->render_threshold.va, vm->context, 0);
    init_notifier_page(gs->compute_notifier.mem.cpu, gs->compute_threshold.va, vm->context, 1);
    put64(gs->render_threshold.mem.cpu, 0u, 2u);
    put64(gs->render_threshold.mem.cpu, 8u, 2u);
    put64(gs->compute_threshold.mem.cpu, 0u, 1u);
    init_queue_26b123(&gs->q_ta, gs->sched_ctx.va, 0u);
    init_queue_26b123(&gs->q_fs, gs->sched_ctx.va, 0u);
    init_queue_26b123(&gs->q_cp, gs->sched_ctx.va, 0u);

    /* 2. Allocate & map shared 64 MiB PB heap (16 x 4 MiB) + single PB manager (id=0). */
    j->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_PARAMETER_BUFFER;
    for (uint32_t i = 0; i < G15_PB_HEAP_CHUNKS; i++)
    {
        st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_PARAMETER, VA_PB_HEAP(i), CHUNK_4M,
                            (i + 1u == G15_PB_HEAP_CHUNKS) ? 1u : 0u, &gs->pb_heap[i]);
        if (st != 0)
            return st;
    }
    if ((st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_PARAMETER, VA_PB_PAGES,
                             G15_PB_PAGE_LIST_SIZE, 1u, &gs->pb_pages)) != 0 ||
        (st = map_obj_fw_alias(j, &gs->pb_pages, 1u, AGXW_G15_PROT_FW, &gs->pb_pages_fw)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &gs->pb_records)) != 0 ||
        (st = alloc_kobj(j, G15_PB_BLOCK_LIST_SIZE, AGXW_G15_PROT_FW, 0, &gs->pb_blocks)) != 0)
        return st;
    init_pb_shared(gs, gs->pb_heap[0].va);

    /* 3. Allocate & map shared 128 MiB compute UMA pool + depth-8 compute work slots. */
    j->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_COMPUTE_STORAGE;
    for (uint32_t i = 0; i < G15_CP_UMA_POOL_CHUNKS; i++)
    {
        st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_COMPUTE, VA_CPOOL(i), CHUNK_4M,
                            (i + 1u == G15_CP_UMA_POOL_CHUNKS) ? 1u : 0u, &gs->cp_pool[i]);
        if (st != 0)
            return st;
    }
    if ((st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_COMPUTE, VA_CSTATE,
                             G15_CP_UMA_STATE_BYTES, 1u, &gs->cp_state)) != 0 ||
        (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_COMPUTE, VA_CLIST, 0x4000u, 1u,
                             &gs->cp_list)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &gs->cp_descriptor)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_SHARED, 0, &gs->cp_counter)) != 0)
        return st;
    init_uma_pool(gs->cp_state.memory.cpu, G15_CP_UMA_STATE_BYTES, gs->cp_list.memory.cpu,
                  gs->cp_pool[0].va, G15_CP_UMA_POOL_CHUNKS);
    encode_uma_manager(gs->cp_descriptor.mem.cpu, gs->cp_descriptor.va, 1u, gs->cp_state.va,
                       G15_CP_UMA_STATE_BYTES, G15_CP_UMA_POOL_CHUNKS, gs->cp_list.va,
                       gs->cp_counter.va, 1u);

    for (uint32_t k = 0; k < G15_CP_UNITS; k++)
    {
        struct g15_compute_unit *cu = &gs->compute[k];
        if ((st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_COMPUTE, VA_CPREEMPT(k), 0x4000u, 1u,
                                 &cu->preempt)) != 0 ||
            (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_COMPUTE, VA_CAUX(k), 0x4000u, 1u,
                                 &cu->aux)) != 0 ||
            (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_COMPUTE, VA_CCTX(k), 0x40000u, 1u,
                                 &cu->ctx_store)) != 0)
            return st;
        if ((st = map_obj_fw_alias(j, &cu->aux, 1u, AGXW_G15_PROT_SHARED, &cu->aux_fw)) != 0)
            return st;
        if ((st = alloc_work_obj(j, gs, VA_CP_WORK(k), &cu->work_user, &cu->work)) != 0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_SHARED, 0, &cu->its)) != 0)
            return st;
        memset(cu->preempt.memory.cpu, 0xcc, 0x4000u);
    }

    /* 4. Allocate & map shared 64 MiB render UMA pool (slot 33) + depth-4 render pass slots. */
    j->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_TARGET;
    for (uint32_t i = 0; i < G15_R_UMA_POOL_CHUNKS; i++)
    {
        st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_USC, VA_RPOOL(i), CHUNK_4M,
                            (i + 1u == G15_R_UMA_POOL_CHUNKS) ? 1u : 0u, &gs->r_pool[i]);
        if (st != 0)
            return st;
    }
    if ((st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_USC, VA_RSTATE, G15_R_UMA_STATE_BYTES, 1u,
                             &gs->r_state)) != 0 ||
        (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_USC, VA_RLIST, 0x4000u, 1u, &gs->r_list)) !=
            0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &gs->r_descriptor)) != 0 ||
        (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &gs->r_submitted_obj)) != 0)
        return st;
    init_uma_pool(gs->r_state.memory.cpu, G15_R_UMA_STATE_BYTES, gs->r_list.memory.cpu,
                  gs->r_pool[0].va, G15_R_UMA_POOL_CHUNKS);
    encode_uma_manager(gs->r_descriptor.mem.cpu, gs->r_descriptor.va, 33u, gs->r_state.va,
                       G15_R_UMA_STATE_BYTES, G15_R_UMA_POOL_CHUNKS, gs->r_list.va,
                       gs->r_submitted_obj.va, 0u);

    for (uint32_t k = 0; k < G15_UNITS; k++)
    {
        struct g15_render_unit *ru = &gs->render[k];
        if ((st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_USC, VA_RAUX(k), 0x4000u, 1u,
                                 &ru->aux)) != 0 ||
            (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_PARAMETER, VA_SCENE_LIST(k), 0x4000u, 1u,
                                 &ru->scene_list)) != 0)
            return st;

        if ((st = map_obj_fw_alias(j, &ru->aux, 1u, AGXW_G15_PROT_SHARED, &ru->aux_fw)) != 0)
            return st;

        /* Pass slot */
        for (uint32_t i = 0; i < G15_TPC_CHUNKS; i++)
        {
            st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_TARGET, VA_TPC(k, i), CHUNK_4M,
                                (i + 1u == G15_TPC_CHUNKS) ? 1u : 0u, &ru->tpc[i]);
            if (st != 0)
                return st;
        }
        for (uint32_t i = 0; i < G15_TILEMAP_CHUNKS; i++)
        {
            st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_TARGET, VA_TILEMAP(k, i), CHUNK_4M,
                                (i + 1u == G15_TILEMAP_CHUNKS) ? 1u : 0u, &ru->tilemap[i]);
            if (st != 0)
                return st;
        }
        if ((st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_TARGET, VA_PASS_AUX(k), 0x20000u, 1u,
                                 &ru->pass_aux)) != 0 ||
            (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_TARGET, VA_PRE0(k), 0x4000u, 1u,
                                 &ru->pre[0])) != 0 ||
            (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_TARGET, VA_PRE1(k), 0x4000u, 1u,
                                 &ru->pre[1])) != 0 ||
            (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_TARGET, VA_PRE2(k), 0x4000u, 1u,
                                 &ru->pre[2])) != 0 ||
            (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_TARGET, VA_HEAP_META(k), 0x4000u, 1u,
                                 &ru->heap_meta)) != 0 ||
            (st = alloc_user_obj(j, gs, AGXW_G17_JOB_MEM_TARGET, VA_SCENE_USER(k), 0x10000u, 1u,
                                 &ru->scene_user)) != 0)
            return st;

        if ((st = map_obj_fw_alias(j, ru->tpc, G15_TPC_CHUNKS, AGXW_G15_PROT_SHARED,
                                   &ru->tpc_fw)) != 0 ||
            (st = map_obj_fw_alias(j, &ru->scene_user, 1u, AGXW_G15_PROT_SHARED,
                                   &ru->scratch_fw)) != 0)
            return st;

        if ((st = alloc_work_obj(j, gs, VA_TA_WORK(k), &ru->ta_work_user, &ru->ta_work)) != 0 ||
            (st = alloc_work_obj(j, gs, VA_FS_WORK(k), &ru->fs_work_user, &ru->fs_work)) != 0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW_CACHED, 0, &ru->ta_seq)) != 0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW_CACHED, 0, &ru->fs_seq)) != 0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW_CACHED, 0, &ru->scene)) != 0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &ru->own_barrier)) != 0 ||
            (st = alloc_kobj(j, PAGE_SIZE, AGXW_G15_PROT_FW, 0, &ru->prev_barrier)) != 0)
            return st;
        ru->clean = 1u;
    }

    /* 5. Flush UAT TLB and publish job ownership before registering sched_ctx. */
    mem_barrier(boot);
    agxw_g17_boot_invalidate(boot);

    j->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_INSTALL;
    j->published = 1u;
    j->trace.published = 1u;
    boot->job_contexts |= (UINT64_C(1) << vm->context);

    st = register_sched_ctx(j, gs);
    if (st != 0)
    {
        job_fault(j, AGXW_G17_JOB_STAGE_INSTALL_POLL, st, 0x52454743u /* 'REGC' */);
        return st;
    }

    j->common_ready = 1u;
    j->graphics_prepared = 1u;
    j->graphics_ready = 1u;
    j->queues_installed = 1u;
    j->compute_owner = 1u;
    j->compute_installed = 1u;
    j->succeeded = 1u;
    j->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_DONE;
    return 0;
}

/* ---- Exported G15C job API --------------------------------------------------------- */

int agxw_g15_job_open(struct agxw_g17_job *job, struct agxw_g17_boot *boot,
                      const struct agxw_g17_job_ops *ops, const uint8_t *gfx_data_view,
                      const struct agxw_g17_job_vm *vm, const void *first, size_t first_bytes)
{
    return open_common(job, boot, ops, gfx_data_view, vm, first, first_bytes, 0);
}

int agxw_g15_job_open_compute(struct agxw_g17_job *job, struct agxw_g17_boot *boot,
                              const struct agxw_g17_job_ops *ops, const uint8_t *gfx_data_view,
                              const struct agxw_g17_job_vm *vm, const void *first,
                              size_t first_bytes)
{
    return open_common(job, boot, ops, gfx_data_view, vm, first, first_bytes, 1);
}

int agxw_g15_job_prepare_graphics(struct agxw_g17_job *job, const void *command, size_t bytes)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted)
        return AGXW_G17_JOB_ERR_STATE;
    if (gs->inflight_count > 0u)
    {
        if (!agxw_g15_job_can_pipeline(job, command, bytes))
            return AGXW_G17_JOB_ERR_BUSY;
    }
    else if (job->inflight_generation != 0u)
    {
        return AGXW_G17_JOB_ERR_BUSY;
    }
    if (command == NULL)
        return gs->has_cached_render ? 0 : AGXW_G17_JOB_ERR_STATE;
    return validate_render_cmd(job, job->vm, command, bytes, NULL, &job->refusal);
}

int agxw_g15_job_check_command(struct agxw_g17_job *job, const void *command, size_t command_bytes,
                               int compare,
                               int (*vm_covers)(void *context, uint64_t va, uint64_t size,
                                                int write),
                               void *vm_context, struct agxw_g17_job_refusal *refusal)
{
    (void)compare;
    if (job == NULL)
        return AGXW_G17_JOB_ERR_ARGUMENT;
    int (*prev_fn)(void *, uint64_t, uint64_t, int) = job->vm_covers;
    void *prev_ctx = job->vm_covers_context;
    job->vm_covers = vm_covers;
    job->vm_covers_context = vm_context;
    int st = validate_render_cmd(job, job->vm, command, command_bytes, NULL, refusal);
    job->vm_covers = prev_fn;
    job->vm_covers_context = prev_ctx;
    return st;
}

int agxw_g15_job_check_compute_vm(struct agxw_g17_job *job,
                                  struct agxw_kernel_uat_mapper *mapper, const void *payload,
                                  size_t bytes)
{
    if (job == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted || mapper == NULL)
        return AGXW_G17_JOB_ERR_STATE;
    return validate_compute_cmd(job, mapper, payload, bytes, NULL, &job->refusal);
}

int agxw_g15_job_check_render_vm(struct agxw_g17_job *job,
                                 struct agxw_kernel_uat_mapper *mapper, const void *payload,
                                 size_t bytes)
{
    if (job == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted || mapper == NULL)
        return AGXW_G17_JOB_ERR_STATE;
    return validate_render_cmd(job, mapper, payload, bytes, NULL, &job->refusal);
}

int agxw_g15_job_check_compute(struct agxw_g17_job *job, const void *payload, size_t bytes)
{
    if (job == NULL)
        return AGXW_G17_JOB_ERR_STATE;
    return agxw_g15_job_check_compute_vm(job, job->vm, payload, bytes);
}

static uint32_t g15_render_pipeline_limit(const struct agxw_g17_job *job)
{
    uint32_t d = (job != NULL) ? job->ops.max_inflight : 0u;
    if (d == 0u || d > G15_UNITS)
        return G15_UNITS;
    return d;
}

static int render_unit_in_flight(const struct agxw_g15_job_state *gs, uint32_t unit)
{
    for (uint32_t i = 0; i < gs->inflight_count; i++)
    {
        uint32_t idx = (gs->inflight_head + i) % G15_UNITS;
        if (gs->inflight[idx].unit == unit)
            return 1;
    }
    return 0;
}

int agxw_g15_job_submit(struct agxw_g17_job *job, const void *command, size_t command_bytes,
                        uint64_t tag, const struct agxw_g17_job_expect *expect)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    struct agxw_g17_render_command cmd;
    struct g15_geometry geo;
    uint64_t ttbat_cur[2] = {0, 0};
    int pipelined;
    int st;

    (void)expect;
    if (job == NULL || gs == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted)
        return AGXW_G17_JOB_ERR_STATE;
    if (gs->inflight_is_compute)
        return AGXW_G17_JOB_ERR_BUSY;
    pipelined = (gs->inflight_count > 0u);
    if (pipelined)
    {
        if (job->generation == 0u || gs->pb_exposed == 0u ||
            gs->inflight_count >= g15_render_pipeline_limit(job))
            return AGXW_G17_JOB_ERR_BUSY;
    }
    else
    {
        if (job->inflight_generation != 0u)
            return AGXW_G17_JOB_ERR_BUSY;
        if (!agxw_g15_job_retirement_proven(job))
            return AGXW_G17_JOB_ERR_BUSY;
    }
    if (agxw_g17_boot_read_context(job->boot, job->context, ttbat_cur) != 0 ||
        ttbat_cur[0] != job->vm_ttb[0] || ttbat_cur[1] != job->vm_ttb[1])
        return AGXW_G17_JOB_ERR_STATE;

    if (command == NULL)
    {
        if (job->needs_command || !gs->has_cached_render)
            return AGXW_G17_JOB_ERR_STATE;
        cmd = gs->last_render;
    }
    else
    {
        st = validate_render_cmd(job, job->vm, command, command_bytes, &cmd, &job->refusal);
        if (st != 0)
            return st;
        gs->last_render = cmd;
        gs->has_cached_render = 1u;
    }

    uint32_t k = gs->next_render_unit;
    if (render_unit_in_flight(gs, k))
        return AGXW_G17_JOB_ERR_BUSY;
    struct g15_render_unit *ru = &gs->render[k];
    struct agxw_g15_boot_state *bs = (struct agxw_g15_boot_state *)job->boot->g15;

    /* At idle, verify the shared render UMA allocator retired every prior pass. */
    if (!pipelined && gs->r_uma_exposed)
    {
        uint64_t comp = get64_unaligned_v(gs->r_descriptor.mem.cpu, UMA_COMPLETED_OFF);
        if (comp != gs->r_uma_submitted)
            return AGXW_G17_JOB_ERR_BUSY;
    }

    uint32_t next_draw = gs->draw_ordinal + 1u;
    if (next_draw >= 0x00ffff00u)
        return AGXW_G17_JOB_ERR_BUSY;
    uint32_t target = stamp_of(next_draw);
    uint64_t next_uma = gs->r_uma_submitted + 2u;
    uint64_t stage = next_uma;
    uint32_t uuid = next_draw + 1u;
    int do_initbm = (gs->pb_exposed == 0u);

    if (!ru->clean)
        scrub_render_pass(ru);
    compute_geometry(&cmd, ru->heap_meta.va,
                     (job->boot != NULL && job->boot->config.is_g15c == 2u) ? 2u : 4u, &geo);
    ru->tpc_dirty = geo.tpc_bytes;
    ru->tilemap_dirty = geo.tilemap_bytes;
    ru->clean = 0u;

    encode_ta_work(bs, gs, ru, &cmd, &geo, job->context, target, stage, uuid);
    encode_fs_work(bs, gs, ru, &cmd, &geo, job->context, target, stage - 1u, uuid);
    encode_scene(gs, ru, job->context, target, next_uma, do_initbm);

    memcpy(ru->ta_work.mem.cpu, gs->scratch_ta_work, TA_WORK_SIZE);
    memcpy(ru->ta_seq.mem.cpu, gs->scratch_ta_seq, TA_SEQ_SIZE);
    memcpy(ru->fs_work.mem.cpu, gs->scratch_fs_work, FS_WORK_SIZE);
    memcpy(ru->fs_seq.mem.cpu, gs->scratch_fs_seq, FS_SEQ_SIZE);
    memcpy(ru->scene.mem.cpu, gs->scratch_scene, SCENE_COPY_BYTES);

    uint32_t ta_start = gs->q_ta.head;
    uint32_t fs_start = gs->q_fs.head;
    uint32_t ta_head = ta_start;
    uint32_t fs_head = fs_start;
    uint32_t ta_ch_start = agxw_g15_boot_channel_producer(job->boot, AGXW_G15_CHANNEL_TA);
    uint32_t fs_ch_start = agxw_g15_boot_channel_producer(job->boot, AGXW_G15_CHANNEL_FS);
    if (do_initbm)
    {
        encode_initbm(gs->pb_records.mem.cpu + 0x400u, job->context, 0u, gs->pb_records.va, target);
        put64_v(gs->q_ta.ring.mem.cpu, (size_t)ta_head * 8u, gs->pb_records.va + 0x400u);
        ta_head = (ta_head + 1u) % G15_QUEUE_CAP;
        gs->pb_exposed = 1u;
    }
    if (pipelined)
    {
        /* Serialize TA(N+1) behind FS(N) in firmware: prevents concurrent TAs from
         * exhausting the shared 64 MiB PB before FS(N) returns its blocks, preserves
         * strict RTV/UAV write-before-read ordering, and keeps UMA completions monotonic
         * while eliminating all CPU/DPC round-trip bubbles between draws. */
        encode_barrier(ru->prev_barrier.mem.cpu, gs->q_fs.fw_stamp.va, gs->q_fs.target_stamp,
                       AGXW_G15_EVENT_FS, target, uuid, 0u);
        put64_v(gs->q_ta.ring.mem.cpu, (size_t)ta_head * 8u, ru->prev_barrier.va);
        ta_head = (ta_head + 1u) % G15_QUEUE_CAP;
    }
    put64_v(gs->q_ta.ring.mem.cpu, (size_t)ta_head * 8u, ru->ta_work.va);
    ta_head = (ta_head + 1u) % G15_QUEUE_CAP;

    encode_barrier(ru->own_barrier.mem.cpu, gs->q_ta.fw_stamp.va, target, AGXW_G15_EVENT_TA,
                   target, uuid, 0u);
    put64_v(gs->q_fs.ring.mem.cpu, (size_t)fs_head * 8u, ru->own_barrier.va);
    fs_head = (fs_head + 1u) % G15_QUEUE_CAP;
    put64_v(gs->q_fs.ring.mem.cpu, (size_t)fs_head * 8u, ru->fs_work.va);
    fs_head = (fs_head + 1u) % G15_QUEUE_CAP;

    /* Publish shared UMA counter, notifier thresholds, and queue WRITE cursors before doorbells. */
    put64_v(gs->r_submitted_obj.mem.cpu, 0u, next_uma);
    gs->r_uma_submitted = next_uma;
    gs->r_uma_exposed = 1u;
    put64_v(gs->render_threshold.mem.cpu, 0u, (uint64_t)next_draw);
    put64_v(gs->render_threshold.mem.cpu, 8u, (uint64_t)next_draw);
    mem_barrier(job->boot);

    put32_v(gs->q_ta.qstate.mem.cpu, QSTATE_WRITE, ta_head);
    put32_v(gs->q_fs.qstate.mem.cpu, QSTATE_WRITE, fs_head);
    mem_barrier(job->boot);

    /* Match g16/engine.rs: post & ring FS before TA. */
    st = agxw_g15_boot_submit_channel(job->boot, AGXW_G15_CHANNEL_FS, gs->q_fs.qinfo.va, 1u,
                                      (uint16_t)fs_head, AGXW_G15_EVENT_FS);
    if (st != 0)
    {
        job_fault(job, AGXW_G17_JOB_STAGE_PUBLISH, AGXW_G17_JOB_ERR_FIRMWARE,
                  (uint64_t)(uint32_t)st);
        return AGXW_G17_JOB_ERR_FIRMWARE;
    }
    job->trace.doorbells++;
    st = agxw_g15_boot_submit_channel(job->boot, AGXW_G15_CHANNEL_TA, gs->q_ta.qinfo.va, 0u,
                                      (uint16_t)ta_head, AGXW_G15_EVENT_TA);
    if (st != 0)
    {
        job_fault(job, AGXW_G17_JOB_STAGE_PUBLISH, AGXW_G17_JOB_ERR_FIRMWARE,
                  (uint64_t)(uint32_t)st);
        return AGXW_G17_JOB_ERR_FIRMWARE;
    }
    job->trace.doorbells++;

    uint64_t now = now_counter(job->boot);
    uint32_t slot_idx = (gs->inflight_head + gs->inflight_count) % G15_UNITS;
    struct g15_inflight_render *slot = &gs->inflight[slot_idx];
    slot->generation = next_draw;
    slot->unit = k;
    slot->ta_stamp = target;
    slot->fs_stamp = target;
    slot->ta_start = ta_start;
    slot->ta_head = ta_head;
    slot->fs_start = fs_start;
    slot->fs_head = fs_head;
    slot->ta_ch_start = ta_ch_start;
    slot->ta_ch_prod = agxw_g15_boot_channel_producer(job->boot, AGXW_G15_CHANNEL_TA);
    slot->fs_ch_start = fs_ch_start;
    slot->fs_ch_prod = agxw_g15_boot_channel_producer(job->boot, AGXW_G15_CHANNEL_FS);
    slot->uma_target = next_uma;
    slot->tag = tag;
    slot->since = now;
    slot->polls = 0u;
    slot->pad = 0u;

    gs->draw_ordinal = next_draw;
    ru->last_gen = next_draw;
    gs->q_ta.head = ta_head;
    gs->q_fs.head = fs_head;
    gs->q_ta.target_stamp = target;
    gs->q_fs.target_stamp = target;
    gs->inflight_is_compute = 0u;
    gs->inflight_count++;
    gs->next_render_unit = (uint8_t)((k + 1u) % G15_UNITS);

    job->needs_command = 0u;
    job->submitted_generation = next_draw;
    job->inflight_count = gs->inflight_count;
    job->inflight_phase = (uint32_t)AGXW_G17_JOB_PHASE_DRAW;
    if (!pipelined)
    {
        gs->inflight_unit = (uint8_t)k;
        job->inflight_generation = next_draw;
        job->inflight_polls = 0u;
        job->inflight_tag = tag;
        job->inflight_since = now;
    }
    job->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_DRAW_POLL;
    {
        struct agxw_g17_job_generation *g =
            &job->generations[(next_draw - 1u) % AGXW_G17_JOB_GENERATIONS];
        memset(g, 0, sizeof(*g));
        g->generation = next_draw;
        g->draw_counter = now;
        if (next_draw > job->generation_count)
            job->generation_count =
                next_draw < AGXW_G17_JOB_GENERATIONS ? next_draw : AGXW_G17_JOB_GENERATIONS;
    }
    return 0;
}

int agxw_g15_job_submit_compute(struct agxw_g17_job *job, const void *payload, size_t bytes,
                                uint64_t tag)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    struct agxw_g17_compute_command cmd;
    uint64_t ttbat_cur[2] = {0, 0};
    int st;

    if (job == NULL || gs == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted)
        return AGXW_G17_JOB_ERR_STATE;
    if (gs->inflight_count != 0u)
        return AGXW_G17_JOB_ERR_BUSY;
    int pipelined = (gs->inflight_is_compute != 0u && gs->cp_inflight_count > 0u);
    if (pipelined)
    {
        if (gs->cp_inflight_count >= G15_CP_UNITS)
            return AGXW_G17_JOB_ERR_BUSY;
    }
    else
    {
        if (job->inflight_generation != 0u)
            return AGXW_G17_JOB_ERR_BUSY;
        if (!agxw_g15_job_retirement_proven(job))
            return AGXW_G17_JOB_ERR_BUSY;
    }
    if (agxw_g17_boot_read_context(job->boot, job->context, ttbat_cur) != 0 ||
        ttbat_cur[0] != job->vm_ttb[0] || ttbat_cur[1] != job->vm_ttb[1])
        return AGXW_G17_JOB_ERR_STATE;

    st = validate_compute_cmd(job, job->vm, payload, bytes, &cmd, &job->refusal);
    if (st != 0)
        return st;

    uint32_t k = gs->next_compute_unit;
    for (uint32_t i = 0; i < gs->cp_inflight_count; i++)
    {
        uint32_t idx = (gs->cp_inflight_head + i) % G15_CP_UNITS;
        if (gs->cp_inflight[idx].unit == k)
            return AGXW_G17_JOB_ERR_BUSY;
    }
    struct g15_compute_unit *cu = &gs->compute[k];
    struct agxw_g15_boot_state *bs = (struct agxw_g15_boot_state *)job->boot->g15;

    if (!pipelined && gs->cp_exposed)
    {
        uint64_t comp = get64_unaligned_v(gs->cp_descriptor.mem.cpu, UMA_COMPLETED_OFF);
        if (comp != gs->cp_submitted)
            return AGXW_G17_JOB_ERR_BUSY;
    }

    uint32_t next_ord = gs->compute_ordinal + 1u;
    if (next_ord >= 0x00ffff00u)
        return AGXW_G17_JOB_ERR_BUSY;
    uint32_t target = stamp_of(next_ord);
    uint64_t next_uma = gs->cp_submitted + 1u;

    /* Same-VM fast path: reset only per-dispatch timestamp cells + inline UMA aux
     * header (full 288 KiB NC ctx_store/preempt/aux scrub runs on cross-VM handoff). */
    memset(cu->its.mem.cpu, 0, 16u);
    memset(cu->aux.memory.cpu, 0, 0x100u);
    encode_compute_work(bs, gs, cu, &cmd, job->context, next_ord, target,
                        (job->boot != NULL && job->boot->config.is_g15c == 2u) ? 1 : 0);
    memcpy(cu->work.mem.cpu, gs->scratch_cp_work, CP_WORK_COPY_BYTES);

    uint32_t cp_start = gs->q_cp.head;
    uint32_t cp_head = cp_start;
    uint32_t cp_ch_start = agxw_g15_boot_channel_producer(job->boot, AGXW_G15_CHANNEL_COMPUTE);
    put64_v(gs->q_cp.ring.mem.cpu, (size_t)cp_head * 8u, cu->work.va);
    cp_head = (cp_head + 1u) % G15_QUEUE_CAP;

    put64_v(gs->cp_counter.mem.cpu, 0u, next_uma);
    gs->cp_submitted = next_uma;
    gs->cp_exposed = 1u;
    put64_v(gs->compute_threshold.mem.cpu, 0u, (uint64_t)next_ord);
    mem_barrier(job->boot);

    put32_v(gs->q_cp.qstate.mem.cpu, QSTATE_WRITE, cp_head);
    mem_barrier(job->boot);

    st = agxw_g15_boot_submit_channel(job->boot, AGXW_G15_CHANNEL_COMPUTE, gs->q_cp.qinfo.va, 2u,
                                      (uint16_t)cp_head, AGXW_G15_EVENT_COMPUTE);
    if (st != 0)
    {
        job_fault(job, AGXW_G17_JOB_STAGE_COMPUTE_DISPATCH, AGXW_G17_JOB_ERR_FIRMWARE,
                  (uint64_t)(uint32_t)st);
        return AGXW_G17_JOB_ERR_FIRMWARE;
    }
    job->trace.doorbells++;

    uint64_t now = now_counter(job->boot);
    uint32_t slot_idx = (gs->cp_inflight_head + gs->cp_inflight_count) % G15_CP_UNITS;
    struct g15_inflight_compute *slot = &gs->cp_inflight[slot_idx];
    slot->generation = next_ord;
    slot->unit = k;
    slot->cp_stamp = target;
    slot->cp_start = cp_start;
    slot->cp_head = cp_head;
    slot->cp_ch_start = cp_ch_start;
    slot->cp_ch_prod = agxw_g15_boot_channel_producer(job->boot, AGXW_G15_CHANNEL_COMPUTE);
    slot->polls = 0u;
    slot->uma_target = next_uma;
    slot->tag = tag;
    slot->since = now;

    cu->last_gen = next_ord;
    gs->last_compute = cmd;
    gs->compute_ordinal = next_ord;
    gs->q_cp.head = cp_head;
    gs->q_cp.target_stamp = target;
    gs->inflight_is_compute = 1u;
    gs->cp_inflight_count++;
    gs->next_compute_unit = (uint8_t)((k + 1u) % G15_CP_UNITS);

    job->compute_submitted_generation = next_ord;
    job->inflight_count = gs->cp_inflight_count;
    job->inflight_phase = (uint32_t)AGXW_G17_JOB_PHASE_COMPUTE;
    if (!pipelined)
    {
        gs->inflight_unit = (uint8_t)k;
        gs->inflight_cp_stamp = target;
        gs->inflight_uma_target = next_uma;
        gs->inflight_cp_head = cp_head;
        job->inflight_generation = next_ord;
        job->inflight_polls = 0u;
        job->inflight_tag = tag;
        job->compute_polls = 0u;
        job->compute_since = now;
    }
    job->compute_submits++;
    job->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_COMPUTE_POLL;
    return 0;
}

static int render_receipt_complete(struct agxw_g17_job *job, struct agxw_g15_job_state *gs)
{
    if (gs->inflight_count == 0u)
        return 0;
    const struct g15_inflight_render *slot = &gs->inflight[gs->inflight_head];
    uint32_t ta_fw = get32_v(gs->q_ta.fw_stamp.mem.cpu, 0u);
    uint32_t ta_us = get32_v(gs->render_notifier.mem.cpu, NOTIFIER_TA_STAMP);
    uint32_t fs_fw = get32_v(gs->q_fs.fw_stamp.mem.cpu, 0u);
    uint32_t fs_us = get32_v(gs->render_notifier.mem.cpu, NOTIFIER_FS_STAMP);
    uint32_t ta_rd = get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_READ);
    uint32_t fs_rd = get32_v(gs->q_fs.qstate.mem.cpu, QSTATE_READ);
    uint64_t uma_comp = get64_unaligned_v(gs->r_descriptor.mem.cpu, UMA_COMPLETED_OFF);

    if (!stamp_reached(ta_fw, slot->ta_stamp, gs->q_ta.target_stamp) ||
        !stamp_reached(ta_us, slot->ta_stamp, gs->q_ta.target_stamp) ||
        !stamp_reached(fs_fw, slot->fs_stamp, gs->q_fs.target_stamp) ||
        !stamp_reached(fs_us, slot->fs_stamp, gs->q_fs.target_stamp))
        return 0;

    if (gs->inflight_count > 1u)
    {
        if ((int64_t)(uma_comp - slot->uma_target) < 0)
            return 0;
        return ring_passed(ta_rd, slot->ta_start, slot->ta_head, gs->q_ta.head, G15_QUEUE_CAP) &&
               ring_passed(fs_rd, slot->fs_start, slot->fs_head, gs->q_fs.head, G15_QUEUE_CAP) &&
               agxw_g15_boot_channel_passed(job->boot, AGXW_G15_CHANNEL_TA, slot->ta_ch_start,
                                            slot->ta_ch_prod) &&
               agxw_g15_boot_channel_passed(job->boot, AGXW_G15_CHANNEL_FS, slot->fs_ch_start,
                                            slot->fs_ch_prod);
    }

    uint32_t ta_wr = get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_WRITE);
    uint32_t fs_wr = get32_v(gs->q_fs.qstate.mem.cpu, QSTATE_WRITE);
    return uma_comp == slot->uma_target &&
           ta_rd == slot->ta_head && ta_wr == slot->ta_head &&
           fs_rd == slot->fs_head && fs_wr == slot->fs_head &&
           agxw_g15_boot_channel_idle(job->boot, AGXW_G15_CHANNEL_TA) &&
           agxw_g15_boot_channel_idle(job->boot, AGXW_G15_CHANNEL_FS);
}

static int compute_receipt_complete(struct agxw_g17_job *job, struct agxw_g15_job_state *gs)
{
    if (gs->cp_inflight_count == 0u)
        return 0;
    const struct g15_inflight_compute *slot = &gs->cp_inflight[gs->cp_inflight_head];
    uint32_t cp_fw = get32_v(gs->q_cp.fw_stamp.mem.cpu, 0u);
    uint32_t cp_us = get32_v(gs->compute_notifier.mem.cpu, NOTIFIER_CP_STAMP);
    uint32_t cp_rd = get32_v(gs->q_cp.qstate.mem.cpu, QSTATE_READ);
    uint64_t uma_comp = get64_unaligned_v(gs->cp_descriptor.mem.cpu, UMA_COMPLETED_OFF);

    if (!stamp_reached(cp_fw, slot->cp_stamp, gs->q_cp.target_stamp) ||
        !stamp_reached(cp_us, slot->cp_stamp, gs->q_cp.target_stamp))
        return 0;

    if (gs->cp_inflight_count > 1u)
    {
        if ((int64_t)(uma_comp - slot->uma_target) < 0)
            return 0;
        return ring_passed(cp_rd, slot->cp_start, slot->cp_head, gs->q_cp.head, G15_QUEUE_CAP) &&
               agxw_g15_boot_channel_passed(job->boot, AGXW_G15_CHANNEL_COMPUTE,
                                            slot->cp_ch_start, slot->cp_ch_prod);
    }

    uint32_t cp_wr = get32_v(gs->q_cp.qstate.mem.cpu, QSTATE_WRITE);
    return uma_comp == slot->uma_target && cp_rd == slot->cp_head && cp_wr == slot->cp_head &&
           agxw_g15_boot_channel_idle(job->boot, AGXW_G15_CHANNEL_COMPUTE);
}

int agxw_g15_job_service(struct agxw_g17_job *job, uint64_t *tag)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    int st;

    if (job == NULL || gs == NULL || !job->published)
        return AGXW_G17_JOB_SERVICE_IDLE;
    if (job->faulted || job->boot == NULL || job->boot->faulted)
        return AGXW_G17_JOB_ERR_FIRMWARE;

    st = agxw_g15_boot_poll(job->boot);
    if (st != 0 || agxw_g15_boot_halted(job->boot))
    {
        job_fault(job,
                  gs->inflight_is_compute ? AGXW_G17_JOB_STAGE_COMPUTE_POLL
                                          : AGXW_G17_JOB_STAGE_DRAW_POLL,
                  AGXW_G17_JOB_ERR_FIRMWARE, (uint64_t)(uint32_t)st);
        return AGXW_G17_JOB_ERR_FIRMWARE;
    }

    if (job->inflight_generation == 0u)
        return AGXW_G17_JOB_SERVICE_IDLE;

    if (gs->inflight_is_compute)
    {
        if (gs->cp_inflight_count == 0u)
            return AGXW_G17_JOB_SERVICE_IDLE;
        struct g15_inflight_compute *head_cp = &gs->cp_inflight[gs->cp_inflight_head];
        head_cp->polls++;
        job->compute_polls++;
        job->inflight_polls = head_cp->polls;
        if (compute_receipt_complete(job, gs))
        {
            struct g15_inflight_compute done = *head_cp;
            job->compute_generation = done.generation;
            job->compute_retired++;
            gs->cp_inflight_head = (gs->cp_inflight_head + 1u) % G15_CP_UNITS;
            gs->cp_inflight_count--;
            job->inflight_count = gs->cp_inflight_count;
            if (gs->cp_inflight_count > 0u)
            {
                const struct g15_inflight_compute *next = &gs->cp_inflight[gs->cp_inflight_head];
                gs->inflight_unit = (uint8_t)next->unit;
                gs->inflight_cp_stamp = next->cp_stamp;
                gs->inflight_uma_target = next->uma_target;
                gs->inflight_cp_head = next->cp_head;
                job->inflight_generation = next->generation;
                job->inflight_tag = next->tag;
                job->compute_since = next->since;
                job->inflight_polls = next->polls;
                job->inflight_phase = (uint32_t)AGXW_G17_JOB_PHASE_COMPUTE;
                job->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_COMPUTE_POLL;
            }
            else
            {
                gs->inflight_is_compute = 0u;
                job->inflight_generation = 0u;
                job->inflight_phase = (uint32_t)AGXW_G17_JOB_PHASE_NONE;
                job->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_COMPUTE_DONE;
            }
            if (tag != NULL)
                *tag = done.tag;
            return AGXW_G17_JOB_SERVICE_RETIRED;
        }
        if (deadline_expired(job->boot, head_cp->since, COMPUTE_TIMEOUT_US, head_cp->polls,
                             200000u))
        {
            job_fault(job, AGXW_G17_JOB_STAGE_COMPUTE_POLL, AGXW_G17_JOB_ERR_TIMEOUT,
                      ((uint64_t)get32_v(gs->q_cp.fw_stamp.mem.cpu, 0u) << 32) |
                          head_cp->cp_stamp);
            return AGXW_G17_JOB_ERR_TIMEOUT;
        }
        return AGXW_G17_JOB_SERVICE_PENDING;
    }

    if (gs->inflight_count == 0u)
        return AGXW_G17_JOB_SERVICE_IDLE;
    struct g15_inflight_render *head_slot = &gs->inflight[gs->inflight_head];
    head_slot->polls++;
    job->inflight_polls = head_slot->polls;
    job->trace.draw_polls++;
    if (render_receipt_complete(job, gs))
    {
        struct g15_inflight_render done = *head_slot;
        struct agxw_g17_job_generation *g =
            &job->generations[(done.generation - 1u) % AGXW_G17_JOB_GENERATIONS];
        g->status = AGXW_G17_JOB_OK;
        g->polls = done.polls;
        g->done_counter = now_counter(job->boot);
        job->generation = done.generation;

        gs->inflight_head = (gs->inflight_head + 1u) % G15_UNITS;
        gs->inflight_count--;
        job->inflight_count = gs->inflight_count;
        if (gs->inflight_count > 0u)
        {
            const struct g15_inflight_render *next = &gs->inflight[gs->inflight_head];
            gs->inflight_unit = (uint8_t)next->unit;
            job->inflight_generation = next->generation;
            job->inflight_tag = next->tag;
            job->inflight_since = next->since;
            job->inflight_polls = next->polls;
            job->inflight_phase = (uint32_t)AGXW_G17_JOB_PHASE_DRAW;
            job->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_DRAW_POLL;
        }
        else
        {
            job->inflight_generation = 0u;
            job->inflight_phase = (uint32_t)AGXW_G17_JOB_PHASE_NONE;
            job->trace.stage = (uint32_t)AGXW_G17_JOB_STAGE_DONE;
        }
        if (tag != NULL)
            *tag = done.tag;
        return AGXW_G17_JOB_SERVICE_RETIRED;
    }

    uint64_t budget =
        (head_slot->generation == 1u) ? FIRST_RENDER_TIMEOUT_US : NEXT_RENDER_TIMEOUT_US;
    if (deadline_expired(job->boot, head_slot->since, budget, head_slot->polls, 2000000u))
    {
        struct agxw_g15_boot_state *bs = (struct agxw_g15_boot_state *)job->boot->g15;
        struct g15_render_unit *ru = &gs->render[head_slot->unit];
        if (bs != NULL)
        {
            uint64_t ta_rd = get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_READ) & 0xffu;
            uint64_t ta_wr = get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_WRITE) & 0xffu;
            uint64_t ta_hd = head_slot->ta_head & 0xffu;
            uint64_t fs_rd = get32_v(gs->q_fs.qstate.mem.cpu, QSTATE_READ) & 0xffu;
            uint64_t fs_wr = get32_v(gs->q_fs.qstate.mem.cpu, QSTATE_WRITE) & 0xffu;
            uint64_t fs_hd = head_slot->fs_head & 0xffu;
            uint64_t flags_hi =
                ((uint64_t)(agxw_g15_boot_channel_idle(job->boot, AGXW_G15_CHANNEL_TA) ? 1u : 0u) << 48) |
                ((uint64_t)(agxw_g15_boot_channel_idle(job->boot, AGXW_G15_CHANNEL_FS) ? 1u : 0u) << 49) |
                ((uint64_t)(bs->halted ? 1u : 0u) << 50) |
                ((uint64_t)(head_slot->unit & 1u) << 51) |
                ((uint64_t)(stamp_reached(get32_v(gs->render_notifier.mem.cpu, NOTIFIER_TA_STAMP), head_slot->ta_stamp, gs->q_ta.target_stamp) ? 1u : 0u) << 52) |
                ((uint64_t)(stamp_reached(get32_v(gs->render_notifier.mem.cpu, NOTIFIER_FS_STAMP), head_slot->fs_stamp, gs->q_fs.target_stamp) ? 1u : 0u) << 53);
            bs->diag_words[0] = ta_rd | (ta_wr << 8) | (ta_hd << 16) | (fs_rd << 24) |
                                (fs_wr << 32) | (fs_hd << 40) | flags_hi;
            bs->diag_words[1] = ((uint64_t)(gs->last_render.width & 0xffffu)) |
                                ((uint64_t)(gs->last_render.height & 0xffffu) << 16) |
                                ((uint64_t)(gs->last_render.utile_width & 0xffu) << 32) |
                                ((uint64_t)(gs->last_render.utile_height & 0xffu) << 40) |
                                ((uint64_t)(gs->last_render.flags & 0xffffu) << 48);
            const uint8_t *sc = (const uint8_t *)ru->scene.mem.cpu;
            bs->diag_words[2] = sc != NULL ? get64_unaligned_v(sc, 0x600u) : 0u; /* ta_start */
            bs->diag_words[3] = sc != NULL ? get64_unaligned_v(sc, 0x608u) : 0u; /* ta_end */
            bs->diag_words[4] = sc != NULL ? get64_unaligned_v(sc, 0x620u) : 0u; /* frag_start */
            bs->diag_words[5] = sc != NULL ? get64_unaligned_v(sc, 0x628u) : 0u; /* frag_end */
            bs->diag_words[6] = get64_unaligned_v(gs->r_descriptor.mem.cpu, UMA_COMPLETED_OFF);
            bs->diag_words[7] = (head_slot->uma_target & 0xffffffffu) |
                                ((uint64_t)get32_v(gs->render_notifier.mem.cpu, NOTIFIER_FS_STAMP) << 32);
        }
        uint64_t detail = ((uint64_t)get32_v(gs->q_ta.fw_stamp.mem.cpu, 0u) << 32) |
                          (uint64_t)get32_v(gs->q_fs.fw_stamp.mem.cpu, 0u);
        job_fault(job, AGXW_G17_JOB_STAGE_DRAW_POLL, AGXW_G17_JOB_ERR_TIMEOUT, detail);
        return AGXW_G17_JOB_ERR_TIMEOUT;
    }
    return AGXW_G17_JOB_SERVICE_PENDING;
}

int agxw_g15_job_retirement_proven(struct agxw_g17_job *job)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted || job->inflight_generation != 0u)
        return 0;

    if (get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_READ) != gs->q_ta.head ||
        get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_WRITE) != gs->q_ta.head ||
        get32_v(gs->q_fs.qstate.mem.cpu, QSTATE_READ) != gs->q_fs.head ||
        get32_v(gs->q_fs.qstate.mem.cpu, QSTATE_WRITE) != gs->q_fs.head ||
        get32_v(gs->q_cp.qstate.mem.cpu, QSTATE_READ) != gs->q_cp.head ||
        get32_v(gs->q_cp.qstate.mem.cpu, QSTATE_WRITE) != gs->q_cp.head)
        return 0;

    if (gs->draw_ordinal != 0u)
    {
        if (get32_v(gs->q_ta.fw_stamp.mem.cpu, 0u) != gs->q_ta.target_stamp ||
            get32_v(gs->render_notifier.mem.cpu, NOTIFIER_TA_STAMP) != gs->q_ta.target_stamp ||
            get32_v(gs->q_fs.fw_stamp.mem.cpu, 0u) != gs->q_fs.target_stamp ||
            get32_v(gs->render_notifier.mem.cpu, NOTIFIER_FS_STAMP) != gs->q_fs.target_stamp)
            return 0;
    }
    if (gs->compute_ordinal != 0u)
    {
        if (get32_v(gs->q_cp.fw_stamp.mem.cpu, 0u) != gs->q_cp.target_stamp ||
            get32_v(gs->compute_notifier.mem.cpu, NOTIFIER_CP_STAMP) != gs->q_cp.target_stamp)
            return 0;
    }
    if (gs->r_uma_exposed &&
        get64_unaligned_v(gs->r_descriptor.mem.cpu, UMA_COMPLETED_OFF) != gs->r_uma_submitted)
        return 0;
    if (gs->cp_inflight_count != 0u)
        return 0;
    if (gs->cp_exposed &&
        get64_unaligned_v(gs->cp_descriptor.mem.cpu, UMA_COMPLETED_OFF) != gs->cp_submitted)
        return 0;
    return agxw_g15_boot_channel_idle(job->boot, AGXW_G15_CHANNEL_TA) &&
           agxw_g15_boot_channel_idle(job->boot, AGXW_G15_CHANNEL_FS) &&
           agxw_g15_boot_channel_idle(job->boot, AGXW_G15_CHANNEL_COMPUTE);
}

int agxw_g15_job_compute_generation_retired_proven(struct agxw_g17_job *job, uint32_t generation)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted || generation == 0u ||
        generation > job->compute_generation)
        return 0;
    if (gs->cp_inflight_count == 0u && !gs->inflight_is_compute)
        return agxw_g15_job_retirement_proven(job);
    for (uint32_t i = 0; i < gs->cp_inflight_count; i++)
    {
        uint32_t idx = (gs->cp_inflight_head + i) % G15_CP_UNITS;
        if (gs->cp_inflight[idx].generation == generation)
            return 0;
    }
    uint32_t want = stamp_of(generation);
    uint32_t cp_fw = get32_v(gs->q_cp.fw_stamp.mem.cpu, 0u);
    uint32_t cp_us = get32_v(gs->compute_notifier.mem.cpu, NOTIFIER_CP_STAMP);
    if (!stamp_reached(cp_fw, want, gs->q_cp.target_stamp) ||
        !stamp_reached(cp_us, want, gs->q_cp.target_stamp))
        return 0;
    return 1;
}

int agxw_g15_job_generation_retired_proven(struct agxw_g17_job *job, uint32_t generation)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted || generation == 0u ||
        generation > job->generation)
        return 0;
    if (gs->inflight_count == 0u && !gs->inflight_is_compute)
        return agxw_g15_job_retirement_proven(job);
    for (uint32_t i = 0; i < gs->inflight_count; i++)
    {
        uint32_t idx = (gs->inflight_head + i) % G15_UNITS;
        if (gs->inflight[idx].generation == generation)
            return 0;
    }
    uint32_t want = stamp_of(generation);
    uint32_t fs_fw = get32_v(gs->q_fs.fw_stamp.mem.cpu, 0u);
    uint32_t fs_us = get32_v(gs->render_notifier.mem.cpu, NOTIFIER_FS_STAMP);
    if (!stamp_reached(fs_fw, want, gs->q_fs.target_stamp) ||
        !stamp_reached(fs_us, want, gs->q_fs.target_stamp))
        return 0;
    if (gs->r_uma_exposed &&
        (int64_t)(get64_unaligned_v(gs->r_descriptor.mem.cpu, UMA_COMPLETED_OFF) -
                  (uint64_t)generation * 2u) < 0)
        return 0;
    return 1;
}

int agxw_g15_job_can_pipeline(const struct agxw_g17_job *job, const void *command, size_t bytes)
{
    const struct agxw_g15_job_state *gs =
        (job != NULL) ? (const struct agxw_g15_job_state *)job->g15 : NULL;
    (void)command;
    (void)bytes;
    if (job == NULL || gs == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted)
        return 0;
    /* Depth-4 hardware render pipelining on one shared PB manager (id=0, initbm
     * already completed on generation 1) and one shared Render UMA manager (slot 33). */
    return job->generation > 0u && gs->pb_exposed != 0u &&
           gs->inflight_is_compute == 0u &&
           gs->inflight_count > 0u && gs->inflight_count < g15_render_pipeline_limit(job) &&
           gs->draw_ordinal < 0x00fffeffu;
}

int agxw_g15_job_can_pipeline_compute(const struct agxw_g17_job *job)
{
    const struct agxw_g15_job_state *gs =
        (job != NULL) ? (const struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || !job->published || job->faulted || job->boot == NULL ||
        !job->boot->running || job->boot->faulted)
        return 0;
    return gs->inflight_count == 0u && gs->inflight_is_compute != 0u &&
           gs->cp_inflight_count > 0u && gs->cp_inflight_count < G15_CP_UNITS &&
           gs->compute_ordinal < 0x00fffeffu;
}

int agxw_g15_job_needs_settle(const struct agxw_g17_job *job)
{
    const struct agxw_g15_job_state *gs =
        (job != NULL) ? (const struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || job->boot == NULL || job->faulted ||
        job->inflight_generation == 0u)
        return 0;
    if (gs->inflight_is_compute)
    {
        if (gs->cp_inflight_count == 0u)
            return 0;
        const struct g15_inflight_compute *slot = &gs->cp_inflight[gs->cp_inflight_head];
        return stamp_reached(get32_v(gs->q_cp.fw_stamp.mem.cpu, 0u), slot->cp_stamp,
                             gs->q_cp.target_stamp) ||
               stamp_reached(get32_v(gs->compute_notifier.mem.cpu, NOTIFIER_CP_STAMP),
                             slot->cp_stamp, gs->q_cp.target_stamp);
    }
    if (gs->inflight_count == 0u)
        return 0;
    const struct g15_inflight_render *slot = &gs->inflight[gs->inflight_head];
    return stamp_reached(get32_v(gs->q_fs.fw_stamp.mem.cpu, 0u), slot->fs_stamp,
                         gs->q_fs.target_stamp) ||
           stamp_reached(get32_v(gs->render_notifier.mem.cpu, NOTIFIER_FS_STAMP), slot->fs_stamp,
                         gs->q_fs.target_stamp);
}

int agxw_g15_job_read_timestamps(const struct agxw_g17_job *job, uint32_t generation,
                                 uint64_t *ta_start, uint64_t *ta_end,
                                 uint64_t *frag_start, uint64_t *frag_end)
{
    const struct agxw_g15_job_state *gs =
        (job != NULL) ? (const struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || generation == 0u)
        return 0;
    for (uint32_t k = 0u; k < G15_UNITS; k++)
    {
        const struct g15_render_unit *ru = &gs->render[k];
        if (ru->last_gen == generation && ru->scene.mem.cpu != NULL)
        {
            const uint8_t *sc = (const uint8_t *)ru->scene.mem.cpu;
            if (ta_start != NULL)
                *ta_start = get64_unaligned_v(sc, 0x600u);
            if (ta_end != NULL)
                *ta_end = get64_unaligned_v(sc, 0x608u);
            if (frag_start != NULL)
                *frag_start = get64_unaligned_v(sc, 0x620u);
            if (frag_end != NULL)
                *frag_end = get64_unaligned_v(sc, 0x628u);
            return 1;
        }
    }
    return 0;
}

int agxw_g15_job_read_compute_timestamps(const struct agxw_g17_job *job, uint32_t generation,
                                         uint64_t *start_out, uint64_t *end_out)
{
    const struct agxw_g15_job_state *gs =
        (job != NULL) ? (const struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || generation == 0u)
        return 0;
    for (uint32_t k = 0u; k < G15_CP_UNITS; k++)
    {
        const struct g15_compute_unit *cu = &gs->compute[k];
        if (cu->last_gen == generation && cu->its.mem.cpu != NULL)
        {
            const uint8_t *its = (const uint8_t *)cu->its.mem.cpu;
            if (start_out != NULL)
                *start_out = get64_unaligned_v(its, 0u);
            if (end_out != NULL)
                *end_out = get64_unaligned_v(its, 8u);
            return 1;
        }
    }
    return 0;
}

int agxw_g15_job_handoff_ready(struct agxw_g17_job *job)
{
    return agxw_g15_job_retirement_proven(job);
}

uint32_t agxw_g15_job_collect_objects(struct agxw_g17_job *job,
                                      const struct agxw_g17_job_object **out, uint32_t capacity)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || out == NULL || gs->all_object_count == 0u ||
        gs->all_object_count > capacity)
        return 0u;
    for (uint32_t i = 0; i < gs->all_object_count; i++)
        out[i] = gs->all_objects[i];
    return gs->all_object_count;
}

int agxw_g15_job_scrub(struct agxw_g17_job *job)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || !agxw_g15_job_handoff_ready(job))
        return AGXW_G17_JOB_ERR_STATE;

    /* On G15C 26B123, firmware-owned UMA/PB descriptors & lists MUST NOT be reset
     * after exposure; scrub only per-pass and per-compute client scratch memory. */
    uint64_t scrubbed_bytes = 0u;
    for (uint32_t k = 0; k < G15_UNITS; k++)
    {
        if (gs->render[k].clean)
            continue;
        uint64_t tpc_bytes = gs->render[k].tpc_dirty;
        uint64_t tm_bytes = gs->render[k].tilemap_dirty;
        scrub_render_pass(&gs->render[k]);
        scrubbed_bytes += tpc_bytes + tm_bytes + 0x4000u + 0x4000u + 0x20000u + 0x4000u +
                          0x10000u + SCENE_SIZE + 3u * 0x4000u;
    }
    for (uint32_t k = 0; k < G15_CP_UNITS; k++)
    {
        scrub_compute_unit(&gs->compute[k]);
        scrubbed_bytes += 0x4000u + 0x40000u + 0x4000u;
    }
    mem_barrier(job->boot);
    job->scrubbed = 1u;
    job->scrubs++;
    job->scrub_bytes = scrubbed_bytes;
    job->scrub_detail = 0u;
    return 0;
}

int agxw_g15_job_rebind_ex(struct agxw_g17_job *job, const struct agxw_g17_job_vm *vm,
                           uint32_t flags)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    int allow_aliased = (flags & AGXW_G17_JOB_REBIND_ALLOW_ALIASED) != 0u;
    int st;

    if (job == NULL || gs == NULL || vm == NULL || vm->mapper == NULL || vm->context != job->context)
        return AGXW_G17_JOB_ERR_ARGUMENT;
    if (!agxw_g15_job_handoff_ready(job))
        return AGXW_G17_JOB_ERR_STATE;

    for (uint32_t i = 0; i < gs->all_object_count; i++)
    {
        st = map_user_obj_into(job, vm->mapper, gs->all_objects[i], allow_aliased);
        if (st != 0)
        {
            job->handoff_detail = gs->all_objects[i]->va;
            return st;
        }
    }

    if (vm->ttb0 != job->vm_ttb[0] || vm->ttb1 != job->vm_ttb[1])
    {
        gs->binding_generation++;
        if (gs->binding_generation == 0u)
            gs->binding_generation = 1u;
    }
    job->vm = vm->mapper;
    job->vm_ttb[0] = vm->ttb0;
    job->vm_ttb[1] = vm->ttb1;
    job->trace.ttbat[0] = vm->ttb0;
    job->trace.ttbat[1] = vm->ttb1;
    job->handoffs++;
    job->needs_command = 1u;
    job->scrubbed = 0u;
    job->handoff_detail = 0u;
    mem_barrier(job->boot);
    agxw_g17_boot_invalidate_asid(job->boot, job->context);
    return 0;
}

int agxw_g15_job_handoff_fast(struct agxw_g17_job *job, const struct agxw_g17_job_vm *vm)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    if (job == NULL || gs == NULL || vm == NULL || vm->mapper == NULL || vm->context != job->context)
        return AGXW_G17_JOB_ERR_ARGUMENT;
    if (!agxw_g15_job_handoff_ready(job))
        return AGXW_G17_JOB_ERR_STATE;

    if (vm->ttb0 != job->vm_ttb[0] || vm->ttb1 != job->vm_ttb[1])
    {
        gs->binding_generation++;
        if (gs->binding_generation == 0u)
            gs->binding_generation = 1u;
    }
    job->vm = vm->mapper;
    job->vm_ttb[0] = vm->ttb0;
    job->vm_ttb[1] = vm->ttb1;
    job->trace.ttbat[0] = vm->ttb0;
    job->trace.ttbat[1] = vm->ttb1;
    job->handoffs++;
    job->needs_command = 1u;
    job->scrubbed = 0u;
    job->handoff_detail = 0u;
    return 0;
}

int agxw_g15_job_ta_split_ready_at(const struct agxw_g17_job *job, uint32_t expected_outer_head)
{
    (void)job;
    (void)expected_outer_head;
    return 0; /* G15C publishes paired FS+TA directly (no M5 split-TA path). */
}

void agxw_g15_job_stall_progress(struct agxw_g17_job *job, int snapshot_trace,
                                 struct agxw_g17_stall_progress *out)
{
    struct agxw_g15_job_state *gs =
        (job != NULL) ? (struct agxw_g15_job_state *)job->g15 : NULL;
    (void)snapshot_trace;
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (job == NULL || gs == NULL || !job->published)
        return;
    out->stage = job->trace.stage;
    out->phase = job->inflight_phase;
    out->generation = job->inflight_generation != 0u ? job->inflight_generation : job->generation;
    out->faulted = (job->faulted || (job->boot != NULL && job->boot->faulted)) ? 1u : 0u;
    out->polls = job->inflight_polls;
    out->inner[0] = get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_READ);
    out->inner[1] = get32_v(gs->q_ta.qstate.mem.cpu, QSTATE_WRITE);
    out->inner[2] = gs->q_ta.head;
    out->inner[3] = get32_v(gs->q_fs.qstate.mem.cpu, QSTATE_READ);
    out->inner[4] = get32_v(gs->q_fs.qstate.mem.cpu, QSTATE_WRITE);
    out->inner[5] = gs->q_fs.head;
    out->inner_head = gs->inflight_is_compute ? gs->q_cp.head : gs->q_fs.head;
    out->ta_stamp = get32_v(gs->q_ta.fw_stamp.mem.cpu, 0u);
    out->fragment_stamp = get32_v(gs->q_fs.fw_stamp.mem.cpu, 0u);
    out->expected_stamp = gs->inflight_is_compute
                              ? gs->inflight_cp_stamp
                              : (gs->inflight_count > 0u
                                     ? gs->inflight[gs->inflight_head].fs_stamp
                                     : gs->q_fs.target_stamp);
    out->signalled = job->boot != NULL ? job->boot->signalled[0] : 0u;
}
