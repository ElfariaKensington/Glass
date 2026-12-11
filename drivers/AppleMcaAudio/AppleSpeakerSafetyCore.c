/* SPDX-License-Identifier: MIT */
/*
 * Voice-coil thermal protection for the J414s speaker array.
 * See AppleSpeakerSafetyCore.h for the provenance and the reasoning.
 *
 * No MMIO, no I2C, no WDK dependency, no floating point: this file is pure
 * integer arithmetic over caller-supplied I/V sense frames, so it can be run
 * bit-exactly on the host by tests/AppleSpeakerSafetyCoreTests.c.
 */

#include "AppleSpeakerSafetyCore.h"

/* ======================================================================== */
/*  Q31.32 fixed point                                                      */
/* ======================================================================== */

static uint64_t ntasi_fx_abs_u64(ntasi_fx_t v, bool *negative)
{
    if (v < 0) {
        *negative = true;
        /* Written this way so INT64_MIN does not overflow on negation. */
        return (uint64_t)(-(v + 1)) + 1u;
    }
    *negative = false;
    return (uint64_t)v;
}

ntasi_fx_t ntasi_fx_mul(ntasi_fx_t a, ntasi_fx_t b)
{
    bool na = false;
    bool nb = false;
    uint64_t ua = ntasi_fx_abs_u64(a, &na);
    uint64_t ub = ntasi_fx_abs_u64(b, &nb);
    bool neg = (na != nb);

    uint64_t a_lo = ua & 0xffffffffu;
    uint64_t a_hi = ua >> 32;
    uint64_t b_lo = ub & 0xffffffffu;
    uint64_t b_hi = ub >> 32;

    uint64_t ll = a_lo * b_lo;
    uint64_t lh = a_lo * b_hi;
    uint64_t hl = a_hi * b_lo;
    uint64_t hh = a_hi * b_hi;

    uint64_t mid = (ll >> 32) + (lh & 0xffffffffu) + (hl & 0xffffffffu);
    uint64_t hi = hh + (lh >> 32) + (hl >> 32) + (mid >> 32);
    uint64_t lo = (ll & 0xffffffffu) | (mid << 32);

    /* The Q31.32 product is the 128-bit value shifted right by 32. */
    uint64_t res_lo = (lo >> 32) | (hi << 32);
    uint64_t res_hi = hi >> 32;

    if (res_hi != 0u || res_lo > (uint64_t)INT64_MAX) {
        return neg ? NTASI_FX_MIN : NTASI_FX_MAX;
    }
    return neg ? -(ntasi_fx_t)res_lo : (ntasi_fx_t)res_lo;
}

/* (hi:lo) / d, assuming hi < d so the quotient fits in 64 bits. */
static uint64_t ntasi_udiv128(uint64_t hi, uint64_t lo, uint64_t d)
{
    uint64_t q = 0;
    unsigned int i;

    for (i = 0; i < 64u; i++) {
        uint64_t carry_out = hi >> 63;
        hi = (hi << 1) | (lo >> 63);
        lo <<= 1;
        q <<= 1;
        if (carry_out != 0u || hi >= d) {
            hi -= d;
            q |= 1u;
        }
    }
    return q;
}

ntasi_fx_t ntasi_fx_div(ntasi_fx_t a, ntasi_fx_t b)
{
    bool na = false;
    bool nb = false;
    uint64_t ua;
    uint64_t ub;
    uint64_t hi;
    uint64_t lo;
    uint64_t q;
    bool neg;

    if (b == 0) {
        return 0;
    }
    ua = ntasi_fx_abs_u64(a, &na);
    ub = ntasi_fx_abs_u64(b, &nb);
    neg = (na != nb);

    hi = ua >> 32;
    lo = ua << 32;
    if (hi >= ub) {
        return neg ? NTASI_FX_MIN : NTASI_FX_MAX;
    }
    q = ntasi_udiv128(hi, lo, ub);
    if (q > (uint64_t)INT64_MAX) {
        return neg ? NTASI_FX_MIN : NTASI_FX_MAX;
    }
    return neg ? -(ntasi_fx_t)q : (ntasi_fx_t)q;
}

ntasi_fx_t ntasi_fx_from_int(int64_t v)
{
    if (v > (int64_t)(INT64_MAX >> 32)) {
        return NTASI_FX_MAX;
    }
    if (v < -(int64_t)(INT64_MAX >> 32)) {
        return NTASI_FX_MIN;
    }
    return v * NTASI_FX_ONE;
}

ntasi_fx_t ntasi_fx_from_milli(int64_t milli)
{
    /* Exact: (milli << 32) / 1000, rounded to nearest. */
    bool neg = milli < 0;
    uint64_t m = neg ? (uint64_t)(-(milli + 1)) + 1u : (uint64_t)milli;
    uint64_t hi = m >> 32;
    uint64_t lo = m << 32;
    uint64_t q;

    if (hi >= 1000u) {
        return neg ? NTASI_FX_MIN : NTASI_FX_MAX;
    }
    q = ntasi_udiv128(hi, lo, 1000u);
    if (q > (uint64_t)INT64_MAX) {
        return neg ? NTASI_FX_MIN : NTASI_FX_MAX;
    }
    return neg ? -(ntasi_fx_t)q : (ntasi_fx_t)q;
}

int64_t ntasi_fx_to_milli(ntasi_fx_t v)
{
    ntasi_fx_t scaled = ntasi_fx_mul(v, ntasi_fx_from_int(1000));
    /* Round half away from zero. */
    if (scaled >= 0) {
        return (scaled + (NTASI_FX_ONE / 2)) >> 32;
    }
    return -((-scaled + (NTASI_FX_ONE / 2)) >> 32);
}

/* log10(2) in Q31.32: 0.30102999566398119521 * 2^32. */
#define NTASI_FX_LOG10_OF_2 ((ntasi_fx_t)1292913986)

static ntasi_fx_t ntasi_fx_log2(ntasi_fx_t v)
{
    int64_t exponent = 0;
    ntasi_fx_t frac = 0;
    ntasi_fx_t bit = NTASI_FX_ONE >> 1;
    unsigned int i;

    if (v <= 0) {
        return 0;
    }
    while (v >= (NTASI_FX_ONE << 1)) {
        v >>= 1;
        exponent++;
    }
    while (v < NTASI_FX_ONE) {
        v <<= 1;
        exponent--;
    }
    /* v is now in [1, 2); square repeatedly, harvesting one bit each time. */
    for (i = 0; i < 32u && bit != 0; i++) {
        v = ntasi_fx_mul(v, v);
        if (v >= (NTASI_FX_ONE << 1)) {
            v >>= 1;
            frac += bit;
        }
        bit >>= 1;
    }
    return ntasi_fx_from_int(exponent) + frac;
}

ntasi_fx_t ntasi_fx_log10(ntasi_fx_t v)
{
    if (v <= 0) {
        return 0;
    }
    return ntasi_fx_mul(ntasi_fx_log2(v), NTASI_FX_LOG10_OF_2);
}

/* ======================================================================== */
/*  J414s constants (== speakersafetyd conf/apple/j314.conf)                */
/* ======================================================================== */

const struct ntasi_spksafe_globals ntasi_spksafe_j414s_globals = {
    .t_ambient_mdeg = 50000,
    .t_hysteresis_mdeg = 5000,
    .t_window_mdeg = 20000,
    .channels = 12u,
    .period = 4096u,
    .visense_pcm = 2u,
};

/*
 * Order matches the is_chan/vs_chan assignment in j314.conf, which in turn
 * matches imon_slot/2 and vmon_slot/2 from the device tree -- two unrelated
 * sources agreeing, so the slot map is solid.  See drivers/AppleMcaAudio/README.md
 * section 8.
 */
const struct ntasi_spksafe_speaker_cfg
    ntasi_spksafe_j414s_speakers[NTASI_SPKSAFE_SPEAKER_COUNT] = {
    [NTASI_SPKSAFE_LEFT_WOOFER_1] = {
        .name = "Left Woofer 1", .group = 1u,
        .tr_coil_mdeg_per_w = 28090, .tr_magnet_mdeg_per_w = 34430,
        .tau_coil_ms = 3050, .tau_magnet_ms = 192450,
        .t_limit_mdeg = 140000, .t_headroom_mdeg = 10000,
        .z_nominal_mohm = 3200,
        .is_scale_milli = 3750, .vs_scale_milli = 14000,
        .is_chan = 0u, .vs_chan = 1u,
    },
    [NTASI_SPKSAFE_RIGHT_WOOFER_1] = {
        .name = "Right Woofer 1", .group = 1u,
        .tr_coil_mdeg_per_w = 28090, .tr_magnet_mdeg_per_w = 34430,
        .tau_coil_ms = 3050, .tau_magnet_ms = 192450,
        .t_limit_mdeg = 140000, .t_headroom_mdeg = 10000,
        .z_nominal_mohm = 3200,
        .is_scale_milli = 3750, .vs_scale_milli = 14000,
        .is_chan = 2u, .vs_chan = 3u,
    },
    [NTASI_SPKSAFE_LEFT_TWEETER] = {
        .name = "Left Tweeter", .group = 0u,
        .tr_coil_mdeg_per_w = 34500, .tr_magnet_mdeg_per_w = 48200,
        .tau_coil_ms = 2310, .tau_magnet_ms = 61400,
        .t_limit_mdeg = 140000, .t_headroom_mdeg = 10000,
        .z_nominal_mohm = 3200,
        .is_scale_milli = 3750, .vs_scale_milli = 14000,
        .is_chan = 4u, .vs_chan = 5u,
    },
    [NTASI_SPKSAFE_RIGHT_TWEETER] = {
        .name = "Right Tweeter", .group = 0u,
        .tr_coil_mdeg_per_w = 34500, .tr_magnet_mdeg_per_w = 48200,
        .tau_coil_ms = 2310, .tau_magnet_ms = 61400,
        .t_limit_mdeg = 140000, .t_headroom_mdeg = 10000,
        .z_nominal_mohm = 3200,
        .is_scale_milli = 3750, .vs_scale_milli = 14000,
        .is_chan = 6u, .vs_chan = 7u,
    },
    [NTASI_SPKSAFE_LEFT_WOOFER_2] = {
        .name = "Left Woofer 2", .group = 1u,
        .tr_coil_mdeg_per_w = 28090, .tr_magnet_mdeg_per_w = 34430,
        .tau_coil_ms = 3050, .tau_magnet_ms = 192450,
        .t_limit_mdeg = 140000, .t_headroom_mdeg = 10000,
        .z_nominal_mohm = 3200,
        .is_scale_milli = 3750, .vs_scale_milli = 14000,
        .is_chan = 8u, .vs_chan = 9u,
    },
    [NTASI_SPKSAFE_RIGHT_WOOFER_2] = {
        .name = "Right Woofer 2", .group = 1u,
        .tr_coil_mdeg_per_w = 28090, .tr_magnet_mdeg_per_w = 34430,
        .tau_coil_ms = 3050, .tau_magnet_ms = 192450,
        .t_limit_mdeg = 140000, .t_headroom_mdeg = 10000,
        .z_nominal_mohm = 3200,
        .is_scale_milli = 3750, .vs_scale_milli = 14000,
        .is_chan = 10u, .vs_chan = 11u,
    },
};

/* ======================================================================== */
/*  Model                                                                   */
/* ======================================================================== */

static ntasi_fx_t ntasi_fx_min(ntasi_fx_t a, ntasi_fx_t b)
{
    return a < b ? a : b;
}

static ntasi_fx_t ntasi_fx_max(ntasi_fx_t a, ntasi_fx_t b)
{
    return a > b ? a : b;
}

enum ntasi_spksafe_status
ntasi_spksafe_speaker_init(struct ntasi_spksafe_speaker_state *state,
                           const struct ntasi_spksafe_speaker_cfg *cfg,
                           const struct ntasi_spksafe_globals *g,
                           int32_t amp_gain_mdbv, bool assume_hot)
{
    ntasi_fx_t t_ambient;
    ntasi_fx_t t_limit;
    ntasi_fx_t tr_coil;
    ntasi_fx_t tr_magnet;
    ntasi_fx_t max_dt;
    ntasi_fx_t max_pwr;
    ntasi_fx_t z_nominal;
    ntasi_fx_t arg;
    ntasi_fx_t min_gain;

    if (state == NULL || cfg == NULL || g == NULL) {
        return NTASI_SPKSAFE_ERR_ARGUMENT;
    }
    if (cfg->is_chan >= g->channels || cfg->vs_chan >= g->channels) {
        return NTASI_SPKSAFE_ERR_ARGUMENT;
    }
    if (g->t_window_mdeg <= 0 || cfg->tau_coil_ms <= 0 || cfg->tau_magnet_ms <= 0) {
        return NTASI_SPKSAFE_ERR_ARGUMENT;
    }
    /* speakersafetyd asserts this; a t_limit inside the ambient + window band
     * would make the reduction term meaningless. */
    if (cfg->t_limit_mdeg - g->t_window_mdeg <= g->t_ambient_mdeg) {
        return NTASI_SPKSAFE_ERR_ARGUMENT;
    }
    if (cfg->z_nominal_mohm <= 0 ||
        cfg->tr_coil_mdeg_per_w + cfg->tr_magnet_mdeg_per_w <= 0) {
        return NTASI_SPKSAFE_ERR_ARGUMENT;
    }

    t_ambient = ntasi_fx_from_milli(g->t_ambient_mdeg);
    t_limit = ntasi_fx_from_milli(cfg->t_limit_mdeg);
    tr_coil = ntasi_fx_from_milli(cfg->tr_coil_mdeg_per_w);
    tr_magnet = ntasi_fx_from_milli(cfg->tr_magnet_mdeg_per_w);
    z_nominal = ntasi_fx_from_milli(cfg->z_nominal_mohm);

    /*
     * Starting temperature.  On Linux this is a /run flag file: absent means
     * "first start since boot, the speakers are cold", present means "the
     * daemon restarted, assume they are at the limit".  Windows has no
     * trustworthy equivalent -- a Windows boot can follow a macOS session that
     * was playing at full tilt -- so the driver always asks for the hot start.
     */
    state->t_coil = assume_hot
        ? t_limit
        : (t_limit - ntasi_fx_from_milli(g->t_window_mdeg) - NTASI_FX_ONE);
    state->t_magnet = t_ambient +
        ntasi_fx_mul(state->t_coil - t_ambient,
                     ntasi_fx_div(tr_magnet, tr_magnet + tr_coil));
    state->t_coil_hyst = 0;
    state->t_magnet_hyst = 0;
    state->last_power_w = 0;
    state->last_abs_i_a = 0;
    state->last_abs_v_v = 0;
    state->quiet_blocks = 0u;
    state->blocks = 0u;
    state->sense_ever_live = false;

    /*
     * The steady-state power the speaker can dissipate before the coil reaches
     * t_limit, versus the peak electrical power a full-scale signal can put
     * into it.  Their ratio in dB is how far the gain must fall at full limit.
     *
     *   max_pwr  = (t_limit - t_ambient) / (tr_coil + tr_magnet)
     *   peak_pwr = 10^(amp_gain_dBV/10) / z_nominal * 2
     *   min_gain = min(0, 10*log10(max_pwr / peak_pwr))
     *            = min(0, 10*log10(max_pwr * z_nominal / 2) - amp_gain_dBV)
     *
     * The rewrite on the last line removes the only place a pow10 would have
     * been needed, so this file carries a log10 and no exponential.
     */
    max_dt = t_limit - t_ambient;
    max_pwr = ntasi_fx_div(max_dt, tr_coil + tr_magnet);
    arg = ntasi_fx_div(ntasi_fx_mul(max_pwr, z_nominal), ntasi_fx_from_int(2));
    min_gain = ntasi_fx_mul(ntasi_fx_from_int(10), ntasi_fx_log10(arg)) -
               ntasi_fx_from_milli(amp_gain_mdbv);
    state->min_gain_db = ntasi_fx_min(min_gain, 0);
    state->gain_db = state->min_gain_db;
    state->initialised = true;

    return NTASI_SPKSAFE_OK;
}

enum ntasi_spksafe_status
ntasi_spksafe_run_block(struct ntasi_spksafe_speaker_state *state,
                        const struct ntasi_spksafe_speaker_cfg *cfg,
                        const struct ntasi_spksafe_globals *g,
                        const int16_t *frames, size_t frame_count,
                        uint32_t sample_rate, ntasi_fx_t *out_gain_db)
{
    ntasi_fx_t step;
    ntasi_fx_t tau_coil;
    ntasi_fx_t tau_magnet;
    ntasi_fx_t alpha_coil;
    ntasi_fx_t alpha_magnet;
    ntasi_fx_t tr_coil;
    ntasi_fx_t tr_magnet;
    ntasi_fx_t t_ambient;
    ntasi_fx_t hard_limit;
    ntasi_fx_t vs_scale;
    ntasi_fx_t is_scale;
    ntasi_fx_t pwr_sum = 0;
    ntasi_fx_t abs_i_sum = 0;
    ntasi_fx_t abs_v_sum = 0;
    ntasi_fx_t pwr_avg;
    ntasi_fx_t abs_i_avg;
    ntasi_fx_t abs_v_avg;
    ntasi_fx_t driven_floor;
    ntasi_fx_t temp;
    ntasi_fx_t reduction;
    ntasi_fx_t gain;
    ntasi_fx_t hysteresis;
    ntasi_fx_t t_limit;
    ntasi_fx_t t_window;
    ntasi_fx_t sense_floor;
    enum ntasi_spksafe_status status = NTASI_SPKSAFE_OK;
    size_t f;

    if (state == NULL || cfg == NULL || g == NULL || frames == NULL ||
        out_gain_db == NULL || !state->initialised) {
        if (out_gain_db != NULL) {
            *out_gain_db = state != NULL ? state->min_gain_db : 0;
        }
        return NTASI_SPKSAFE_ERR_ARGUMENT;
    }
    /* Fail closed on a bad rate rather than dividing by zero. */
    if (sample_rate == 0u || frame_count == 0u || g->channels == 0u ||
        cfg->is_chan >= g->channels || cfg->vs_chan >= g->channels) {
        *out_gain_db = state->min_gain_db;
        return NTASI_SPKSAFE_ERR_ARGUMENT;
    }

    step = ntasi_fx_div(NTASI_FX_ONE, ntasi_fx_from_int((int64_t)sample_rate));
    tau_coil = ntasi_fx_from_milli(cfg->tau_coil_ms);
    tau_magnet = ntasi_fx_from_milli(cfg->tau_magnet_ms);
    alpha_coil = ntasi_fx_div(step, tau_coil + step);
    alpha_magnet = ntasi_fx_div(step, tau_magnet + step);
    tr_coil = ntasi_fx_from_milli(cfg->tr_coil_mdeg_per_w);
    tr_magnet = ntasi_fx_from_milli(cfg->tr_magnet_mdeg_per_w);
    t_ambient = ntasi_fx_from_milli(g->t_ambient_mdeg);
    t_limit = ntasi_fx_from_milli(cfg->t_limit_mdeg);
    t_window = ntasi_fx_from_milli(g->t_window_mdeg);
    hysteresis = ntasi_fx_from_milli(g->t_hysteresis_mdeg);
    hard_limit = t_limit + ntasi_fx_from_milli(cfg->t_headroom_mdeg);
    vs_scale = ntasi_fx_from_milli(cfg->vs_scale_milli);
    is_scale = ntasi_fx_from_milli(cfg->is_scale_milli);
    sense_floor = ntasi_fx_from_milli(NTASI_SPKSAFE_SENSE_FLOOR_MA);
    driven_floor = ntasi_fx_from_milli(NTASI_SPKSAFE_DRIVEN_FLOOR_MV);

    for (f = 0; f < frame_count; f++) {
        const int16_t *frame = &frames[f * (size_t)g->channels];
        ntasi_fx_t v;
        ntasi_fx_t i;
        ntasi_fx_t p;
        ntasi_fx_t t_coil_target;
        ntasi_fx_t t_magnet_target;

        /* sample / 32768 * scale, without losing the low bits. */
        v = ntasi_fx_mul(ntasi_fx_from_int((int64_t)frame[cfg->vs_chan]), vs_scale) >> 15;
        i = ntasi_fx_mul(ntasi_fx_from_int((int64_t)frame[cfg->is_chan]), is_scale) >> 15;
        p = ntasi_fx_mul(v, i);

        t_coil_target = state->t_magnet + ntasi_fx_mul(p, tr_coil);
        t_magnet_target = t_ambient + ntasi_fx_mul(p, tr_magnet);

        state->t_coil += ntasi_fx_mul(alpha_coil, t_coil_target - state->t_coil);
        state->t_magnet += ntasi_fx_mul(alpha_magnet, t_magnet_target - state->t_magnet);

        /*
         * speakersafetyd panics here and lets the kernel re-clamp.  We keep
         * modelling (so the caller sees the whole block's state) but remember
         * that the limit was breached; the supervisor turns that into a
         * latched trip, which is the same outcome without an unwinding
         * userspace process in the middle of it.
         */
        if (state->t_coil > hard_limit || state->t_magnet > hard_limit) {
            status = NTASI_SPKSAFE_ERR_OVER_LIMIT;
        }

        pwr_sum += p;
        abs_i_sum += (i < 0) ? -i : i;
        abs_v_sum += (v < 0) ? -v : v;
    }

    pwr_avg = ntasi_fx_div(pwr_sum, ntasi_fx_from_int((int64_t)frame_count));
    abs_i_avg = ntasi_fx_div(abs_i_sum, ntasi_fx_from_int((int64_t)frame_count));
    abs_v_avg = ntasi_fx_div(abs_v_sum, ntasi_fx_from_int((int64_t)frame_count));
    state->last_power_w = pwr_avg;
    state->last_abs_i_a = abs_i_avg;
    state->last_abs_v_v = abs_v_avg;

    /* Sustained negative power is not physical; the sense stream is wrong. */
    if (pwr_avg < -ntasi_fx_from_milli(10)) {
        *out_gain_db = state->min_gain_db;
        return NTASI_SPKSAFE_ERR_BAD_SENSE;
    }

    /*
     * "Driven but silent" is the fault; "silent" is not.  Counting a block as
     * suspicious only when a real voltage was applied and no current came back
     * is what stops a quiet passage from tripping the protection, while still
     * catching a current sense that has stopped reporting.
     */
    if (abs_i_avg >= sense_floor) {
        state->sense_ever_live = true;
        state->quiet_blocks = 0u;
    } else if (abs_v_avg >= driven_floor) {
        if (state->quiet_blocks < UINT32_MAX) {
            state->quiet_blocks++;
        }
    } else {
        state->quiet_blocks = 0u;
    }

    /*
     * One-sided hysteresis: the held value tracks the temperature up
     * immediately, and follows it down only to within t_hysteresis.  Written
     * exactly as speakersafetyd writes it (max, then min).
     */
    state->t_coil_hyst =
        ntasi_fx_min(ntasi_fx_max(state->t_coil_hyst, state->t_coil),
                     state->t_coil + hysteresis);
    state->t_magnet_hyst =
        ntasi_fx_min(ntasi_fx_max(state->t_magnet_hyst, state->t_magnet),
                     state->t_magnet + hysteresis);

    temp = ntasi_fx_max(state->t_coil_hyst, state->t_magnet_hyst);
    reduction = ntasi_fx_div(temp - (t_limit - t_window), t_window);
    reduction = ntasi_fx_max(reduction, 0);
    gain = ntasi_fx_mul(state->min_gain_db, reduction);

    /* Snap a hair of reduction to exactly nominal, as speakersafetyd does. */
    if (gain > -ntasi_fx_from_milli(10)) {
        gain = 0;
    }
    state->gain_db = gain;
    state->blocks++;

    *out_gain_db = (status == NTASI_SPKSAFE_OK) ? gain : state->min_gain_db;
    return status;
}

void ntasi_spksafe_idle(struct ntasi_spksafe_speaker_state *state,
                        const struct ntasi_spksafe_speaker_cfg *cfg,
                        const struct ntasi_spksafe_globals *g,
                        uint64_t elapsed_us)
{
    ntasi_fx_t step;
    ntasi_fx_t alpha_coil;
    ntasi_fx_t alpha_magnet;
    ntasi_fx_t t_ambient;

    if (state == NULL || cfg == NULL || g == NULL || !state->initialised ||
        elapsed_us == 0u) {
        return;
    }
    if (elapsed_us > (uint64_t)INT64_MAX / 2u) {
        elapsed_us = (uint64_t)INT64_MAX / 2u;
    }

    step = ntasi_fx_div(ntasi_fx_from_int((int64_t)elapsed_us),
                        ntasi_fx_from_int(1000000));
    alpha_coil = ntasi_fx_div(step, ntasi_fx_from_milli(cfg->tau_coil_ms) + step);
    alpha_magnet = ntasi_fx_div(step, ntasi_fx_from_milli(cfg->tau_magnet_ms) + step);
    t_ambient = ntasi_fx_from_milli(g->t_ambient_mdeg);

    /* Same recurrence as run_block with p == 0.  Provably slower than the true
     * exponential decay, so the model stays on the hot (safe) side. */
    state->t_coil += ntasi_fx_mul(alpha_coil, state->t_magnet - state->t_coil);
    state->t_magnet += ntasi_fx_mul(alpha_magnet, t_ambient - state->t_magnet);

    state->t_coil_hyst = ntasi_fx_min(state->t_coil_hyst,
                                      state->t_coil +
                                          ntasi_fx_from_milli(g->t_hysteresis_mdeg));
    state->t_magnet_hyst = ntasi_fx_min(state->t_magnet_hyst,
                                        state->t_magnet +
                                            ntasi_fx_from_milli(g->t_hysteresis_mdeg));
}

uint8_t ntasi_spksafe_gain_to_dvc(ntasi_fx_t gain_db, uint8_t base_dvc)
{
    ntasi_fx_t steps_fx;
    int64_t steps;
    int64_t dvc;

    /* A positive "reduction" is nonsense; treat it as no reduction. */
    if (gain_db > 0) {
        gain_db = 0;
    }
    /* DVC counts 0.5 dB of attenuation per step. */
    steps_fx = ntasi_fx_mul(-gain_db, ntasi_fx_from_int(2));
    if (steps_fx < 0) {
        steps_fx = 0;
    }
    /* Round up: never under-attenuate. */
    steps = (steps_fx + (NTASI_FX_ONE - 1)) >> 32;

    dvc = (int64_t)base_dvc + steps;
    if (dvc > 0xC9) {
        dvc = 0xC9;
    }
    if (dvc < (int64_t)base_dvc) {
        dvc = (int64_t)base_dvc;
    }
    return (uint8_t)dvc;
}

/* ======================================================================== */
/*  Supervisor                                                              */
/* ======================================================================== */

/*
 * The DVC value the amplifiers rest at.  This is AppleTas2764Core's
 * NTASI_TAS2764_DVC_LOCKED; it is repeated rather than included so this file
 * stays free of every other dependency, and a host test asserts they agree.
 */
#define NTASI_SPKSAFE_DVC_LOCKED 0xC8u
#define NTASI_SPKSAFE_DVC_CHIP_MAX 0xC9u
/* NTASI_TAS2764_DVC_FLOOR: default -20 dB (40), or down to -7.0 dB (14) ONLY
 * when NTASI_MCA_CROSSOVER_ENABLED=1 compiles in the 2-way LR4 crossover and
 * woofer subsonic HPF.  Cross-checked against AppleTas2764Core.h by a host
 * test. */
#ifdef NTASI_TAS2764_DVC_FLOOR
#if NTASI_TAS2764_DVC_FLOOR < 40u
#if !defined(NTASI_MCA_CROSSOVER_ENABLED) || !NTASI_MCA_CROSSOVER_ENABLED
#error "NTASI_TAS2764_DVC_FLOOR < 40 (-20 dB) requires NTASI_MCA_CROSSOVER_ENABLED=1"
#endif
#if NTASI_TAS2764_DVC_FLOOR < 14u
#error "NTASI_TAS2764_DVC_FLOOR must be >= 14 (-7.0 dB) even with crossover enabled"
#endif
#endif
#define NTASI_SPKSAFE_DVC_FLOOR NTASI_TAS2764_DVC_FLOOR
#else
#define NTASI_SPKSAFE_DVC_FLOOR 40u
#endif

/* INT_LTCH0 bits that are genuine faults.  Bit 3 is "limiter active", which is
 * the part doing its job, not a failure. */
#define NTASI_SPKSAFE_LTCH0_FAULT_MASK 0xF7u

#define NTASI_SPKSAFE_LEASE_100NS ((uint64_t)NTASI_SPKSAFE_LEASE_MS * 10000u)

void ntasi_spksafe_supervisor_init(struct ntasi_spksafe_supervisor *sup,
                                   const struct ntasi_spksafe_globals *g,
                                   const struct ntasi_spksafe_speaker_cfg *cfg,
                                   uint8_t base_dvc, bool assume_hot,
                                   uint64_t now_100ns)
{
    unsigned int i;

    if (sup == NULL) {
        return;
    }
    for (i = 0; i < sizeof(*sup); i++) {
        ((unsigned char *)sup)[i] = 0;
    }

    sup->g = (g != NULL) ? *g : ntasi_spksafe_j414s_globals;
    sup->cfg = (cfg != NULL) ? cfg : ntasi_spksafe_j414s_speakers;

    /*
     * The resting attenuation, and the authorisation gate.
     *
     * Unauthorised (the shipped default), the quietest-allowed resting value is
     * the locked one, so nothing the caller passes can produce audible output.
     * Authorised, the caller may rest as loud as the -20 dB floor -- and no
     * louder, because that floor is an invariant of this hardware and not a
     * policy anybody may relax.  See NTASI_SPKSAFE_OUTPUT_AUTHORISED.
     */
    {
        uint8_t quietest_allowed = NTASI_SPKSAFE_OUTPUT_AUTHORISED
                                       ? (uint8_t)NTASI_SPKSAFE_DVC_FLOOR
                                       : (uint8_t)NTASI_SPKSAFE_DVC_LOCKED;

        sup->base_dvc = (base_dvc > quietest_allowed) ? base_dvc : quietest_allowed;
        if (sup->base_dvc > NTASI_SPKSAFE_DVC_CHIP_MAX) {
            sup->base_dvc = NTASI_SPKSAFE_DVC_CHIP_MAX;
        }
    }
    sup->armed = false;
    sup->tripped = false;
    sup->output_active = false;
    sup->trip_mask = 0u;
    sup->trip_speaker = ~0u;
    sup->now_100ns = now_100ns;
    sup->last_block_100ns = 0u;
    sup->have_block = false;
    sup->blocks_seen = 0u;

    for (i = 0; i < NTASI_SPKSAFE_SPEAKER_COUNT; i++) {
        enum ntasi_spksafe_status st =
            ntasi_spksafe_speaker_init(&sup->speakers[i], &sup->cfg[i], &sup->g,
                                       NTASI_SPKSAFE_AMP_GAIN_MDBV, assume_hot);
        if (st != NTASI_SPKSAFE_OK) {
            sup->trip_mask |= NTASI_SPKSAFE_TRIP_INTERNAL;
            sup->tripped = true;
            if (sup->trip_speaker == ~0u) {
                sup->trip_speaker = i;
            }
        }
        sup->dvc[i] = sup->base_dvc;
    }
    for (i = 0; i < NTASI_SPKSAFE_GROUP_COUNT; i++) {
        sup->group_gain_db[i] = 0;
    }
}

void ntasi_spksafe_supervisor_trip(struct ntasi_spksafe_supervisor *sup,
                                   uint32_t reason, unsigned int speaker)
{
    unsigned int i;

    if (sup == NULL) {
        return;
    }
    sup->trip_mask |= reason;
    if (!sup->tripped) {
        sup->trip_speaker = speaker;
    }
    sup->tripped = true;
    sup->armed = false;
    for (i = 0; i < NTASI_SPKSAFE_SPEAKER_COUNT; i++) {
        sup->dvc[i] = NTASI_SPKSAFE_DVC_CHIP_MAX;
    }
}

bool ntasi_spksafe_supervisor_arm(struct ntasi_spksafe_supervisor *sup,
                                  uint64_t now_100ns)
{
    if (sup == NULL) {
        return false;
    }
    if (sup->tripped) {
        return false;
    }
    /*
     * Refuse to arm until the sense stream has proved itself.  Without this,
     * a caller could enable output first and discover the sense path was dead
     * only after the coils had been heating for a second with the model
     * reading zeros.
     */
    if (sup->blocks_seen < NTASI_SPKSAFE_ARM_MIN_BLOCKS || !sup->have_block) {
        ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_NOT_ARMED, ~0u);
        return false;
    }
    if (now_100ns - sup->last_block_100ns > NTASI_SPKSAFE_LEASE_100NS) {
        ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_LEASE_EXPIRED, ~0u);
        return false;
    }
    sup->now_100ns = now_100ns;
    sup->armed = true;
    return true;
}

void ntasi_spksafe_supervisor_set_output_active(struct ntasi_spksafe_supervisor *sup,
                                                bool active, uint64_t now_100ns)
{
    if (sup == NULL) {
        return;
    }
    sup->now_100ns = now_100ns;
    if (active && (!sup->armed || sup->tripped)) {
        ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_NOT_ARMED, ~0u);
        sup->output_active = false;
        return;
    }
    sup->output_active = active;
    if (!active) {
        /* Nothing is being driven, so a missing sense block is expected. */
        sup->last_block_100ns = now_100ns;
    }
}

enum ntasi_spksafe_verdict
ntasi_spksafe_supervisor_on_sense_block(struct ntasi_spksafe_supervisor *sup,
                                        uint64_t now_100ns,
                                        const int16_t *frames, size_t frame_count,
                                        uint32_t sample_rate)
{
    ntasi_fx_t group_gain[NTASI_SPKSAFE_GROUP_COUNT];
    bool group_seen[NTASI_SPKSAFE_GROUP_COUNT];
    unsigned int i;

    if (sup == NULL) {
        return NTASI_SPKSAFE_VERDICT_MUTED;
    }
    if (frames == NULL || frame_count == 0u) {
        ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_BAD_SENSE, ~0u);
        return NTASI_SPKSAFE_VERDICT_MUTED;
    }
    if (sample_rate == 0u) {
        ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_RATE_UNKNOWN, ~0u);
        return NTASI_SPKSAFE_VERDICT_MUTED;
    }
    sup->now_100ns = now_100ns;

    /*
     * If a long gap passed since the last block, let the model cool for it.
     * speakersafetyd runs its catch-up when it misses at least four periods;
     * we use the same trigger, and the same "credit one period less than the
     * gap" so the block we are about to run is not counted twice.
     */
    if (sup->have_block && now_100ns > sup->last_block_100ns) {
        uint64_t gap_100ns = now_100ns - sup->last_block_100ns;
        uint64_t period_100ns =
            ((uint64_t)sup->g.period * 10000000u) / (uint64_t)sample_rate;
        if (period_100ns != 0u && gap_100ns > 4u * period_100ns) {
            uint64_t skip_us = (gap_100ns - period_100ns) / 10u;
            for (i = 0; i < NTASI_SPKSAFE_SPEAKER_COUNT; i++) {
                ntasi_spksafe_idle(&sup->speakers[i], &sup->cfg[i], &sup->g, skip_us);
            }
        }
    }

    for (i = 0; i < NTASI_SPKSAFE_GROUP_COUNT; i++) {
        group_gain[i] = 0;
        group_seen[i] = false;
    }

    for (i = 0; i < NTASI_SPKSAFE_SPEAKER_COUNT; i++) {
        ntasi_fx_t gain = 0;
        enum ntasi_spksafe_status st =
            ntasi_spksafe_run_block(&sup->speakers[i], &sup->cfg[i], &sup->g,
                                    frames, frame_count, sample_rate, &gain);
        unsigned int grp = sup->cfg[i].group;

        if (st == NTASI_SPKSAFE_ERR_OVER_LIMIT) {
            ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_OVER_LIMIT, i);
        } else if (st == NTASI_SPKSAFE_ERR_BAD_SENSE) {
            ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_BAD_SENSE, i);
        } else if (st != NTASI_SPKSAFE_OK) {
            ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_INTERNAL, i);
        }

        /*
         * Sense plausibility.  Only meaningful while something is actually
         * being driven: with no output there is legitimately no current.
         */
        if (sup->output_active &&
            sup->speakers[i].quiet_blocks >= NTASI_SPKSAFE_SENSE_DEAD_BLOCKS) {
            ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_SENSE_DEAD, i);
        }

        if (grp < NTASI_SPKSAFE_GROUP_COUNT) {
            if (!group_seen[grp] || gain < group_gain[grp]) {
                group_gain[grp] = gain;
                group_seen[grp] = true;
            }
        } else {
            ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_INTERNAL, i);
        }
    }

    /* link_gains: every speaker in a group gets the group's worst gain, so a
     * stereo pair cannot drift apart in level. */
    for (i = 0; i < NTASI_SPKSAFE_GROUP_COUNT; i++) {
        sup->group_gain_db[i] = group_seen[i] ? group_gain[i] : 0;
    }
    for (i = 0; i < NTASI_SPKSAFE_SPEAKER_COUNT; i++) {
        unsigned int grp = sup->cfg[i].group;
        ntasi_fx_t g = (grp < NTASI_SPKSAFE_GROUP_COUNT) ? sup->group_gain_db[grp]
                                                         : sup->speakers[i].min_gain_db;
        sup->dvc[i] = sup->tripped
            ? (uint8_t)NTASI_SPKSAFE_DVC_CHIP_MAX
            : ntasi_spksafe_gain_to_dvc(g, sup->base_dvc);
    }

    sup->last_block_100ns = now_100ns;
    sup->have_block = true;
    if (sup->blocks_seen < UINT64_MAX) {
        sup->blocks_seen++;
    }

    return ntasi_spksafe_supervisor_verdict(sup);
}

enum ntasi_spksafe_verdict
ntasi_spksafe_supervisor_tick(struct ntasi_spksafe_supervisor *sup,
                              uint64_t now_100ns)
{
    if (sup == NULL) {
        return NTASI_SPKSAFE_VERDICT_MUTED;
    }
    sup->now_100ns = now_100ns;

    /*
     * The watchdog.  While output is running, a sense block must arrive at
     * least every NTASI_SPKSAFE_LEASE_MS.  If one does not, the protection is
     * blind and the amplifiers must be re-clamped immediately -- exactly the
     * job macaudio.c's 250 ms lease does for speakersafetyd.
     */
    if (sup->output_active && !sup->tripped) {
        if (!sup->have_block ||
            now_100ns - sup->last_block_100ns > NTASI_SPKSAFE_LEASE_100NS) {
            ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_LEASE_EXPIRED, ~0u);
        }
    }
    return ntasi_spksafe_supervisor_verdict(sup);
}

void ntasi_spksafe_supervisor_on_amp_fault(struct ntasi_spksafe_supervisor *sup,
                                           unsigned int speaker, uint8_t int_ltch0)
{
    if (sup == NULL) {
        return;
    }
    if ((int_ltch0 & NTASI_SPKSAFE_LTCH0_FAULT_MASK) != 0u) {
        ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_AMP_FAULT, speaker);
    }
}

void ntasi_spksafe_supervisor_on_die_temp(struct ntasi_spksafe_supervisor *sup,
                                          unsigned int speaker, uint8_t raw)
{
    int celsius;

    if (sup == NULL || raw == 0u) {
        /* raw == 0 means the ADC has not sampled (it is off in software
         * shutdown).  Not a fault, and not evidence of anything. */
        return;
    }
    celsius = (int)raw - 93;
    if (celsius >= NTASI_SPKSAFE_DIE_TEMP_TRIP_C) {
        ntasi_spksafe_supervisor_trip(sup, NTASI_SPKSAFE_TRIP_DIE_TEMP, speaker);
    }
}

enum ntasi_spksafe_verdict
ntasi_spksafe_supervisor_verdict(const struct ntasi_spksafe_supervisor *sup)
{
    unsigned int i;

    if (sup == NULL || sup->tripped || !sup->armed) {
        return NTASI_SPKSAFE_VERDICT_MUTED;
    }
    if (!sup->have_block) {
        return NTASI_SPKSAFE_VERDICT_MUTED;
    }
    if (sup->now_100ns - sup->last_block_100ns > NTASI_SPKSAFE_LEASE_100NS) {
        return NTASI_SPKSAFE_VERDICT_MUTED;
    }
    for (i = 0; i < NTASI_SPKSAFE_GROUP_COUNT; i++) {
        if (sup->group_gain_db[i] != 0) {
            return NTASI_SPKSAFE_VERDICT_LIMITED;
        }
    }
    return NTASI_SPKSAFE_VERDICT_NOMINAL;
}

bool ntasi_spksafe_render_permitted(const struct ntasi_spksafe_supervisor *sup,
                                    uint64_t now_100ns)
{
    if (sup == NULL || sup->tripped || !sup->armed || !sup->have_block) {
        return false;
    }
    if (now_100ns - sup->last_block_100ns > NTASI_SPKSAFE_LEASE_100NS) {
        return false;
    }
    return true;
}

uint8_t ntasi_spksafe_supervisor_dvc(const struct ntasi_spksafe_supervisor *sup,
                                     unsigned int speaker)
{
    if (sup == NULL || speaker >= NTASI_SPKSAFE_SPEAKER_COUNT) {
        return (uint8_t)NTASI_SPKSAFE_DVC_CHIP_MAX;
    }
    if (sup->tripped || !sup->armed) {
        return (uint8_t)NTASI_SPKSAFE_DVC_CHIP_MAX;
    }
    return sup->dvc[speaker];
}

bool ntasi_spksafe_sense_proven(const struct ntasi_spksafe_supervisor *sup)
{
    unsigned int i;

    if (sup == NULL) {
        return false;
    }
    for (i = 0; i < NTASI_SPKSAFE_SPEAKER_COUNT; i++) {
        if (!sup->speakers[i].sense_ever_live) {
            return false;
        }
    }
    return true;
}

const char *ntasi_spksafe_trip_reason_name(uint32_t trip_mask)
{
    if ((trip_mask & NTASI_SPKSAFE_TRIP_OVER_LIMIT) != 0u) {
        return "modelled voice-coil temperature exceeded the limit";
    }
    if ((trip_mask & NTASI_SPKSAFE_TRIP_SENSE_DEAD) != 0u) {
        return "I/V sense reported no current while output was active";
    }
    if ((trip_mask & NTASI_SPKSAFE_TRIP_BAD_SENSE) != 0u) {
        return "I/V sense data is not physical";
    }
    if ((trip_mask & NTASI_SPKSAFE_TRIP_LEASE_EXPIRED) != 0u) {
        return "no I/V sense block within the protection lease";
    }
    if ((trip_mask & NTASI_SPKSAFE_TRIP_AMP_FAULT) != 0u) {
        return "amplifier reported a latched fault";
    }
    if ((trip_mask & NTASI_SPKSAFE_TRIP_DIE_TEMP) != 0u) {
        return "amplifier die temperature above the trip point";
    }
    if ((trip_mask & NTASI_SPKSAFE_TRIP_RATE_UNKNOWN) != 0u) {
        return "sample rate unknown, model cannot run";
    }
    if ((trip_mask & NTASI_SPKSAFE_TRIP_NOT_ARMED) != 0u) {
        return "output requested before the protection was armed";
    }
    if ((trip_mask & NTASI_SPKSAFE_TRIP_EXPLICIT) != 0u) {
        return "tripped on request";
    }
    if ((trip_mask & NTASI_SPKSAFE_TRIP_INTERNAL) != 0u) {
        return "internal invariant violated";
    }
    return NULL;
}
