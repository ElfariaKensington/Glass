/* SPDX-License-Identifier: MIT */
/*
 * Fixed-point 14-inch MacBook Pro (J314 / J414 / J514) speaker DSP pipeline at
 * 48 kHz:
 *   1. Bankstown psychoacoustic bass enhancer (20-200 Hz -> 200-600 Hz 2nd/3rd
 *      harmonics, matching AsahiLinux/asahi-audio j314/graph.json).
 *   2. 256-tap minimum-phase measured J314 woofer & tweeter speaker-correction
 *      and crossover FIRs (derived from AsahiLinux/asahi-audio firs/j314).
 *   3. 70 Hz LR4 woofer subsonic excursion HPF + 200 Hz tweeter safety HPF.
 *   4. Smooth rational soft-knee peak ceilings (no hard-clip crackle).
 *
 * Pure integer arithmetic: no floating point, no WDK dependency, safe at
 * DISPATCH_LEVEL.
 */

#include "AppleMcaCrossoverCore.h"
#include "AppleMcaJ314Fir.h"
#include "AppleMcaRenderCore.h"

struct ntasi_mca_biquad_coef {
    int64_t b0;
    int64_t b1;
    int64_t b2;
    int64_t a1;
    int64_t a2;
};

/* 2nd-order Butterworth filters at Fs = 48000 Hz (Q2.30) */
static const struct ntasi_mca_biquad_coef k_hpf_20 = {
    1071755951LL, -2143511901LL, 1071755951LL, -2143508228LL, 1069773750LL
};
static const struct ntasi_mca_biquad_coef k_hpf_70 = {
    1066807320LL, -2133614641LL, 1066807320LL, -2133569856LL, 1059917602LL
};
static const struct ntasi_mca_biquad_coef k_lpf_200 = {
    180629LL, 361258LL, 180629LL, -2107733822LL, 1034714513LL
};
static const struct ntasi_mca_biquad_coef k_hpf_200 = {
    1054047540LL, -2108095079LL, 1054047540LL, -2107733822LL, 1034714513LL
};
static const struct ntasi_mca_biquad_coef k_lpf_600 = {
    1568003LL, 3136005LL, 1568003LL, -2028333824LL, 960864011LL
};

/*
 * Internal sample domain: input 24-in-32 (Q31) is shifted right by 2 into Q29
 * (range +-2^29, 24 valid bits + 5 fractional guard bits).
 * State clamp at +-2^30 (twice full-scale Q29) keeps all Q2.30 biquad and Q30
 * FIR products safely within signed int64_t (L1 < 4 => |acc| < 2^62).
 */
#define NTASI_XOVER_STATE_LIMIT      ((int64_t)1073741824LL) /* 2^30 */
#define NTASI_XOVER_HEADROOM_Q15     ((int64_t)27554LL)      /* ~0.841 * 2^15 (-1.5 dB) */
#define NTASI_XOVER_WOOFER_PEAK_Q31  ((int64_t)0x73333300LL) /* ~0.90 * 2^31, 24-bit aligned */
#define NTASI_XOVER_TWEETER_PEAK_Q31 ((int64_t)0x6CCCCB00LL) /* ~0.85 * 2^31, 24-bit aligned */

/* Bankstown J314 parameters (Q15: 1.0 = 32768):
 *   sat_third = 2.25 (73728), sat_second = 1.35 (44237)
 *   w3 = blend * (pi / (0.5 + e)) * amt = 0.67 * 0.9762 * 1.45 = 0.9484 (31077)
 *   w2 = (1 - blend) * (pi / (0.5 + e)) * amt = 0.33 * 0.9762 * 1.45 = 0.4671 (15306)
 */
#define NTASI_BX_SAT_THIRD_Q15       ((int64_t)73728LL)
#define NTASI_BX_SAT_SECOND_Q15      ((int64_t)44237LL)
#define NTASI_BX_W3_Q15              ((int64_t)31077LL)
#define NTASI_BX_W2_Q15              ((int64_t)15306LL)

static int64_t clamp_i64(int64_t v, int64_t limit)
{
    if (v > limit) {
        return limit;
    }
    if (v < -limit) {
        return -limit;
    }
    return v;
}

static int64_t rshift_i64(int64_t v, unsigned int shift)
{
    if (v >= 0) {
        return (int64_t)((uint64_t)v >> shift);
    }
    return -(int64_t)((uint64_t)(-(v + 1)) >> shift) - 1;
}

static int64_t biquad_step(struct ntasi_mca_biquad_state *st,
                           const struct ntasi_mca_biquad_coef *c, int64_t x0)
{
    int64_t acc;
    int64_t y0;

    acc = c->b0 * x0 + c->b1 * st->x1 + c->b2 * st->x2 - c->a1 * st->y1 -
          c->a2 * st->y2;
    y0 = clamp_i64(rshift_i64(acc, 30u), NTASI_XOVER_STATE_LIMIT);

    st->x2 = st->x1;
    st->x1 = x0;
    st->y2 = st->y1;
    st->y1 = y0;
    return y0;
}

/* Fixed-point Pade [3/2] tanh(u) in Q15 (1.0 = 32768), max error < 0.004. */
static int64_t tanh_q15(int64_t u)
{
    const int64_t limit = 3LL * 32768LL;
    int64_t u2;
    int64_t num;
    int64_t den;

    if (u >= limit) {
        return 32768LL;
    }
    if (u <= -limit) {
        return -32768LL;
    }
    u2 = rshift_i64(u * u, 15u);
    num = u * (27LL * 32768LL + u2);
    den = 27LL * 32768LL + 9LL * u2;
    return num / den;
}

/* Bankstown psychoacoustic bass harmonic generator (Q29 in -> Q29 out). */
static int64_t bankstown_step(struct ntasi_mca_crossover_side *side, int64_t x)
{
    int64_t band;
    int64_t band_q15;
    int64_t sat_q15;
    int64_t harm;

    /* Extract 20-200 Hz bass fundamental */
    band = biquad_step(&side->bx_hpf_20, &k_hpf_20, x);
    band = biquad_step(&side->bx_lpf_200, &k_lpf_200, band);

    /* Symmetric 3rd harmonic + asymmetric 2nd harmonic saturation */
    band_q15 = rshift_i64(band, 14u); /* Q29 -> Q15 */
    sat_q15 = rshift_i64(NTASI_BX_W3_Q15 *
                             tanh_q15(rshift_i64(band_q15 * NTASI_BX_SAT_THIRD_Q15, 15u)),
                         15u);
    if (band_q15 <= 0) {
        sat_q15 += rshift_i64(NTASI_BX_W2_Q15 *
                                  tanh_q15(rshift_i64(band_q15 * NTASI_BX_SAT_SECOND_Q15, 15u)),
                              15u);
    }
    harm = clamp_i64(sat_q15 * 16384LL, NTASI_XOVER_STATE_LIMIT); /* Q15 -> Q29 */

    /* Keep only upper-bass harmonics (200-600 Hz) and mix back into signal */
    harm = biquad_step(&side->bx_hpf_200, &k_hpf_200, harm);
    harm = biquad_step(&side->bx_lpf_600, &k_lpf_600, harm);
    return clamp_i64(x + harm, NTASI_XOVER_STATE_LIMIT);
}

/*
 * Smooth rational soft-knee peak limiter: linear below 65% of peak_q31, then
 * smoothly compresses excess via knee + (excess * head) / (excess + head) so
 * bass transients stay punchy and never hard-clip into crackle while strictly
 * remaining inside [-peak_q31, +peak_q31].
 */
static int32_t q29_to_24in32(int64_t q29, int64_t peak_q31)
{
    int64_t q31 = q29 * 4LL;
    int64_t knee = (peak_q31 * 13LL) / 20LL;
    int64_t head = peak_q31 - knee;
    int64_t mag = (q31 < 0) ? -q31 : q31;

    if (mag > knee) {
        int64_t excess = mag - knee;
        int64_t soft = knee + (excess * head) / (excess + head);
        if (soft > peak_q31) {
            soft = peak_q31;
        }
        q31 = (q31 < 0) ? -soft : soft;
    }
    uint32_t u = (uint32_t)(int32_t)q31 & 0xFFFFFF00u;
    return (int32_t)u;
}

static void process_side(struct ntasi_mca_crossover_side *side, int32_t sample,
                         int32_t *out_woofer, int32_t *out_tweeter)
{
    int64_t x = rshift_i64((int64_t)sample, 2u);
    int64_t enhanced;
    int64_t wf_acc = 0;
    int64_t tw_acc = 0;
    int64_t wf;
    int64_t tw;
    unsigned int pos;
    unsigned int k;

    x = rshift_i64(x * NTASI_XOVER_HEADROOM_Q15, 15u);
    enhanced = bankstown_step(side, x);

    /* Push into shared 256-tap circular history buffer */
    pos = side->fir_pos;
    side->fir_hist[pos] = (int32_t)enhanced;
    side->fir_pos = (pos + 1u) & (NTASI_MCA_FIR_TAPS - 1u);

    /* Simultaneous 256-tap measured J314 woofer & tweeter FIR convolution */
    for (k = 0; k < NTASI_MCA_FIR_TAPS; k++) {
        int64_t h = (int64_t)side->fir_hist[(pos - k) & (NTASI_MCA_FIR_TAPS - 1u)];
        wf_acc += h * (int64_t)k_j314_woofer_fir_q30[k];
        tw_acc += h * (int64_t)k_j314_tweeter_fir_q30[k];
    }

    wf = clamp_i64(rshift_i64(wf_acc, 30u), NTASI_XOVER_STATE_LIMIT);
    tw = clamp_i64(rshift_i64(tw_acc, 30u), NTASI_XOVER_STATE_LIMIT);

    /* Subsonic excursion protection (70 Hz LR4 on woofers, 200 Hz HPF on tweeters) */
    wf = biquad_step(&side->wf_hpf[0], &k_hpf_70, wf);
    wf = biquad_step(&side->wf_hpf[1], &k_hpf_70, wf);
    tw = biquad_step(&side->tw_hpf, &k_hpf_200, tw);

    *out_woofer = q29_to_24in32(wf, NTASI_XOVER_WOOFER_PEAK_Q31);
    *out_tweeter = q29_to_24in32(tw, NTASI_XOVER_TWEETER_PEAK_Q31);
}

static void zero_biquad(struct ntasi_mca_biquad_state *st)
{
    st->x1 = 0;
    st->x2 = 0;
    st->y1 = 0;
    st->y2 = 0;
}

static void zero_side(struct ntasi_mca_crossover_side *side)
{
    unsigned int i;

    zero_biquad(&side->bx_hpf_20);
    zero_biquad(&side->bx_lpf_200);
    zero_biquad(&side->bx_hpf_200);
    zero_biquad(&side->bx_lpf_600);
    for (i = 0; i < NTASI_MCA_FIR_TAPS; i++) {
        side->fir_hist[i] = 0;
    }
    side->fir_pos = 0;
    zero_biquad(&side->wf_hpf[0]);
    zero_biquad(&side->wf_hpf[1]);
    zero_biquad(&side->tw_hpf);
}

void ntasi_mca_crossover_reset(struct ntasi_mca_crossover_state *state)
{
    if (state == NULL) {
        return;
    }
    zero_side(&state->left);
    zero_side(&state->right);
}

int ntasi_mca_crossover_map_stereo_to_amps(struct ntasi_mca_crossover_state *state,
                                           const int32_t *in, size_t frames,
                                           int32_t *out, size_t out_capacity)
{
    size_t f;

    if (state == NULL || in == NULL || out == NULL) {
        return NTASI_MCA_RENDER_ERR_ARGUMENT;
    }
    if (frames > (size_t)-1 / NTASI_SPKSAFE_SPEAKER_COUNT) {
        return NTASI_MCA_RENDER_ERR_GEOMETRY;
    }
    if (out_capacity < frames * NTASI_SPKSAFE_SPEAKER_COUNT) {
        return NTASI_MCA_RENDER_ERR_CAPACITY;
    }

    for (f = 0; f < frames; f++) {
        int32_t lw = 0;
        int32_t lt = 0;
        int32_t rw = 0;
        int32_t rt = 0;
        size_t base = f * NTASI_SPKSAFE_SPEAKER_COUNT;

        process_side(&state->left, in[f * 2u], &lw, &lt);
        process_side(&state->right, in[f * 2u + 1u], &rw, &rt);

        /*
         * Slot order matches ntasi_tas2764_j414s_amps[] / AppleMcaRenderCore:
         *   0 Left Woofer 1    1 Right Woofer 1
         *   2 Left Tweeter     3 Right Tweeter
         *   4 Left Woofer 2    5 Right Woofer 2
         */
        out[base + 0u] = lw;
        out[base + 1u] = rw;
        out[base + 2u] = lt;
        out[base + 3u] = rt;
        out[base + 4u] = lw;
        out[base + 5u] = rw;
    }

    return NTASI_MCA_RENDER_OK;
}
