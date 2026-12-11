/* SPDX-License-Identifier: MIT */
/*
 * Fixed-point 4th-order Linkwitz-Riley (LR4) 2-way speaker crossover + woofer
 * subsonic excursion protection + peak ceiling at 48 kHz.
 *
 * See AppleMcaCrossoverCore.h for the acoustic and safety rationale.
 * Pure integer arithmetic: no floating point, no WDK dependency.
 */

#include "AppleMcaCrossoverCore.h"
#include "AppleMcaRenderCore.h"

/*
 * Q2.30 biquad coefficients at Fs = 48000 Hz, Q = 1/sqrt(2) (2nd-order
 * Butterworth; cascading two identical sections yields a 4th-order
 * Linkwitz-Riley filter with -6.0 dB at fc and flat in-phase summation):
 *
 *   y[n] = (b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]) >> 30
 */
struct ntasi_mca_biquad_coef {
    int64_t b0;
    int64_t b1;
    int64_t b2;
    int64_t a1;
    int64_t a2;
};

/* 2nd-order Butterworth HPF @ 150 Hz, Fs = 48000 Hz (Q2.30) */
static const struct ntasi_mca_biquad_coef k_hpf_150 = {
    1058936991LL, -2117873982LL, 1058936991LL, -2117669842LL, 1044336297LL
};

/* 2nd-order Butterworth LPF @ 1600 Hz, Fs = 48000 Hz (Q2.30) */
static const struct ntasi_mca_biquad_coef k_lpf_1600 = {
    10228209LL, 20456419LL, 10228209LL, -1831322672LL, 798493686LL
};

/* 2nd-order Butterworth HPF @ 1600 Hz, Fs = 48000 Hz (Q2.30) */
static const struct ntasi_mca_biquad_coef k_hpf_1600 = {
    925889545LL, -1851779091LL, 925889545LL, -1831322672LL, 798493686LL
};

/*
 * Internal sample domain: input 24-in-32 (Q31) is shifted right by 2 into Q29
 * (range +-2^29, keeping 29 bits = 24 valid bits + 5 fractional guard bits).
 * With Q2.30 coefficients (|c| < 2^31), each product is < 2^60 and the 5-term
 * sum fits comfortably inside signed int64_t with zero overflow risk.
 *
 * State clamp at +-2^30 (twice full-scale Q29) prevents any runaway transient
 * from approaching int64_t overflow across cascaded stages.
 */
#define NTASI_XOVER_STATE_LIMIT ((int64_t)1073741824LL) /* 2^30 */

/*
 * Output peak ceiling in Q31 (24-in-32): 0.85 * 2^31 (-1.41 dBFS) for woofers,
 * and 0.80 (-1.94 dB) level trim + 0.80 * 2^31 (-1.94 dBFS) peak ceiling for
 * tweeters to match dual-woofer acoustic sensitivity and preserve extra
 * tweeter excursion margin.
 */
#define NTASI_XOVER_WOOFER_PEAK_Q31  ((int64_t)0x6CCCCB00LL) /* ~0.85 * 2^31, 24-bit aligned */
#define NTASI_XOVER_TWEETER_PEAK_Q31 ((int64_t)0x66666600LL) /* ~0.80 * 2^31, 24-bit aligned */
#define NTASI_XOVER_TWEETER_TRIM_Q15 ((int64_t)26214LL)      /* 0.80 * 2^15 */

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

/*
 * Arithmetic right shift that avoids implementation-defined signed shift
 * warnings under UBSan / -Wpedantic while rounding toward zero/negative
 * consistently across compilers.
 */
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

static int32_t q29_to_24in32(int64_t q29, int64_t peak_q31)
{
    int64_t q31 = clamp_i64(q29 * 4LL, peak_q31);
    /* Mask low 8 padding bits so output remains canonical 24-in-32. */
    uint32_t u = (uint32_t)(int32_t)q31 & 0xFFFFFF00u;
    return (int32_t)u;
}

static void process_side(struct ntasi_mca_crossover_side *side, int32_t sample,
                         int32_t *out_woofer, int32_t *out_tweeter)
{
    int64_t x = rshift_i64((int64_t)sample, 2u);
    int64_t wf;
    int64_t tw;

    /* Woofer: 150 Hz LR4 subsonic HPF -> 1600 Hz LR4 crossover LPF */
    wf = biquad_step(&side->wf_hpf[0], &k_hpf_150, x);
    wf = biquad_step(&side->wf_hpf[1], &k_hpf_150, wf);
    wf = biquad_step(&side->wf_lpf[0], &k_lpf_1600, wf);
    wf = biquad_step(&side->wf_lpf[1], &k_lpf_1600, wf);

    /* Tweeter: 1600 Hz LR4 crossover HPF + -1.94 dB trim */
    tw = biquad_step(&side->tw_hpf[0], &k_hpf_1600, x);
    tw = biquad_step(&side->tw_hpf[1], &k_hpf_1600, tw);
    tw = rshift_i64(tw * NTASI_XOVER_TWEETER_TRIM_Q15, 15u);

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
    zero_biquad(&side->wf_hpf[0]);
    zero_biquad(&side->wf_hpf[1]);
    zero_biquad(&side->wf_lpf[0]);
    zero_biquad(&side->wf_lpf[1]);
    zero_biquad(&side->tw_hpf[0]);
    zero_biquad(&side->tw_hpf[1]);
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
