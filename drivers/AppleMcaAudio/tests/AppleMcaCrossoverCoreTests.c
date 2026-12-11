/* SPDX-License-Identifier: MIT */
/*
 * Host tests for AppleMcaCrossoverCore: verifies tweeter bass rejection,
 * woofer subsonic excursion protection, woofer high-frequency rolloff,
 * left/right channel isolation, and full-scale transient stability.
 */

#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../AppleMcaCrossoverCore.h"
#include "../AppleMcaRenderCore.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int failures;

#define CHECK(cond, msg)                                                         \
    do {                                                                         \
        if (!(cond)) {                                                           \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, (msg));      \
            failures++;                                                          \
        }                                                                        \
    } while (0)

static void measure_sine(double freq_hz, double *wf_db, double *tw_db)
{
    enum { N = 4800 };
    static int32_t stereo[N * 2];
    static int32_t amps[N * 6];
    struct ntasi_mca_crossover_state st;
    double in_sq = 0.0;
    double wf_sq = 0.0;
    double tw_sq = 0.0;
    size_t f;

    ntasi_mca_crossover_reset(&st);
    for (f = 0; f < N; f++) {
        double s = 0.5 * 2147483648.0 * sin(2.0 * M_PI * freq_hz * (double)f / 48000.0);
        int32_t v = (int32_t)s & (int32_t)0xFFFFFF00u;
        stereo[f * 2u] = v;
        stereo[f * 2u + 1u] = v;
    }

    CHECK(ntasi_mca_crossover_map_stereo_to_amps(&st, stereo, N, amps, N * 6u) ==
              NTASI_MCA_RENDER_OK,
          "crossover map succeeds");

    /* Measure steady-state RMS over the second half. */
    for (f = N / 2; f < N; f++) {
        double x = (double)stereo[f * 2u];
        double w = (double)amps[f * 6u + 0u];
        double t = (double)amps[f * 6u + 2u];
        in_sq += x * x;
        wf_sq += w * w;
        tw_sq += t * t;
        /* Left woofer 1 and 2 must be identical; right side must match left. */
        CHECK(amps[f * 6u + 0u] == amps[f * 6u + 4u], "LW1 == LW2");
        CHECK(amps[f * 6u + 1u] == amps[f * 6u + 5u], "RW1 == RW2");
        CHECK(amps[f * 6u + 0u] == amps[f * 6u + 1u], "LW == RW on mono input");
        CHECK(amps[f * 6u + 2u] == amps[f * 6u + 3u], "LT == RT on mono input");
    }

    *wf_db = 10.0 * log10((wf_sq + 1.0) / (in_sq + 1.0));
    *tw_db = 10.0 * log10((tw_sq + 1.0) / (in_sq + 1.0));
}

static void test_frequency_protection(void)
{
    double wf = 0.0, tw = 0.0;

    /* Sub-bass (40 Hz): woofer must be attenuated >40 dB, tweeter >100 dB. */
    measure_sine(40.0, &wf, &tw);
    CHECK(wf < -40.0, "40 Hz woofer subsonic protection > 40 dB");
    CHECK(tw < -100.0, "40 Hz tweeter protection > 100 dB");

    /* Bass (100 Hz): woofer attenuated >12 dB, tweeter >85 dB. */
    measure_sine(100.0, &wf, &tw);
    CHECK(wf < -12.0, "100 Hz woofer subsonic rolloff > 12 dB");
    CHECK(tw < -85.0, "100 Hz tweeter protection > 85 dB");

    /* Lower-mid (400 Hz): woofer passes cleanly (~0 dB), tweeter blocked >45 dB. */
    measure_sine(400.0, &wf, &tw);
    CHECK(wf > -1.0 && wf < 0.5, "400 Hz woofer passband flat");
    CHECK(tw < -45.0, "400 Hz tweeter protection > 45 dB");

    /* 800 Hz: tweeter blocked >24 dB (plus hardware 800 Hz HPF on top). */
    measure_sine(800.0, &wf, &tw);
    CHECK(wf > -1.5 && wf < 0.5, "800 Hz woofer passband");
    CHECK(tw < -24.0, "800 Hz tweeter protection > 24 dB");

    /* Crossover (1600 Hz): woofer at -6 dB, tweeter at -8 dB (-6 dB - 1.9 dB trim). */
    measure_sine(1600.0, &wf, &tw);
    CHECK(wf > -7.0 && wf < -5.0, "1600 Hz woofer at -6 dB");
    CHECK(tw > -9.0 && tw < -7.0, "1600 Hz tweeter at -8 dB");

    /* High frequency (5000 Hz): tweeter passes cleanly (-2 dB trim), woofer blocked >38 dB. */
    measure_sine(5000.0, &wf, &tw);
    CHECK(wf < -38.0, "5000 Hz woofer rolloff > 38 dB");
    CHECK(tw > -2.5 && tw < -1.5, "5000 Hz tweeter passband");
}

static void test_stereo_isolation(void)
{
    enum { N = 256 };
    int32_t stereo[N * 2];
    int32_t amps[N * 6];
    struct ntasi_mca_crossover_state st;
    int left_nonzero = 0;
    size_t f;

    ntasi_mca_crossover_reset(&st);
    for (f = 0; f < N; f++) {
        double s = 0.5 * 2147483648.0 * sin(2.0 * M_PI * 1000.0 * (double)f / 48000.0);
        stereo[f * 2u] = (int32_t)s & (int32_t)0xFFFFFF00u;
        stereo[f * 2u + 1u] = 0;
    }

    CHECK(ntasi_mca_crossover_map_stereo_to_amps(&st, stereo, N, amps, N * 6u) ==
              NTASI_MCA_RENDER_OK,
          "left-only map succeeds");

    for (f = 0; f < N; f++) {
        if (amps[f * 6u + 0u] != 0 || amps[f * 6u + 2u] != 0) {
            left_nonzero = 1;
        }
        CHECK(amps[f * 6u + 1u] == 0, "left-only -> RW1 exact zero");
        CHECK(amps[f * 6u + 3u] == 0, "left-only -> RT exact zero");
        CHECK(amps[f * 6u + 5u] == 0, "left-only -> RW2 exact zero");
    }
    CHECK(left_nonzero, "left-only drives left slots");
}

static void test_full_scale_square_stability(void)
{
    enum { N = 2048 };
    int32_t stereo[N * 2];
    int32_t amps[N * 6];
    struct ntasi_mca_crossover_state st;
    size_t f;

    ntasi_mca_crossover_reset(&st);
    for (f = 0; f < N; f++) {
        int32_t v = ((f / 16u) & 1u) ? (int32_t)0x7FFFFF00 : (int32_t)0x80000000;
        stereo[f * 2u] = v;
        stereo[f * 2u + 1u] = v;
    }

    CHECK(ntasi_mca_crossover_map_stereo_to_amps(&st, stereo, N, amps, N * 6u) ==
              NTASI_MCA_RENDER_OK,
          "full-scale square succeeds");

    for (f = 0; f < N; f++) {
        /* Peak ceiling enforced and low 8 bits remain zero. */
        CHECK(amps[f * 6u + 0u] <= 1825361100 && amps[f * 6u + 0u] >= -1825361100,
              "woofer within peak ceiling");
        CHECK(amps[f * 6u + 2u] <= 1717986918 && amps[f * 6u + 2u] >= -1717986918,
              "tweeter within peak ceiling");
        CHECK(((uint32_t)amps[f * 6u + 0u] & 0xFFu) == 0u, "woofer canonical 24-in-32");
        CHECK(((uint32_t)amps[f * 6u + 2u] & 0xFFu) == 0u, "tweeter canonical 24-in-32");
    }
}

static void test_argument_validation(void)
{
    struct ntasi_mca_crossover_state st;
    int32_t in[4] = { 0 };
    int32_t out[12] = { 0 };

    CHECK(ntasi_mca_crossover_map_stereo_to_amps(NULL, in, 2u, out, 12u) ==
              NTASI_MCA_RENDER_ERR_ARGUMENT,
          "NULL state rejected");
    CHECK(ntasi_mca_crossover_map_stereo_to_amps(&st, NULL, 2u, out, 12u) ==
              NTASI_MCA_RENDER_ERR_ARGUMENT,
          "NULL in rejected");
    CHECK(ntasi_mca_crossover_map_stereo_to_amps(&st, in, 2u, NULL, 12u) ==
              NTASI_MCA_RENDER_ERR_ARGUMENT,
          "NULL out rejected");
    CHECK(ntasi_mca_crossover_map_stereo_to_amps(&st, in, 2u, out, 11u) ==
              NTASI_MCA_RENDER_ERR_CAPACITY,
          "short capacity rejected");
}

int main(void)
{
    test_frequency_protection();
    test_stereo_isolation();
    test_full_scale_square_stability();
    test_argument_validation();

    if (failures != 0) {
        fprintf(stderr, "AppleMcaCrossoverCoreTests: %d failure(s)\n", failures);
        return 1;
    }
    printf("AppleMcaCrossoverCoreTests: PASS\n");
    return 0;
}
