/* SPDX-License-Identifier: MIT */
/*
 * AppleMcaAudio jack layer: the CS42L84 on i2c2, its reset line on pinctrl_nub
 * pin 8, headset detection, and the mono headset-microphone capture stream on
 * MCA cluster 2 receive unit B / ADMAC channel 11.
 *
 * Register content comes from AppleCs42l84Core, which is host-tested and whose
 * auditor refuses any write that would power or unmute the headphone output.
 * This file only sequences transfers and reads state back.
 *
 * ==========================================================================
 *                        TWO PIN CONTROLLERS, ONE PIN 8
 * ==========================================================================
 * The codec's reset line is pinctrl_NUB pin 8 -- a J414s-specific override; the
 * J314 used nub pin 4, and the speaker shutdown line is pinctrl_AP pin 57.
 * pinctrl_ap also has a pin 8, and driving it would toggle an unrelated signal
 * with no error anywhere.  Every GPIO call here names its block explicitly.
 *
 * ==========================================================================
 *                             NO INTERRUPT
 * ==========================================================================
 * The codec's interrupt is pinctrl_ap pin 59, level-low, which reaches the AIC
 * through a pinctrl group line (458..464) rather than a line of its own.  This
 * driver does not connect it: jack state is polled from the capture timer,
 * because the whole point of the polled design is that first light does not
 * depend on interrupt plumbing that does not exist yet.  Plug detection is
 * debounced in the codec (500 ms rise / 125 ms fall on tip), so polling at the
 * capture cadence loses nothing a human would notice.
 */

#include "AppleMcaAudio.h"

#define NTASI_MCA_JACK_I2C_RETRIES 3u

static PVOID AppleMcaJackBus(PNTASI_MCA_ADAPTER Adapter)
{
    return Adapter->Mapped[NTASI_MCA_RES_I2C2];
}

static ULONG AppleMcaJackResetPin(PNTASI_MCA_ADAPTER Adapter)
{
    if (Adapter->IsT6030)
        return NTASI_MCA_T6030_GPIO_NUB_JACK_RESET;
    return Adapter->J316s ? NTASI_MCA_J316S_GPIO_NUB_JACK_RESET :
                          NTASI_MCA_GPIO_NUB_JACK_RESET;
}

static NTSTATUS AppleMcaJackWriteScript(PNTASI_MCA_ADAPTER Adapter,
                                        const struct ntasi_cs42l84_write *writes,
                                        size_t count, BOOLEAN Headphones)
{
    PVOID bus = AppleMcaJackBus(Adapter);
    size_t i;

    if (bus == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    /*
     * Audit before a single byte goes on the wire.  The builders cannot emit a
     * forbidden write, so this is here to catch a future edit that bypasses
     * them -- the same posture AppleMcaAmp.c takes with the TAS2764 clamps.
     */
    if (Headphones && !AppleMcaHeadphoneRouteSafe(Adapter))
        return STATUS_ACCESS_DENIED;
    if ((Headphones ? ntasi_cs42l84_audit_headphone_script(writes, count) :
                      ntasi_cs42l84_audit_script(writes, count)) != NTASI_CS42L84_OK) {
        return STATUS_CONTENT_BLOCKED;
    }

    for (i = 0; i < count; i++) {
        UCHAR value = writes[i].value;
        NTSTATUS status;

        if (writes[i].mask != 0xFFu) {
            UCHAR current = 0;

            status = AppleMcaI2cReadReg16(bus, NTASI_CS42L84_I2C_ADDRESS,
                                          writes[i].reg, &current, 1u);
            if (!NT_SUCCESS(status)) {
                return status;
            }
            value = (UCHAR)((current & ~writes[i].mask) |
                            (writes[i].value & writes[i].mask));
        }

        status = AppleMcaI2cWriteReg16(bus, NTASI_CS42L84_I2C_ADDRESS, writes[i].reg,
                                       value);
        if (!NT_SUCCESS(status)) {
            return status;
        }
    }

    return STATUS_SUCCESS;
}

static NTSTATUS AppleMcaJackRunScript(PNTASI_MCA_ADAPTER Adapter,
                                      const struct ntasi_cs42l84_write *writes,
                                      size_t count)
{
    return AppleMcaJackWriteScript(Adapter, writes, count, FALSE);
}

static NTSTATUS AppleMcaJackWaitPll(PVOID Bus)
{
    ULONG waited;

    for (waited = 0; waited <= NTASI_CS42L84_PLL_LOCK_TIMEOUT_US;
         waited += NTASI_CS42L84_PLL_LOCK_POLL_US) {
        UCHAR lock = 0;

        if (NT_SUCCESS(AppleMcaI2cReadReg16(Bus, NTASI_CS42L84_I2C_ADDRESS,
                                            NTASI_CS42L84_REG_PLL_LOCK_STATUS,
                                            &lock, 1u)) &&
            (lock & NTASI_CS42L84_PLL_LOCK_LOCKED) != 0)
            return STATUS_SUCCESS;
        KeStallExecutionProcessor(NTASI_CS42L84_PLL_LOCK_POLL_US);
    }
    return STATUS_IO_TIMEOUT;
}

static NTSTATUS AppleMcaJackReadDeviceId(PNTASI_MCA_ADAPTER Adapter, ULONG *OutId)
{
    PVOID bus = AppleMcaJackBus(Adapter);
    UCHAR bytes[3] = { 0, 0, 0 };
    NTSTATUS status = STATUS_DEVICE_DOES_NOT_EXIST;
    ULONG attempt;

    if (bus == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    for (attempt = 0; attempt < NTASI_MCA_JACK_I2C_RETRIES; attempt++) {
        ULONG i;

        /* CS42L84 uses individually addressed register reads. */
        for (i = 0; i < RTL_NUMBER_OF(bytes); i++) {
            status = AppleMcaI2cReadReg16(bus, NTASI_CS42L84_I2C_ADDRESS,
                                          (USHORT)(NTASI_CS42L84_REG_DEVID + i),
                                          &bytes[i], 1u);
            if (!NT_SUCCESS(status))
                break;
        }
        if (NT_SUCCESS(status)) {
            break;
        }
        KeStallExecutionProcessor(1000);
    }
    if (!NT_SUCCESS(status)) {
        return status;
    }

    *OutId = ntasi_cs42l84_decode_devid(bytes);
    return STATUS_SUCCESS;
}

/* ------------------------------------------------------------ detection -- */

static VOID AppleMcaJackDetectHeadset(PNTASI_MCA_ADAPTER Adapter)
{
    struct ntasi_cs42l84_write script[NTASI_CS42L84_MAX_SCRIPT];
    PVOID bus = AppleMcaJackBus(Adapter);
    size_t count = 0;
    UCHAR status_reg = 0;
    UCHAR plug = 0;
    bool drop_bias = false;
    enum ntasi_cs42l84_hs_type type;

    if (bus == NULL) {
        return;
    }

    if (ntasi_cs42l84_build_hs_detect_phase1(script, RTL_NUMBER_OF(script), &count) !=
        NTASI_CS42L84_OK) {
        return;
    }
    if (!NT_SUCCESS(AppleMcaJackRunScript(Adapter, script, count))) {
        return;
    }
    {
        LARGE_INTEGER delay;
        delay.QuadPart = -10ll * NTASI_CS42L84_HS_DETECT_SETTLE_US;
        (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }

    if (ntasi_cs42l84_build_hs_detect_phase2(script, RTL_NUMBER_OF(script), &count) !=
        NTASI_CS42L84_OK) {
        return;
    }
    if (!NT_SUCCESS(AppleMcaJackRunScript(Adapter, script, count))) {
        return;
    }
    {
        LARGE_INTEGER delay;
        delay.QuadPart = -10ll * NTASI_CS42L84_HS_DETECT_SETTLE_US;
        (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);
    }

    if (!NT_SUCCESS(AppleMcaI2cReadReg16(bus, NTASI_CS42L84_I2C_ADDRESS,
                                         NTASI_CS42L84_REG_HS_DET_STATUS2,
                                         &status_reg, 1u))) {
        return;
    }

    type = ntasi_cs42l84_hs_type_from_status(status_reg, &drop_bias);

    /*
     * Re-read the tip state.  Everything above took 100 ms, and the tip's own
     * debounce means a plug that was pulled out during the dance shows up here
     * -- which invalidates the whole answer rather than merely delaying it.
     */
    if (NT_SUCCESS(AppleMcaI2cReadReg16(bus, NTASI_CS42L84_I2C_ADDRESS,
                                        NTASI_CS42L84_REG_TSRS_PLUG_STATUS, &plug,
                                        1u))) {
        if (ntasi_cs42l84_tip_state(plug) != NTASI_CS42L84_PLUG) {
            Adapter->JackTipState = ntasi_cs42l84_tip_state(plug);
            Adapter->JackHeadsetType = NTASI_CS42L84_HS_NONE;
            Adapter->Telemetry.JackHeadsetType = NTASI_CS42L84_HS_NONE;
            if (ntasi_cs42l84_build_hs_revert(script, RTL_NUMBER_OF(script), &count) ==
                NTASI_CS42L84_OK) {
                (VOID)AppleMcaJackRunScript(Adapter, script, count);
            }
            return;
        }
    }

    if (drop_bias) {
        /* Open or shorted: nothing is drawing the bias, so stop supplying it. */
        struct ntasi_cs42l84_write off;

        off.reg = NTASI_CS42L84_REG_MISC_DET_CTL;
        off.mask = NTASI_CS42L84_MISC_DET_CTL_HSBIAS_CTL_MASK;
        off.value = (UCHAR)(NTASI_CS42L84_HSBIAS_0V0
                            << NTASI_CS42L84_MISC_DET_CTL_HSBIAS_CTL_SHIFT);
        (VOID)AppleMcaJackRunScript(Adapter, &off, 1u);
    }

    Adapter->JackHeadsetType = (UCHAR)type;
    Adapter->Telemetry.JackHeadsetType = (UCHAR)type;

    /* A tip plug has been seen, so ring-sense transitions are now meaningful. */
    {
        struct ntasi_cs42l84_write unmask;

        unmask.reg = NTASI_CS42L84_REG_TSRS_PLUG_INT_MASK;
        unmask.mask = NTASI_CS42L84_TSRS_PLUG_VAL_MASK;
        unmask.value = ntasi_cs42l84_int_mask_value(false);
        (VOID)AppleMcaJackRunScript(Adapter, &unmask, 1u);
    }
}

static VOID AppleMcaJackHandleUnplug(PNTASI_MCA_ADAPTER Adapter)
{
    struct ntasi_cs42l84_write script[NTASI_CS42L84_MAX_SCRIPT];
    size_t count = 0;

    Adapter->JackHeadsetType = NTASI_CS42L84_HS_NONE;
    Adapter->JackRingState = NTASI_CS42L84_UNPLUG;
    Adapter->Telemetry.JackHeadsetType = NTASI_CS42L84_HS_NONE;

    if (ntasi_cs42l84_build_hs_revert(script, RTL_NUMBER_OF(script), &count) ==
        NTASI_CS42L84_OK) {
        (VOID)AppleMcaJackRunScript(Adapter, script, count);
    }

    {
        struct ntasi_cs42l84_write mask;

        mask.reg = NTASI_CS42L84_REG_TSRS_PLUG_INT_MASK;
        mask.mask = NTASI_CS42L84_TSRS_PLUG_VAL_MASK;
        mask.value = ntasi_cs42l84_int_mask_value(true);
        (VOID)AppleMcaJackRunScript(Adapter, &mask, 1u);
    }
}

VOID AppleMcaJackPoll(PNTASI_MCA_ADAPTER Adapter)
{
    PVOID bus = AppleMcaJackBus(Adapter);
    UCHAR plug = 0;
    UCHAR tip;
    UCHAR ring;

    if (!Adapter->JackReady || bus == NULL) {
        return;
    }

    if (!NT_SUCCESS(AppleMcaI2cReadReg16(bus, NTASI_CS42L84_I2C_ADDRESS,
                                         NTASI_CS42L84_REG_TSRS_PLUG_STATUS, &plug,
                                         1u))) {
        if (Adapter->HeadphonePrepared) {
            Adapter->JackTipState = NTASI_CS42L84_UNPLUG;
            Adapter->JackHeadsetType = NTASI_CS42L84_HS_NONE;
            (VOID)AppleMcaJackUpdateHeadphoneMute(Adapter);
        }
        return;
    }
    Adapter->Telemetry.JackPlugStatus = plug;

    tip = ntasi_cs42l84_tip_state(plug);
    ring = ntasi_cs42l84_ring_state(plug);

    if (tip != Adapter->JackTipState) {
        Adapter->JackTipState = tip;
        if (tip == NTASI_CS42L84_PLUG) {
            AppleMcaJackDetectHeadset(Adapter);
        } else if (tip == NTASI_CS42L84_UNPLUG) {
            AppleMcaJackHandleUnplug(Adapter);
        }
        if (Adapter->HeadphonePrepared)
            (VOID)AppleMcaJackUpdateHeadphoneMute(Adapter);
        return;
    }

    /* Tip unchanged: a ring transition on an already-inserted plug means the
     * plug finished seating, so the headset type is worth re-deriving. */
    if (ring != Adapter->JackRingState) {
        Adapter->JackRingState = ring;
        if (ring == NTASI_CS42L84_PLUG && tip == NTASI_CS42L84_PLUG) {
            AppleMcaJackDetectHeadset(Adapter);
        }
    }
    if (Adapter->HeadphonePrepared)
        (VOID)AppleMcaJackUpdateHeadphoneMute(Adapter);
}

/* ------------------------------------------------------------ bring-up --- */

NTSTATUS AppleMcaJackStart(PNTASI_MCA_ADAPTER Adapter)
{
    struct ntasi_cs42l84_write script[NTASI_CS42L84_MAX_SCRIPT];
    PVOID bus;
    size_t count = 0;
    ULONG devid = 0;
    UCHAR revision = 0;
    UCHAR plug = 0;
    NTSTATUS status;

    if (!Adapter->CaptureResourcesPresent) {
        Adapter->Telemetry.JackStatus = STATUS_DEVICE_CONFIGURATION_ERROR;
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    /* i2c2 has its own power domain, and it is not in the parent chain the
     * speaker path raises. */
    status = AppleMcaPmgrRaise(
        Adapter, Adapter->J316s ? NTASI_MCA_J316S_PS_I2C2 :
                 Adapter->IsT6030 ? NTASI_MCA_T6030_PS_I2C2 : NTASI_MCA_PS_I2C2);
    if (!NT_SUCCESS(status)) {
        Adapter->Telemetry.JackStatus = status;
        return status;
    }

    bus = AppleMcaJackBus(Adapter);
    if (bus == NULL) {
        Adapter->Telemetry.JackStatus = STATUS_DEVICE_NOT_READY;
        return STATUS_DEVICE_NOT_READY;
    }
    if (Adapter->J316s)
        AppleMcaI2cInitializeJack(bus);

    /*
     * Release reset.  The line is active-low in the sense that the driver holds
     * it at 0 to keep the part in reset; the Linux driver drives it to 1 and
     * then waits CS42L84_BOOT_TIME_US before the first transfer.
     */
    status = AppleMcaGpioSetOutputOn(Adapter, NTASI_MCA_RES_GPIO_NUB,
                                     AppleMcaJackResetPin(Adapter), FALSE);
    if (!NT_SUCCESS(status)) {
        Adapter->Telemetry.JackStatus = status;
        return status;
    }
    KeStallExecutionProcessor(1000);
    status = AppleMcaGpioSetOutputOn(Adapter, NTASI_MCA_RES_GPIO_NUB,
                                     AppleMcaJackResetPin(Adapter), TRUE);
    if (!NT_SUCCESS(status)) {
        Adapter->Telemetry.JackStatus = status;
        return status;
    }
    KeStallExecutionProcessor(NTASI_CS42L84_BOOT_TIME_US);

    status = AppleMcaJackReadDeviceId(Adapter, &devid);
    Adapter->Telemetry.JackDeviceId = devid;
    if (!NT_SUCCESS(status)) {
        Adapter->Telemetry.JackStatus = status;
        return status;
    }
    if (devid != NTASI_CS42L84_CHIP_ID) {
        /* Something answered at 0x4b that is not a CS42L84.  Do not configure
         * it: the register map would mean something else entirely. */
        Adapter->Telemetry.JackStatus = STATUS_DEVICE_DOES_NOT_EXIST;
        return STATUS_DEVICE_DOES_NOT_EXIST;
    }

    (VOID)AppleMcaI2cReadReg16(bus, NTASI_CS42L84_I2C_ADDRESS, NTASI_CS42L84_REG_REVID,
                               &revision, 1u);
    Adapter->Telemetry.JackRevision = revision;

    if (ntasi_cs42l84_build_init_script(script, RTL_NUMBER_OF(script), &count) !=
        NTASI_CS42L84_OK) {
        Adapter->Telemetry.JackStatus = STATUS_INVALID_DEVICE_STATE;
        return STATUS_INVALID_DEVICE_STATE;
    }
    status = AppleMcaJackRunScript(Adapter, script, count);
    if (!NT_SUCCESS(status)) {
        Adapter->Telemetry.JackStatus = status;
        return status;
    }

    /* Latch the initial plug state so the first poll reports a transition only
     * if one really happened. */
    if (NT_SUCCESS(AppleMcaI2cReadReg16(bus, NTASI_CS42L84_I2C_ADDRESS,
                                        NTASI_CS42L84_REG_TSRS_PLUG_STATUS, &plug,
                                        1u))) {
        Adapter->JackTipState = ntasi_cs42l84_tip_state(plug);
        Adapter->JackRingState = ntasi_cs42l84_ring_state(plug);
        Adapter->Telemetry.JackPlugStatus = plug;
    }

    Adapter->JackReady = TRUE;
    Adapter->Telemetry.JackStatus = STATUS_SUCCESS;

    /* If something was already plugged in at boot, find out what it is. */
    if (Adapter->JackTipState == NTASI_CS42L84_PLUG) {
        AppleMcaJackDetectHeadset(Adapter);
    }

    return STATUS_SUCCESS;
}

static VOID AppleMcaJackStopCaptureLocked(PNTASI_MCA_ADAPTER Adapter);

VOID AppleMcaJackStop(PNTASI_MCA_ADAPTER Adapter)
{
    struct ntasi_cs42l84_write script[NTASI_CS42L84_MAX_SCRIPT];
    size_t count = 0;

    WdfWaitLockAcquire(Adapter->JackLock, NULL);
    if (!Adapter->JackReady && !Adapter->J316s) {
        WdfWaitLockRelease(Adapter->JackLock);
        return;
    }

    AppleMcaJackStopCaptureLocked(Adapter);

    if (Adapter->JackReady) {
        if (ntasi_cs42l84_build_capture_stop(script, RTL_NUMBER_OF(script), &count) ==
            NTASI_CS42L84_OK)
            (VOID)AppleMcaJackRunScript(Adapter, script, count);
        if (ntasi_cs42l84_build_hs_revert(script, RTL_NUMBER_OF(script), &count) ==
            NTASI_CS42L84_OK)
            (VOID)AppleMcaJackRunScript(Adapter, script, count);
    }

    /* Hold the codec in reset again. */
    (VOID)AppleMcaGpioSetOutputOn(Adapter, NTASI_MCA_RES_GPIO_NUB,
                                  AppleMcaJackResetPin(Adapter), FALSE);

    if (Adapter->J316s && Adapter->JackClockEnabled) {
        AppleMcaClusterDisableClocks(Adapter, NTASI_MCA_J414S_JACK_CLUSTER);
        Adapter->JackClockEnabled = FALSE;
    }

    Adapter->JackReady = FALSE;
    Adapter->JackTipState = NTASI_CS42L84_UNPLUG;
    Adapter->JackRingState = NTASI_CS42L84_UNPLUG;
    Adapter->JackHeadsetType = NTASI_CS42L84_HS_NONE;
    Adapter->Telemetry.JackHeadsetType = NTASI_CS42L84_HS_NONE;
    WdfWaitLockRelease(Adapter->JackLock);
}

/* ------------------------------------------------------ the mic stream --- */

static NTSTATUS AppleMcaJackStartCaptureLocked(PNTASI_MCA_ADAPTER Adapter,
                                               ULONG SampleRate, ULONG SampleWidth)
{
    const struct ntasi_mca_capture_desc *desc =
        &ntasi_mca_j414s_capture[NTASI_MCA_CAPTURE_MIC];
    struct ntasi_cs42l84_capture_params params;
    struct ntasi_cs42l84_write script[NTASI_CS42L84_MAX_SCRIPT];
    PVOID bus = AppleMcaJackBus(Adapter);
    size_t count = 0;
    size_t split = 0;
    ULONG bclk;
    NTSTATUS status;

    if (!Adapter->JackReady || !Adapter->DartInstalled || bus == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }
    if (Adapter->Mic.Running) {
        return STATUS_SUCCESS;
    }
    if (Adapter->J316s && Adapter->Render.Configured)
        return STATUS_DEVICE_BUSY;

    bclk = SampleRate * desc->bclk_ratio;

    /* Cluster 2's clock tree, at the jack frontend's bclk ratio of 64. */
    status = AppleMcaClusterEnableClocks(Adapter, desc->cluster, desc->bclk_ratio,
                                         SampleRate);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (Adapter->J316s)
        Adapter->JackClockEnabled = TRUE;

    /*
     * Capture configures only the clocks. The separate render path owns
     * the port's transmit data enable.
     */
    {
        PVOID clusters = Adapter->Mapped[NTASI_MCA_RES_MCA_CLUSTERS];
        ULONG cl_off = ntasi_mca_cluster_offset(desc->cluster);
        uint32_t clock_sel = 0;

        if (clusters == NULL ||
            ntasi_mca_port_clock_sel(desc->cluster, &clock_sel) != NTASI_MCA_OK) {
            status = STATUS_INVALID_PARAMETER;
            goto fail_clocks;
        }
        AppleMcaWrite32(clusters, cl_off + NTASI_MCA_REG_PORT_CLOCK_SEL, clock_sel);
        AppleMcaModify32(clusters, cl_off + NTASI_MCA_REG_PORT_ENABLES,
                         NTASI_MCA_PORT_ENABLES_CLOCKS, NTASI_MCA_PORT_ENABLES_CLOCKS);
    }

    /*
     * The ring buffer and its DART mapping are allocated once and reused: a
     * start/stop cycle that re-mapped would leak IOVA out of a 32-MiB aperture
     * that has no reclamation path other than tearing the domain down.  Only
     * the sample rate can change between runs, and the buffer's size does not
     * depend on it.
     */
    if (!Adapter->Mic.Configured) {
        status = AppleMcaDmaSetupCapture(Adapter, &Adapter->Mic, desc,
                                         NTASI_MCA_MIC_PERIOD_FRAMES,
                                         NTASI_MCA_MIC_PERIODS, SampleRate);
        if (!NT_SUCCESS(status)) {
            goto fail_clocks;
        }
    } else {
        Adapter->Mic.SampleRate = SampleRate;
    }
    status = AppleMcaDmaConfigureHardware(Adapter, &Adapter->Mic);
    if (!NT_SUCCESS(status)) {
        goto fail_clocks;
    }

    /* The codec side.  Its bit clock is driven by MCA, so the codec is a
     * clock consumer and its PLL synthesises MCLK from that bit clock. */
    RtlZeroMemory(&params, sizeof(params));
    params.sample_rate = SampleRate;
    params.sample_width = SampleWidth;
    params.bclk = bclk;
    params.pga_gain = 12u;   /* 0 dB on the -12 dB .. +12 dB PGA scale */
    params.preamp_gain = 1u; /* +10 dB: a headset electret needs some help */
    params.hpf_enable = true;

    if (ntasi_cs42l84_build_capture_start(&params, script, RTL_NUMBER_OF(script),
                                          &count, &split) != NTASI_CS42L84_OK) {
        status = STATUS_NOT_SUPPORTED;
        goto fail_clocks;
    }

    status = AppleMcaJackRunScript(Adapter, script, split);
    if (!NT_SUCCESS(status)) {
        goto fail_codec;
    }

    status = AppleMcaJackWaitPll(bus);
    if (Adapter->J316s && !NT_SUCCESS(status)) {
        goto fail_codec;
    }

    status = AppleMcaJackRunScript(Adapter, script + split, count - split);
    if (!NT_SUCCESS(status)) {
        goto fail_codec;
    }
    KeStallExecutionProcessor(NTASI_CS42L84_CLOCK_SWITCH_DELAY_US);

    /*
     * The ring's Running flag and the hardware start are one transaction as far
     * as the capture timer is concerned: it drains under CaptureLock and must
     * not observe a half-started channel.  The lock is held across the SERDES
     * dance's ~150 us of stalls, which is acceptable for a one-shot stream
     * start and is the only way to make the transition atomic without a second
     * state variable that could itself go stale.
     */
    WdfSpinLockAcquire(Adapter->CaptureLock);
    status = AppleMcaDmaStartCapture(Adapter, &Adapter->Mic);
    WdfSpinLockRelease(Adapter->CaptureLock);
    if (!NT_SUCCESS(status)) {
        goto fail_codec;
    }

    Adapter->Telemetry.MicRunning = TRUE;
    return STATUS_SUCCESS;

fail_codec:
    if (ntasi_cs42l84_build_capture_stop(script, RTL_NUMBER_OF(script), &count) ==
        NTASI_CS42L84_OK) {
        NTSTATUS stopStatus = AppleMcaJackRunScript(Adapter, script, count);
        if (Adapter->J316s && !NT_SUCCESS(stopStatus)) {
            (VOID)AppleMcaGpioSetOutputOn(Adapter, NTASI_MCA_RES_GPIO_NUB,
                                          AppleMcaJackResetPin(Adapter), FALSE);
            Adapter->JackReady = FALSE;
        }
    }
fail_clocks:
    {
        PVOID clusters = Adapter->Mapped[NTASI_MCA_RES_MCA_CLUSTERS];

        if (clusters != NULL && desc->cluster < Adapter->ClusterCount) {
            ULONG cl_off = ntasi_mca_cluster_offset(desc->cluster);

            AppleMcaModify32(clusters, cl_off + NTASI_MCA_REG_PORT_ENABLES,
                             NTASI_MCA_PORT_ENABLES_CLOCKS, 0);
        }
        AppleMcaClusterDisableClocks(Adapter, desc->cluster);
        if (Adapter->J316s) {
            Adapter->JackClockEnabled = FALSE;
        }
    }
    return status;
}

NTSTATUS AppleMcaJackStartCapture(PNTASI_MCA_ADAPTER Adapter, ULONG SampleRate,
                                  ULONG SampleWidth)
{
    NTSTATUS status;

    WdfWaitLockAcquire(Adapter->JackLock, NULL);
    status = AppleMcaJackStartCaptureLocked(Adapter, SampleRate, SampleWidth);
    WdfWaitLockRelease(Adapter->JackLock);
    return status;
}

static VOID AppleMcaJackStopCaptureLocked(PNTASI_MCA_ADAPTER Adapter)
{
    const struct ntasi_mca_capture_desc *desc =
        &ntasi_mca_j414s_capture[NTASI_MCA_CAPTURE_MIC];
    struct ntasi_cs42l84_write script[NTASI_CS42L84_MAX_SCRIPT];
    PVOID clusters = Adapter->Mapped[NTASI_MCA_RES_MCA_CLUSTERS];
    size_t count = 0;

    if (!Adapter->Mic.Running) {
        return;
    }

    WdfSpinLockAcquire(Adapter->CaptureLock);
    AppleMcaDmaStopCapture(Adapter, &Adapter->Mic);
    WdfSpinLockRelease(Adapter->CaptureLock);

    if (ntasi_cs42l84_build_capture_stop(script, RTL_NUMBER_OF(script), &count) ==
        NTASI_CS42L84_OK) {
        (VOID)AppleMcaJackRunScript(Adapter, script, count);
    }

    /*
     * Disable the port clocks and cluster clock tree on capture stop so the
     * next stream start (AppleMcaClusterEnableClocks) never writes SYNCGEN
     * registers or reprograms NCO while SYNCGEN_STATUS.EN / MCLK_EN / ps_mca2
     * are still live.
     */
    if (clusters != NULL && desc->cluster < Adapter->ClusterCount) {
        ULONG cl_off = ntasi_mca_cluster_offset(desc->cluster);

        AppleMcaModify32(clusters, cl_off + NTASI_MCA_REG_PORT_ENABLES,
                         NTASI_MCA_PORT_ENABLES_CLOCKS, 0);
    }
    AppleMcaClusterDisableClocks(Adapter, desc->cluster);
    if (Adapter->J316s) {
        Adapter->JackClockEnabled = FALSE;
    }
    Adapter->Telemetry.MicRunning = FALSE;
}

VOID AppleMcaJackStopCapture(PNTASI_MCA_ADAPTER Adapter)
{
    WdfWaitLockAcquire(Adapter->JackLock, NULL);
    AppleMcaJackStopCaptureLocked(Adapter);
    WdfWaitLockRelease(Adapter->JackLock);
}

/* Caller holds JackLock; the codec serial port is shared with capture. */
NTSTATUS AppleMcaJackPrepareHeadphones(PNTASI_MCA_ADAPTER Adapter)
{
    struct ntasi_cs42l84_write script[NTASI_CS42L84_MAX_SCRIPT];
    size_t count = 0;
    size_t split = 0;
    NTSTATUS status;

    if (!AppleMcaHeadphoneRouteSafe(Adapter) || !Adapter->DartInstalled)
        return STATUS_DEVICE_NOT_READY;
    if (Adapter->Mic.Running)
        return STATUS_DEVICE_BUSY;
    if (ntasi_cs42l84_build_headphone_start(script, RTL_NUMBER_OF(script),
                                             &count, &split) != NTASI_CS42L84_OK)
        return STATUS_INVALID_DEVICE_STATE;

    Adapter->HeadphonePrepared = TRUE;
    status = AppleMcaJackWriteScript(Adapter, script, split, TRUE);
    if (NT_SUCCESS(status))
        status = AppleMcaJackWaitPll(AppleMcaJackBus(Adapter));
    if (NT_SUCCESS(status))
        status = AppleMcaJackWriteScript(Adapter, script + split, count - split, TRUE);
    if (NT_SUCCESS(status))
        KeStallExecutionProcessor(NTASI_CS42L84_CLOCK_SWITCH_DELAY_US);
    return status;
}

NTSTATUS AppleMcaJackUpdateHeadphoneMute(PNTASI_MCA_ADAPTER Adapter)
{
    struct ntasi_cs42l84_write write = {
        .reg = NTASI_CS42L84_REG_DAC_CTL1,
        .mask = NTASI_CS42L84_DAC_CTL1_UNMUTE,
        .value = 0u,
    };
    BOOLEAN unmute;
    NTSTATUS status;

    if (!Adapter->HeadphonePrepared)
        return STATUS_DEVICE_NOT_READY;
    WdfSpinLockAcquire(Adapter->CaptureLock);
    unmute = (BOOLEAN)(Adapter->Render.Running &&
                       Adapter->Telemetry.RenderPortConnected &&
                       Adapter->JackTipState == NTASI_CS42L84_PLUG &&
                       AppleMcaHeadphoneRouteSafe(Adapter));
    WdfSpinLockRelease(Adapter->CaptureLock);
    if (unmute == Adapter->HeadphoneUnmuted)
        return STATUS_SUCCESS;
    if (unmute)
        write.value = NTASI_CS42L84_DAC_CTL1_UNMUTE;
    status = AppleMcaJackWriteScript(Adapter, &write, 1, unmute);
    if (NT_SUCCESS(status)) {
        Adapter->HeadphoneUnmuted = unmute;
    } else {
        /* If the mute could not be confirmed, hold the codec in reset. */
        (VOID)AppleMcaGpioSetOutputOn(Adapter, NTASI_MCA_RES_GPIO_NUB,
                                      AppleMcaJackResetPin(Adapter), FALSE);
        Adapter->JackReady = FALSE;
    }
    return status;
}

VOID AppleMcaJackStopHeadphones(PNTASI_MCA_ADAPTER Adapter)
{
    struct ntasi_cs42l84_write script[NTASI_CS42L84_MAX_SCRIPT];
    size_t count = 0;
    NTSTATUS status = STATUS_INVALID_DEVICE_STATE;

    if (!Adapter->HeadphonePrepared)
        return;
    if (ntasi_cs42l84_build_headphone_stop(script, RTL_NUMBER_OF(script), &count) ==
        NTASI_CS42L84_OK)
        status = AppleMcaJackRunScript(Adapter, script, count);
    if (NT_SUCCESS(status) &&
        ntasi_cs42l84_build_capture_stop(script, RTL_NUMBER_OF(script), &count) ==
            NTASI_CS42L84_OK)
        status = AppleMcaJackRunScript(Adapter, script, count);
    if (!NT_SUCCESS(status)) {
        (VOID)AppleMcaGpioSetOutputOn(Adapter, NTASI_MCA_RES_GPIO_NUB,
                                      AppleMcaJackResetPin(Adapter), FALSE);
        Adapter->JackReady = FALSE;
    }
    Adapter->HeadphoneUnmuted = FALSE;
    Adapter->HeadphonePrepared = FALSE;
}

VOID AppleMcaJackDrainLocked(PNTASI_MCA_ADAPTER Adapter)
{
    PNTASI_MCA_CAPTURE cap = &Adapter->Mic;
    ULONG64 first = 0;
    ULONG periods;
    ULONG period_bytes;
    ULONG k;

    if (!cap->Running) {
        return;
    }

    periods = AppleMcaDmaDrain(Adapter, cap, &first);
    if (periods == 0u) {
        return;
    }

    period_bytes = cap->Ring.cfg.period_bytes;

    for (k = 0; k < periods; k++) {
        uint64_t offset = 0;

        if (ntasi_mca_ring_completed_offset(&cap->Ring, first, k, &offset) !=
            NTASI_MCA_DMA_OK) {
            ntasi_mca_ring_fault(&cap->Ring);
            break;
        }
        if (offset + period_bytes > cap->BufferLength) {
            ntasi_mca_ring_fault(&cap->Ring);
            break;
        }

        AppleMcaAcxDeliverLocked(Adapter, (PUCHAR)cap->BufferVa + offset,
                                 NTASI_MCA_MIC_PERIOD_FRAMES);
    }
}
