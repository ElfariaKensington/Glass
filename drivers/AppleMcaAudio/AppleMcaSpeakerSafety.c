/* SPDX-License-Identifier: MIT */
/*
 * Driver-side wiring for the voice-coil thermal protection.
 *
 * Read AppleMcaSpeakerSafety.h for the contract and AppleSpeakerSafetyCore.h
 * for the model.  This file deliberately contains no policy: it moves evidence
 * into the core and the core's verdict out to the hardware.
 */

#include "AppleMcaSpeakerSafety.h"

/*
 * The watchdog timer carries a back-pointer to the adapter in its own context.
 * The device context type is private to AppleMcaAudio.c, and reaching into it
 * from here would couple the safety module to that file's layout for no
 * benefit.
 */
typedef struct _NTASI_MCA_SAFETY_TIMER_CONTEXT {
    PNTASI_MCA_ADAPTER Adapter;
} NTASI_MCA_SAFETY_TIMER_CONTEXT, *PNTASI_MCA_SAFETY_TIMER_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(NTASI_MCA_SAFETY_TIMER_CONTEXT,
                                   AppleMcaSafetyTimerContext)

/*
 * Locking.  Every entry point takes Adapter->HwLock, because they all end up
 * doing I2C on the same two buses and the supervisor state must not be updated
 * from two places at once.  WdfSpinLock runs at DISPATCH_LEVEL, which is why
 * the model is fixed point (see AppleSpeakerSafetyCore.h).
 */

static PVOID AppleMcaSafetyBusFor(PNTASI_MCA_ADAPTER Adapter, UCHAR BusIndex)
{
    switch (BusIndex) {
    case 1: return Adapter->Mapped[NTASI_MCA_RES_I2C1];
    case 3: return Adapter->Mapped[NTASI_MCA_RES_I2C3];
    default: return NULL;
    }
}

/*
 * Monotonic 100 ns timebase for the lease.
 *
 * Interrupt time is used rather than system time because it cannot jump: a
 * clock adjustment must not be able to make a stale sense block look fresh.
 *
 * Its granularity is the clock tick (order 15 ms), not 100 ns, and that is
 * fine here.  The worst case it buys is noticing an expired lease about one
 * tick late, on top of the 250 ms lease and the 50 ms poll interval.  During
 * that whole window the amplifiers are sitting at the last DVC the thermal
 * model asked for -- which is a modelled, already-attenuated value, not full
 * scale -- so arriving 15 ms late at a decision that only ever makes them
 * quieter is not a hazard.  Do not "improve" this into a performance-counter
 * conversion without a reason; a timebase that needs arithmetic to be correct
 * is a worse foundation for a safety latch than one that does not.
 */
ULONG64 AppleMcaSafetyNow(VOID)
{
    return (ULONG64)KeQueryInterruptTime();
}

/*
 * Program one amplifier's DVC.  Goes through ntasi_tas2764_audit_script() like
 * every other write in this driver, so a value that would violate the -20 dB
 * floor is refused on the wire even though the supervisor cannot produce one.
 */
static NTSTATUS AppleMcaSafetyWriteDvc(PNTASI_MCA_ADAPTER Adapter, unsigned int Index,
                                       UCHAR Dvc)
{
    const struct ntasi_tas2764_amp_desc *amp;
    struct ntasi_tas2764_write script[2];
    PVOID bus;
    UCHAR payload[2];
    NTSTATUS status;

    if (Index >= NTASI_TAS2764_J414S_AMP_COUNT) {
        return STATUS_INVALID_PARAMETER;
    }
    amp = &ntasi_tas2764_j414s_amps[Index];
    bus = AppleMcaSafetyBusFor(Adapter, amp->bus_index);
    if (bus == NULL) {
        return STATUS_DEVICE_NOT_READY;
    }

    script[0].page = 0;
    script[0].reg = NTASI_TAS2764_PAGE_SELECT_REG;
    script[0].value = 0;
    script[1].page = 0;
    script[1].reg = NTASI_TAS2764_REG_DVC;
    script[1].value = ntasi_tas2764_clamp_dvc(Dvc);

    if (ntasi_tas2764_audit_script(script, 2) != NTASI_TAS2764_OK) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    payload[0] = NTASI_TAS2764_PAGE_SELECT_REG;
    payload[1] = 0;
    status = AppleMcaI2cWrite(bus, amp->i2c_addr, payload, 2);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    payload[0] = NTASI_TAS2764_REG_DVC;
    payload[1] = script[1].value;
    return AppleMcaI2cWrite(bus, amp->i2c_addr, payload, 2);
}

/* Locked: caller holds HwLock. */
static VOID AppleMcaSafetyApplyLocked(PNTASI_MCA_ADAPTER Adapter)
{
    unsigned int i;

    if (!Adapter->HardwareReady) {
        Adapter->Telemetry.RenderPermitted = FALSE;
        return;
    }

    for (i = 0; i < NTASI_SPKSAFE_SPEAKER_COUNT; i++) {
        UCHAR want = ntasi_spksafe_supervisor_dvc(&Adapter->Safety, i);

        if (((Adapter->Telemetry.AmpProbeMask >> i) & 1u) == 0u) {
            continue;
        }
        if (want == Adapter->SafetyProgrammedDvc[i]) {
            continue;
        }
        if (NT_SUCCESS(AppleMcaSafetyWriteDvc(Adapter, i, want))) {
            Adapter->SafetyProgrammedDvc[i] = want;
            Adapter->Telemetry.AmpDvcReadback[i] = want;
        } else {
            /*
             * We could not make the amplifier quieter.  That is the one failure
             * this driver cannot shrug off, so drop the shared shutdown line
             * and take the whole array down.
             */
            Adapter->SafetyProgrammedDvc[i] = 0xFF;
            ntasi_spksafe_supervisor_trip(&Adapter->Safety,
                                          NTASI_SPKSAFE_TRIP_INTERNAL, i);
            (VOID)AppleMcaGpioSetOutput(Adapter, NTASI_MCA_GPIO_SPEAKER_SDZ, FALSE);
        }
    }
    Adapter->Telemetry.RenderPermitted =
        (BOOLEAN)(Adapter->RenderPermitted &&
                  ntasi_spksafe_render_permitted(&Adapter->Safety,
                                                 AppleMcaSafetyNow()));
}

VOID AppleMcaSafetyPollAmps(PNTASI_MCA_ADAPTER Adapter)
{
    unsigned int i;

    for (i = 0; i < NTASI_TAS2764_J414S_AMP_COUNT; i++) {
        const struct ntasi_tas2764_amp_desc *amp = &ntasi_tas2764_j414s_amps[i];
        PVOID bus = AppleMcaSafetyBusFor(Adapter, amp->bus_index);
        UCHAR latched = 0;
        UCHAR temp = 0;

        if (bus == NULL) {
            continue;
        }
        if (((Adapter->Telemetry.AmpProbeMask >> i) & 1u) == 0u) {
            continue;
        }
        if (NT_SUCCESS(AppleMcaI2cReadReg(bus, amp->i2c_addr,
                                          NTASI_TAS2764_REG_INT_LTCH0, &latched))) {
            Adapter->Telemetry.AmpLatchedFault[i] = latched;
            ntasi_spksafe_supervisor_on_amp_fault(&Adapter->Safety, i, latched);
        }
        if (NT_SUCCESS(AppleMcaI2cReadReg(bus, amp->i2c_addr,
                                          NTASI_TAS2764_REG_TEMP, &temp))) {
            Adapter->Telemetry.AmpTemp[i] = temp;
            ntasi_spksafe_supervisor_on_die_temp(&Adapter->Safety, i, temp);
        }
    }
}

static VOID AppleMcaSafetyTimerFunc(WDFTIMER Timer)
{
    PNTASI_MCA_SAFETY_TIMER_CONTEXT tc = AppleMcaSafetyTimerContext(Timer);
    PNTASI_MCA_ADAPTER adapter = (tc != NULL) ? tc->Adapter : NULL;
    BOOLEAN was_tripped;

    if (adapter == NULL) {
        return;
    }

    WdfSpinLockAcquire(adapter->HwLock);
    if (!adapter->HardwareReady) {
        WdfSpinLockRelease(adapter->HwLock);
        return;
    }
    was_tripped = adapter->Safety.tripped;

    AppleMcaSafetyPollAmps(adapter);
    (VOID)ntasi_spksafe_supervisor_tick(&adapter->Safety, AppleMcaSafetyNow());
    AppleMcaSafetyApplyLocked(adapter);

    if (adapter->Safety.tripped && !was_tripped) {
        /*
         * First transition into the tripped state.  Everything is already
         * clamped by AppleMcaSafetyApplyLocked(); take the shutdown line down
         * as well so the outcome does not depend on I2C having worked.
         */
        (VOID)AppleMcaGpioSetOutput(adapter, NTASI_MCA_GPIO_SPEAKER_SDZ, FALSE);
        adapter->RenderPermitted = FALSE;
        adapter->Telemetry.RenderPermitted = FALSE;
    }
    WdfSpinLockRelease(adapter->HwLock);
}

NTSTATUS AppleMcaSafetyStart(PNTASI_MCA_ADAPTER Adapter)
{
    WDF_TIMER_CONFIG config;
    WDF_OBJECT_ATTRIBUTES attributes;
    PNTASI_MCA_SAFETY_TIMER_CONTEXT tc;
    NTSTATUS status;
    unsigned int i;

    WdfSpinLockAcquire(Adapter->HwLock);
    /*
     * assume_hot == TRUE, always.  See AppleSpeakerSafetyCore.h: Windows
     * cannot prove the speakers are cold, and a Windows boot can follow a
     * macOS session that was playing loudly.
     */
    ntasi_spksafe_supervisor_init(&Adapter->Safety, &ntasi_spksafe_j414s_globals,
                                  ntasi_spksafe_j414s_speakers,
                                  NTASI_SPKSAFE_OUTPUT_AUTHORISED
                                      ? NTASI_TAS2764_DVC_FLOOR
                                      : NTASI_TAS2764_DVC_LOCKED,
                                  TRUE,
                                  AppleMcaSafetyNow());
    for (i = 0; i < NTASI_SPKSAFE_SPEAKER_COUNT; i++) {
        Adapter->SafetyProgrammedDvc[i] = 0xFF; /* unknown: force a write */
    }
    Adapter->Telemetry.RenderPermitted = FALSE;
    WdfSpinLockRelease(Adapter->HwLock);

    if (Adapter->SafetyTimer != NULL) {
        (VOID)WdfTimerStart(Adapter->SafetyTimer,
                            WDF_REL_TIMEOUT_IN_MS(NTASI_MCA_SAFETY_TIMER_MS));
        return STATUS_SUCCESS;
    }

    WDF_TIMER_CONFIG_INIT_PERIODIC(&config, AppleMcaSafetyTimerFunc,
                                   NTASI_MCA_SAFETY_TIMER_MS);
    config.AutomaticSerialization = FALSE;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes,
                                            NTASI_MCA_SAFETY_TIMER_CONTEXT);
    attributes.ParentObject = Adapter->Device;

    status = WdfTimerCreate(&config, &attributes, &Adapter->SafetyTimer);
    if (!NT_SUCCESS(status)) {
        /* No watchdog means no protection means no sound, ever. */
        Adapter->SafetyTimer = NULL;
        AppleMcaSafetyPanic(Adapter, NTASI_SPKSAFE_TRIP_INTERNAL);
        return status;
    }
    tc = AppleMcaSafetyTimerContext(Adapter->SafetyTimer);
    if (tc == NULL) {
        Adapter->SafetyTimer = NULL;
        AppleMcaSafetyPanic(Adapter, NTASI_SPKSAFE_TRIP_INTERNAL);
        return STATUS_UNSUCCESSFUL;
    }
    tc->Adapter = Adapter;

    (VOID)WdfTimerStart(Adapter->SafetyTimer,
                        WDF_REL_TIMEOUT_IN_MS(NTASI_MCA_SAFETY_TIMER_MS));
    return STATUS_SUCCESS;
}

VOID AppleMcaSafetyStop(PNTASI_MCA_ADAPTER Adapter)
{
    if (Adapter->SafetyTimer != NULL) {
        (VOID)WdfTimerStop(Adapter->SafetyTimer, TRUE);
    }
    AppleMcaSafetyPanic(Adapter, NTASI_SPKSAFE_TRIP_EXPLICIT);
}

VOID AppleMcaSafetySubmitSenseBlock(PNTASI_MCA_ADAPTER Adapter,
                                    const SHORT *Frames, ULONG FrameCount,
                                    ULONG SampleRate)
{
    WdfSpinLockAcquire(Adapter->HwLock);
    (VOID)ntasi_spksafe_supervisor_on_sense_block(&Adapter->Safety,
                                                  AppleMcaSafetyNow(),
                                                  (const int16_t *)Frames,
                                                  (size_t)FrameCount, SampleRate);
    AppleMcaSafetyApplyLocked(Adapter);
    WdfSpinLockRelease(Adapter->HwLock);
}

BOOLEAN AppleMcaSafetyArm(PNTASI_MCA_ADAPTER Adapter)
{
    BOOLEAN ok;

    WdfSpinLockAcquire(Adapter->HwLock);
    ok = (BOOLEAN)ntasi_spksafe_supervisor_arm(&Adapter->Safety, AppleMcaSafetyNow());
    AppleMcaSafetyApplyLocked(Adapter);
    WdfSpinLockRelease(Adapter->HwLock);
    return ok;
}

VOID AppleMcaSafetySetOutputActive(PNTASI_MCA_ADAPTER Adapter, BOOLEAN Active)
{
    WdfSpinLockAcquire(Adapter->HwLock);
    ntasi_spksafe_supervisor_set_output_active(&Adapter->Safety, (bool)Active,
                                               AppleMcaSafetyNow());
    AppleMcaSafetyApplyLocked(Adapter);
    WdfSpinLockRelease(Adapter->HwLock);
}

BOOLEAN AppleMcaSafetyRenderPermitted(PNTASI_MCA_ADAPTER Adapter)
{
    BOOLEAN ok;

    WdfSpinLockAcquire(Adapter->HwLock);
    /*
     * Three independent gates, all of which must be open:
     *   - Adapter->RenderPermitted: the ACPI _DSD opt-in AND the registry
     *     opt-in, neither of which this package satisfies;
     *   - the thermal supervisor;
     *   - the hardware actually being ready.
     */
    ok = (BOOLEAN)(Adapter->RenderPermitted && Adapter->HardwareReady &&
                   ntasi_spksafe_render_permitted(&Adapter->Safety,
                                                  AppleMcaSafetyNow()));
    WdfSpinLockRelease(Adapter->HwLock);
    return ok;
}

VOID AppleMcaSafetyPanic(PNTASI_MCA_ADAPTER Adapter, ULONG Reason)
{
    WdfSpinLockAcquire(Adapter->HwLock);
    ntasi_spksafe_supervisor_trip(&Adapter->Safety, Reason, ~0u);
    AppleMcaSafetyApplyLocked(Adapter);
    (VOID)AppleMcaGpioSetOutput(Adapter, NTASI_MCA_GPIO_SPEAKER_SDZ, FALSE);
    Adapter->RenderPermitted = FALSE;
    Adapter->Telemetry.RenderPermitted = FALSE;
    WdfSpinLockRelease(Adapter->HwLock);
}

VOID AppleMcaSafetyReport(PNTASI_MCA_ADAPTER Adapter, PNTASI_MCA_SAFETY_REPORT Out)
{
    unsigned int i;

    RtlZeroMemory(Out, sizeof(*Out));
    WdfSpinLockAcquire(Adapter->HwLock);
    Out->Verdict = (ULONG)ntasi_spksafe_supervisor_verdict(&Adapter->Safety);
    Out->TripMask = Adapter->Safety.trip_mask;
    Out->TripSpeaker = Adapter->Safety.trip_speaker;
    Out->Armed = (BOOLEAN)Adapter->Safety.armed;
    Out->Tripped = (BOOLEAN)Adapter->Safety.tripped;
    Out->OutputActive = (BOOLEAN)Adapter->Safety.output_active;
    Out->BlocksSeen = Adapter->Safety.blocks_seen;
    for (i = 0; i < NTASI_SPKSAFE_SPEAKER_COUNT; i++) {
        const struct ntasi_spksafe_speaker_state *s = &Adapter->Safety.speakers[i];

        Out->Dvc[i] = ntasi_spksafe_supervisor_dvc(&Adapter->Safety, i);
        Out->CoilMilliDegC[i] = (LONG)ntasi_fx_to_milli(s->t_coil);
        Out->MagnetMilliDegC[i] = (LONG)ntasi_fx_to_milli(s->t_magnet);
        Out->GainMilliDb[i] = (LONG)ntasi_fx_to_milli(s->gain_db);
        Out->PowerMilliW[i] = (LONG)ntasi_fx_to_milli(s->last_power_w);
    }
    WdfSpinLockRelease(Adapter->HwLock);
}
