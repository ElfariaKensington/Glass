/* SPDX-License-Identifier: MIT */
/*
 * Boot-start Windows PEP (PoFxRegisterPlugin) for Apple Silicon CPU cluster
 * DVFS, live Task Manager frequency feedback, C1/C2 Deep WFI idle states,
 * and autonomous SMC thermal throttling.
 *
 * Detects the active Apple Silicon SoC at DriverEntry from Aura EL2's live ADT
 * and binds the matching declarative APPLE_CPUFREQ_SOC_PROFILE.
 */

#include <ntddk.h>
#include <pepfx.h>
#include <wdmsec.h>
#include <intrin.h>
#include <stdint.h>

#include "AppleAdtCore.h"
#include "AppleCpuFreqCore.h"
#include "AppleCpuFreqPepIoctl.h"
#include "../AppleSmcGpio/AppleSmcGpioIoctl.h"

#define IOCTL_GPIO_CONTROLLER_SPECIFIC_FUNCTION_RAW 0x480008u

/* Aura HV capability query & deep-retention idle HVC contract. */
#define HV_FB_SHADOW_CTL_MAGIC      0x4155524146424354ULL /* "AURAFBCT" */
#define HV_FB_SHADOW_CTL_QUERY_CAPS 3ULL
#define HV_AURA_CAP_VALID           (1ULL << 63)
#define HV_AURA_CAP_DEEP_WFI        (1ULL << 0)
#define HV_DEEP_WFI_MAGIC           0x4155524144574649ULL /* "AURADWFI" */
#define HV_DEEP_WFI_ENTER           1ULL

static const GUID kAppleSmcInterfaceGuid = {
    0x7f3ea6f2u, 0x96a4u, 0x4c0fu,
    { 0xb6u, 0xa8u, 0x2au, 0x8au, 0x55u, 0xe0u, 0xbeu, 0x26u }
};

#define APPLE_PEP_DPM_LOW_POWER_EPOCH 0x18u
typedef struct _APPLE_PEP_LOW_POWER_EPOCH {
    BOOLEAN LowPowerEpoch;
} APPLE_PEP_LOW_POWER_EPOCH;

typedef struct _APPLE_PEP_CPU {
    BOOLEAN Registered;
    ULONG Domain;
    POHANDLE KernelHandle;
    volatile LONG DesiredState;
    volatile LONG IsIdle;
} APPLE_PEP_CPU;

typedef struct _APPLE_PEP_DOMAIN {
    KSPIN_LOCK Lock;
    volatile PUCHAR Base;
    ULONG MinState;
    ULONG MaxState;
    volatile LONG ThermalMaxState;
    ULONG LastDesiredState;
    ULONG Members;
    volatile LONG CurrentState;
    volatile LONG Faulted;
    NTSTATUS LastStatus;
    volatile LONG64 Requests;
    volatile LONG64 Failures;
} APPLE_PEP_DOMAIN;

static APPLE_CPUFREQ_RESOLVED_PROFILE gResolvedProfile;
static const APPLE_CPUFREQ_SOC_PROFILE *gProfile = NULL;
static APPLE_PEP_CPU gCpus[APPLE_CPUFREQ_CORE_MAX_CPUS];
static APPLE_PEP_DOMAIN gDomains[APPLE_CPUFREQ_CORE_MAX_DOMAINS];
static volatile LONG gRegisteredProcessors = 0;
static volatile LONG64 gNotifications[64];
static volatile LONG64 gIdleExecutes = 0;
static volatile LONG64 gDeepIdleExecutes = 0;
/*
 * Platform idle state 0 is "every registered CPU idle at once". The CPU that completes it
 * (IDLE_EXECUTE with PlatformState 0) stores the generic-timer count in gPlatformIdleStart. The
 * first CPU to leave idle afterwards, whichever it is, ends the interval and adds it to
 * gPlatformIdleTicks, so the residency Windows reads is measured time, not an estimate.
 */
static volatile LONG64 gPlatformIdleStart = 0;
static volatile LONG64 gPlatformIdleTicks = 0;
static volatile LONG64 gPlatformIdleEntries = 0;
static BOOLEAN gDeepWfiSupported = FALSE;
static NTSTATUS gRegistrationStatus = STATUS_UNSUCCESSFUL;
static PEP_KERNEL_INFORMATION gKernelInfo;
static UNICODE_STRING gLinkName;

/* Thermal state written only by the single passive thermal monitor thread. */
static APPLE_CPUFREQ_THERMAL_STATE gThermal;
static volatile LONG gThermalLevel = 0;
static volatile LONG gDieDeciC = 0;
static volatile LONG gSkinDeciC = 0;
static volatile LONG gSmcPolls = 0;
static volatile LONG gSmcConnected = 0;
static volatile LONG gThermalThrottleEvents = 0;
static volatile LONG gLowPowerEpoch = 0;
static KEVENT gThermalWakeEvent;

static HANDLE gEntryTrace = NULL;

static ULONGLONG
QueryAuraHvCaps(VOID)
{
#if defined(_M_ARM64) && defined(__clang__)
    register ULONGLONG x0 __asm__("x0") = HV_FB_SHADOW_CTL_MAGIC;
    register ULONGLONG x1 __asm__("x1") = HV_FB_SHADOW_CTL_QUERY_CAPS;
    __asm__ __volatile__("hvc #0" : "+r"(x0) : "r"(x1) : "memory");
    return x0;
#else
    return 0ULL;
#endif
}

static ULONG64
ReadGenericTimerCount(VOID)
{
#if defined(_M_ARM64) && defined(__clang__)
    ULONG64 v;
    __asm__ __volatile__("isb\n\tmrs %0, cntvct_el0" : "=r"(v) : : "memory");
    return v;
#else
    return 0ULL;
#endif
}

static ULONG64
ReadGenericTimerFrequency(VOID)
{
#if defined(_M_ARM64) && defined(__clang__)
    ULONG64 v;
    __asm__ __volatile__("mrs %0, cntfrq_el0" : "=r"(v));
    return v;
#else
    return 0ULL;
#endif
}

/* Called by every CPU when it leaves idle: the first one ends a platform idle interval. */
static VOID
PlatformIdleLeave(VOID)
{
    LONG64 start;

    if (ReadNoFence64(&gPlatformIdleStart) == 0)
        return;
    start = InterlockedExchange64(&gPlatformIdleStart, 0);
    if (start != 0) {
        ULONG64 now = ReadGenericTimerCount();
        if (now > (ULONG64)start)
            InterlockedAdd64(&gPlatformIdleTicks, (LONG64)(now - (ULONG64)start));
    }
}

static VOID
ExecuteAuraDeepWfi(VOID)
{
#if defined(_M_ARM64) && defined(__clang__)
    register ULONGLONG x0 __asm__("x0") = HV_DEEP_WFI_MAGIC;
    register ULONGLONG x1 __asm__("x1") = HV_DEEP_WFI_ENTER;
    __asm__ __volatile__("dsb sy\n\thvc #0" : "+r"(x0) : "r"(x1) : "memory");
    (VOID)x0;
#else
    __asm__ volatile("dsb sy\n\twfi" ::: "memory");
#endif
}

static VOID
EntryTraceWrite(ULONG Phase, NTSTATUS Status)
{
    UNICODE_STRING name;

    if (gEntryTrace == NULL)
        return;
    RtlInitUnicodeString(&name, L"EntryPhase");
    (VOID)ZwSetValueKey(gEntryTrace, &name, 0, REG_DWORD, &Phase, sizeof(Phase));
    RtlInitUnicodeString(&name, L"EntryStatus");
    (VOID)ZwSetValueKey(gEntryTrace, &name, 0, REG_DWORD, &Status, sizeof(Status));
}

static NTSTATUS
EntryTraceDone(ULONG Phase, NTSTATUS Status)
{
    EntryTraceWrite(Phase, Status);
    if (gEntryTrace != NULL) {
        ZwClose(gEntryTrace);
        gEntryTrace = NULL;
    }
    return Status;
}

static const APPLE_CPUFREQ_SOC_PROFILE *
DetectSocProfileFromAdt(VOID)
{
    PHYSICAL_ADDRESS pa;
    const uint8_t *adt;
    uint32_t chipId;
    uint32_t fullSize;
    bool resolved;
#if defined(_M_ARM64)
    uint64_t mmfr0 = (uint64_t)_ReadStatusReg(ARM64_SYSREG(3, 0, 0, 7, 0));
    uint64_t adtPa = AppleAdtAuraEl2PaFromMmfr0(mmfr0);
#else
    uint64_t adtPa = APPLE_ADT_AURA_EL2_PA;
#endif

    pa.QuadPart = (LONGLONG)adtPa;
    adt = (const uint8_t *)MmMapIoSpaceEx(pa, APPLE_ADT_PROBE_BYTES, PAGE_READONLY);
    if (adt == NULL)
        return NULL;

    chipId = AppleAdtDetectChipId(adt, APPLE_ADT_PROBE_BYTES);
    MmUnmapIoSpace((PVOID)adt, APPLE_ADT_PROBE_BYTES);
    if (chipId == 0u)
        return NULL;

    fullSize = AppleAdtMapBytesForChip(chipId);
    adt = (const uint8_t *)MmMapIoSpaceEx(pa, fullSize, PAGE_READONLY);
    if (adt != NULL) {
        resolved = AppleCpuFreqResolveProfileFromAdt(chipId, adt, fullSize,
                                                     &gResolvedProfile);
        MmUnmapIoSpace((PVOID)adt, fullSize);
    } else {
        resolved = AppleCpuFreqResolveProfileFromAdt(chipId, NULL, 0u,
                                                     &gResolvedProfile);
    }

    if (!resolved)
        return NULL;
    return &gResolvedProfile.Profile;
}

static ULONGLONG
ReadClusterPState(const APPLE_PEP_DOMAIN *Domain)
{
    return READ_REGISTER_ULONG64(
        (volatile ULONG64 *)(Domain->Base + APPLE_CPUFREQ_PSTATE_OFFSET));
}

static ULONGLONG
ReadClusterStatus(const APPLE_PEP_DOMAIN *Domain)
{
    return READ_REGISTER_ULONG64(
        (volatile ULONG64 *)(Domain->Base + APPLE_CPUFREQ_STATUS_OFFSET));
}

static VOID
WriteClusterPState(const APPLE_PEP_DOMAIN *Domain, ULONGLONG Value)
{
    WRITE_REGISTER_ULONG64(
        (volatile ULONG64 *)(Domain->Base + APPLE_CPUFREQ_PSTATE_OFFSET), Value);
}

/* Bounded register transition with per-cluster fail-stop latch; caller holds Domain->Lock. */
static NTSTATUS
ApplyDomainPStateLocked(ULONG DomainIndex, ULONG DesiredState)
{
    APPLE_PEP_DOMAIN *d = &gDomains[DomainIndex];
    ULONG timeoutUs = AppleCpuFreqTransitionTimeoutUs(gProfile);
    ULONGLONG reg;
    ULONGLONG beforeReg;
    uint32_t curState = 0u;
    ULONG spin;
    ULONG steps;

    if (d->Base == NULL)
        return STATUS_DEVICE_NOT_READY;
    if (InterlockedCompareExchange(&d->Faulted, 0, 0) != 0)
        return STATUS_DEVICE_HARDWARE_ERROR;
    if (DesiredState < d->MinState || DesiredState > d->MaxState)
        return STATUS_INVALID_PARAMETER;

    reg = ReadClusterPState(d);
    for (spin = 0;
         (reg & APPLE_CPUFREQ_PSTATE_BUSY_BIT) != 0ULL && spin < timeoutUs;
         spin++) {
        KeStallExecutionProcessor(1);
        reg = ReadClusterPState(d);
    }
    if ((reg & APPLE_CPUFREQ_PSTATE_BUSY_BIT) != 0ULL) {
        InterlockedExchange(&d->Faulted, 1);
        return STATUS_IO_TIMEOUT;
    }

    beforeReg = reg;
    if (!AppleCpuFreqDecodePState(beforeReg, &curState) ||
        curState < 1u || curState >= APPLE_CPUFREQ_CORE_MAX_STATES) {
        InterlockedExchange(&d->Faulted, 1);
        return STATUS_IO_DEVICE_ERROR;
    }

    if (curState == DesiredState) {
        InterlockedExchange(&d->CurrentState, (LONG)DesiredState);
        return STATUS_SUCCESS;
    }

    for (steps = 0u; curState != DesiredState && steps < APPLE_CPUFREQ_CORE_MAX_STATES; steps++) {
        uint32_t nextState = 0u;
        uint64_t nextReg = 0ULL;

        if (!AppleCpuFreqPlanNextStep(gProfile, DomainIndex, curState,
                                      DesiredState, &nextState)) {
            return STATUS_INVALID_PARAMETER;
        }
        if (!AppleCpuFreqEncodePState(gProfile, DomainIndex, reg, nextState,
                                      &nextReg)) {
            return STATUS_INVALID_PARAMETER;
        }

        WriteClusterPState(d, nextReg);

        for (spin = 0; spin < timeoutUs; spin++) {
            reg = ReadClusterPState(d);
            if ((reg & APPLE_CPUFREQ_PSTATE_BUSY_BIT) == 0ULL)
                break;
            KeStallExecutionProcessor(1);
        }

        if (!AppleCpuFreqVerifyPStateReadback(gProfile, beforeReg, reg,
                                              nextState)) {
            InterlockedExchange(&d->Faulted, 1);
            return ((reg & APPLE_CPUFREQ_PSTATE_BUSY_BIT) != 0ULL)
                       ? STATUS_IO_TIMEOUT
                       : STATUS_IO_DEVICE_ERROR;
        }

        curState = nextState;
        InterlockedExchange(&d->CurrentState, (LONG)curState);
    }

    if (curState != DesiredState) {
        InterlockedExchange(&d->Faulted, 1);
        return STATUS_IO_DEVICE_ERROR;
    }
    return STATUS_SUCCESS;
}

static ULONG
ReadDomainCurrentState(ULONG DomainIndex)
{
    APPLE_PEP_DOMAIN *d = &gDomains[DomainIndex];
    uint32_t state = 0;

    if (d->Base != NULL) {
        if (gProfile->HasStatusCurPs) {
            if (AppleCpuFreqDecodeStatusCurPs(ReadClusterStatus(d), &state) &&
                state >= 1u && state <= d->MaxState) {
                if (state < d->MinState)
                    state = d->MinState;
                InterlockedExchange(&d->CurrentState, (LONG)state);
                return state;
            }
        }
        if (AppleCpuFreqDecodePState(ReadClusterPState(d), &state) &&
            state >= d->MinState && state <= d->MaxState) {
            InterlockedExchange(&d->CurrentState, (LONG)state);
            return state;
        }
    }
    return (ULONG)InterlockedCompareExchange(&d->CurrentState, 0, 0);
}

static BOOLEAN
PepDeviceNotify(ULONG Notification, PVOID Data)
{
    uint32_t uid = 0;
    uint32_t domain = 0;

    if (Data == NULL || gProfile == NULL)
        return FALSE;

    if (Notification == PEP_DPM_PREPARE_DEVICE) {
        PPEP_PREPARE_DEVICE p = (PPEP_PREPARE_DEVICE)Data;
        p->DeviceAccepted = AppleCpuFreqIdentifyAcpiProcessor(
            gProfile,
            (const uint16_t *)p->DeviceId->Buffer,
            p->DeviceId->Length / sizeof(WCHAR),
            &uid, &domain) ? TRUE : FALSE;
        return TRUE;
    }
    if (Notification == PEP_DPM_ABANDON_DEVICE) {
        PPEP_ABANDON_DEVICE p = (PPEP_ABANDON_DEVICE)Data;
        p->DeviceAccepted = AppleCpuFreqIdentifyAcpiProcessor(
            gProfile,
            (const uint16_t *)p->DeviceId->Buffer,
            p->DeviceId->Length / sizeof(WCHAR),
            &uid, &domain) ? TRUE : FALSE;
        return TRUE;
    }
    if (Notification == PEP_DPM_REGISTER_DEVICE) {
        PPEP_REGISTER_DEVICE_V2 p = (PPEP_REGISTER_DEVICE_V2)Data;
        p->DeviceAccepted = PepDeviceNotAccepted;
        p->DeviceHandle = NULL;
        if (!AppleCpuFreqIdentifyAcpiProcessor(
                gProfile,
                (const uint16_t *)p->DeviceId->Buffer,
                p->DeviceId->Length / sizeof(WCHAR),
                &uid, &domain) ||
            uid >= gProfile->MaxCpus ||
            uid >= APPLE_CPUFREQ_CORE_MAX_CPUS) {
            return TRUE;
        }
        gCpus[uid].Domain = domain;
        gCpus[uid].KernelHandle = p->KernelHandle;
        gCpus[uid].DesiredState = 0;
        gCpus[uid].IsIdle = 0;
        if (!gCpus[uid].Registered) {
            gCpus[uid].Registered = TRUE;
            InterlockedIncrement(&gRegisteredProcessors);
        }
        p->DeviceHandle = (PEPHANDLE)&gCpus[uid];
        p->DeviceAccepted = PepDeviceAccepted;
        return TRUE;
    }
    if (Notification == APPLE_PEP_DPM_LOW_POWER_EPOCH) {
        const APPLE_PEP_LOW_POWER_EPOCH *p =
            (const APPLE_PEP_LOW_POWER_EPOCH *)Data;
        LONG entering = p->LowPowerEpoch ? 1 : 0;
        ULONG i;

        InterlockedExchange(&gLowPowerEpoch, entering);
        if (entering) {
            /* Clamp all CPU clusters to minimum P-state during Modern Standby. */
            for (i = 0; i < gProfile->DomainCount; i++) {
                APPLE_PEP_DOMAIN *dom = &gDomains[i];
                KIRQL oldIrql;

                if (dom->Base == NULL ||
                    InterlockedCompareExchange(&dom->Faulted, 0, 0) != 0)
                    continue;
                KeAcquireSpinLock(&dom->Lock, &oldIrql);
                (VOID)ApplyDomainPStateLocked(i, dom->MinState);
                KeReleaseSpinLock(&dom->Lock, oldIrql);
            }
        } else {
            /* Wake thermal monitor from indefinite standby wait. */
            (VOID)KeSetEvent(&gThermalWakeEvent, IO_NO_INCREMENT, FALSE);
        }
        return TRUE;
    }
    if (Notification == PEP_DPM_WORK) {
        ((PPEP_WORK)Data)->NeedWork = FALSE;
        return TRUE;
    }
    return FALSE;
}

static BOOLEAN
PepProcessorNotify(PEPHANDLE Handle, ULONG Notification, PVOID Data)
{
    ULONG_PTR first = (ULONG_PTR)gCpus;
    ULONG_PTR at = (ULONG_PTR)Handle;
    APPLE_PEP_CPU *cpu;
    APPLE_PEP_DOMAIN *d;

    if (Notification < 64u)
        InterlockedIncrement64(&gNotifications[Notification]);
    if (Data == NULL || gProfile == NULL)
        return FALSE;

    if (Notification == PEP_NOTIFY_PPM_QUERY_PLATFORM_STATES) {
        ((PPEP_PPM_QUERY_PLATFORM_STATES)Data)->PlatformStateCount = 1u;
        return TRUE;
    }
    if (Notification == PEP_NOTIFY_PPM_QUERY_PLATFORM_STATE) {
        PPEP_PPM_QUERY_PLATFORM_STATE p = (PPEP_PPM_QUERY_PLATFORM_STATE)Data;
        ULONG i;
        ULONG used = 0u;

        if (p->StateIndex != 0u)
            return FALSE;
        /*
         * Any CPU may complete the state, from its WFI (state 0) or deeper, but only while every
         * other registered CPU is idle too. DependencyArrayCount is the OS's array size: read
         * it, never write it.
         */
        for (i = 0; i < APPLE_CPUFREQ_CORE_MAX_CPUS; i++) {
            if (!gCpus[i].Registered || gCpus[i].KernelHandle == NULL)
                continue;
            if (used >= p->State.DependencyArrayCount)
                return FALSE;
            p->State.DependencyArray[used].TargetProcessor = gCpus[i].KernelHandle;
            p->State.DependencyArray[used].ExpectedState = 0u;
            p->State.DependencyArray[used].AllowDeeperStates = TRUE;
            p->State.DependencyArray[used].LooseDependency = FALSE;
            used++;
        }
        if (used == 0u)
            return FALSE;
        p->State.InitiatingProcessor = NULL;
        p->State.InitiatingState = 0u;
        p->State.Latency = 100u;            /* 10 us */
        p->State.BreakEvenDuration = 2000u; /* 200 us */
        p->State.DependencyArrayUsed = used;
        return TRUE;
    }
    if (Notification == PEP_NOTIFY_PPM_QUERY_PLATFORM_STATE_RESIDENCIES) {
        PPEP_PPM_PLATFORM_STATE_RESIDENCIES p =
            (PPEP_PPM_PLATFORM_STATE_RESIDENCIES)Data;
        if (p->Count >= 1u && p->States != NULL) {
            ULONG64 ticks = (ULONG64)InterlockedCompareExchange64(&gPlatformIdleTicks, 0, 0);
            p->States[0].Residency =
                AppleCpuFreqTicksTo100ns(ticks, ReadGenericTimerFrequency());
            p->States[0].TransitionCount =
                (ULONG64)InterlockedCompareExchange64(&gPlatformIdleEntries, 0, 0);
        }
        return TRUE;
    }
    if (Notification == PEP_NOTIFY_PPM_QUERY_VETO_REASONS) {
        ((PPEP_PPM_QUERY_VETO_REASONS)Data)->VetoReasonCount = 0;
        return TRUE;
    }
    if (Notification == PEP_NOTIFY_PPM_QUERY_COORDINATED_STATES) {
        ((PPEP_PPM_QUERY_COORDINATED_STATES)Data)->Count = 0;
        return TRUE;
    }
    if (Notification == PEP_NOTIFY_PPM_QUERY_DOMAIN_INFO) {
        PPEP_PPM_QUERY_DOMAIN_INFO p = (PPEP_PPM_QUERY_DOMAIN_INFO)Data;
        if (p->DomainId >= gProfile->DomainCount)
            return FALSE;
        p->CoordinationType = PROCESSOR_DOMAIN_COORDINATION_SW_ANY;
        p->IdleProcessorsDiscounted = TRUE;
        p->SchedulerDirectedTransitionsSupported = TRUE;
        p->AffinitizePerfSet = FALSE;
        p->WorstCaseTransitionLatency = 54;
        p->WorstCaseTransitionOverhead = 25;
        return TRUE;
    }

    if (at < first || at - first >= sizeof(gCpus) ||
        ((at - first) % sizeof(APPLE_PEP_CPU)) != 0) {
        return FALSE;
    }
    cpu = (APPLE_PEP_CPU *)Handle;
    if (!cpu->Registered || cpu->Domain >= gProfile->DomainCount)
        return FALSE;
    d = &gDomains[cpu->Domain];

    switch (Notification) {
    case PEP_NOTIFY_PPM_QUERY_CAPABILITIES: {
        PPEP_PPM_QUERY_CAPABILITIES p = (PPEP_PPM_QUERY_CAPABILITIES)Data;
        RtlZeroMemory(p, sizeof(*p));
        p->FeedbackCounterCount = 2;
        p->IdleStateCount = gDeepWfiSupported ? 2u : 1u;
        p->PerformanceStatesSupported = TRUE;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_QUERY_IDLE_STATES_V2: {
        PPEP_PPM_QUERY_IDLE_STATES_V2 p = (PPEP_PPM_QUERY_IDLE_STATES_V2)Data;
        PPEP_PROCESSOR_IDLE_STATE_V2 states = &p->IdleStates[0];
        ULONG needed = gDeepWfiSupported ? 2u : 1u;
        if (p->Count < needed)
            return FALSE;
        RtlZeroMemory(states, needed * sizeof(*states));
        /* C1: Shallow clock-gated WFI (zero EL2 trap overhead). */
        states[0].Interruptible = 1u;
        states[0].CacheCoherent = 1u;
        states[0].ThreadContextRetained = 1u;
        states[0].CStateType = 0u;
        states[0].Latency = 0u;
        states[0].BreakEvenDuration = 0u;
        if (gDeepWfiSupported) {
            /* C2: Deep retention WFI via Aura EL2 HVC (unlocks full cluster turbo). */
            states[1].Interruptible = 1u;
            states[1].CacheCoherent = 1u;
            states[1].ThreadContextRetained = 1u;
            states[1].CStateType = 0u;
            states[1].Latency = 150u;           /* 15 us */
            states[1].BreakEvenDuration = 300u; /* 30 us */
        }
        return TRUE;
    }
    case PEP_NOTIFY_PPM_QUERY_PROCESSOR_STATE_NAME: {
        static const WCHAR kC1Name[] = L"C1 WFI";
        static const WCHAR kC2Name[] = L"C2 Deep WFI";
        PPEP_PPM_QUERY_STATE_NAME p = (PPEP_PPM_QUERY_STATE_NAME)Data;
        const WCHAR *src;
        USHORT needed;
        if (p->StateIndex == 0u) {
            src = kC1Name;
            needed = (USHORT)(sizeof(kC1Name) / sizeof(WCHAR));
        } else if (gDeepWfiSupported && p->StateIndex == 1u) {
            src = kC2Name;
            needed = (USHORT)(sizeof(kC2Name) / sizeof(WCHAR));
        } else {
            return FALSE;
        }
        if (p->Name == NULL || p->NameSize < needed) {
            p->NameSize = needed;
            return TRUE;
        }
        RtlCopyMemory(p->Name, src, needed * sizeof(WCHAR));
        p->NameSize = needed;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_TEST_IDLE_STATE: {
        PPEP_PPM_TEST_IDLE_STATE p = (PPEP_PPM_TEST_IDLE_STATE)Data;
        ULONG maxIdle = gDeepWfiSupported ? 1u : 0u;
        if (p->ProcessorState <= maxIdle &&
            (p->PlatformState == PEP_PLATFORM_IDLE_STATE_NONE ||
             p->PlatformState == 0u)) {
            p->VetoReason = PEP_IDLE_VETO_NONE;
            return TRUE;
        }
        return FALSE;
    }
    case PEP_NOTIFY_PPM_IDLE_PRE_EXECUTE: {
        PPEP_PPM_IDLE_EXECUTE p = (PPEP_PPM_IDLE_EXECUTE)Data;
        ULONG maxIdle = gDeepWfiSupported ? 1u : 0u;
        if (p->ProcessorState <= maxIdle &&
            (p->PlatformState == PEP_PLATFORM_IDLE_STATE_NONE ||
             p->PlatformState == 0u)) {
            p->Status = STATUS_SUCCESS;
            return TRUE;
        }
        return FALSE;
    }
    case PEP_NOTIFY_PPM_IDLE_EXECUTE: {
        PPEP_PPM_IDLE_EXECUTE p = (PPEP_PPM_IDLE_EXECUTE)Data;
        BOOLEAN platOk = (p->PlatformState == PEP_PLATFORM_IDLE_STATE_NONE ||
                          p->PlatformState == 0u);
        BOOLEAN platformEnter = (p->PlatformState == 0u);
        if (p->ProcessorState == 0u && platOk) {
            InterlockedExchange(&cpu->IsIdle, 1);
            if (platformEnter) {
                InterlockedIncrement64(&gPlatformIdleEntries);
                InterlockedExchange64(&gPlatformIdleStart, (LONG64)ReadGenericTimerCount());
            }
            __asm__ volatile("dsb sy\n\twfi" ::: "memory");
            PlatformIdleLeave();
            InterlockedExchange(&cpu->IsIdle, 0);
            InterlockedIncrement64(&gIdleExecutes);
            p->Status = STATUS_SUCCESS;
            return TRUE;
        }
        if (gDeepWfiSupported && p->ProcessorState == 1u && platOk) {
            InterlockedExchange(&cpu->IsIdle, 1);
            if (platformEnter) {
                InterlockedIncrement64(&gPlatformIdleEntries);
                InterlockedExchange64(&gPlatformIdleStart, (LONG64)ReadGenericTimerCount());
            }
            ExecuteAuraDeepWfi();
            PlatformIdleLeave();
            InterlockedExchange(&cpu->IsIdle, 0);
            InterlockedIncrement64(&gDeepIdleExecutes);
            InterlockedIncrement64(&gIdleExecutes);
            p->Status = STATUS_SUCCESS;
            return TRUE;
        }
        p->Status = STATUS_NOT_SUPPORTED;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_IDLE_COMPLETE:
        return TRUE;
    case PEP_NOTIFY_PPM_IS_PROCESSOR_HALTED:
        ((PPEP_PPM_IS_PROCESSOR_HALTED)Data)->Halted = FALSE;
        return TRUE;
    case PEP_NOTIFY_PPM_INITIATE_WAKE:
        ((PPEP_PPM_INITIATE_WAKE)Data)->NeedInterruptForCompletion = FALSE;
        return TRUE;
    case PEP_NOTIFY_PPM_QUERY_FEEDBACK_COUNTERS: {
        PPEP_PPM_QUERY_FEEDBACK_COUNTERS p =
            (PPEP_PPM_QUERY_FEEDBACK_COUNTERS)Data;
        PPEP_PROCESSOR_FEEDBACK_COUNTER counters;
        ULONG nominalMhz;

        if (p->Count != 2)
            return FALSE;
        counters = p->Counters;
        RtlZeroMemory(counters, 2 * sizeof(*counters));
        nominalMhz = AppleCpuFreqStateMhz(gProfile, cpu->Domain, d->MaxState);
        counters[0].Type = PROCESSOR_FEEDBACK_TYPE_INSTANTANEOUS;
        counters[0].Counter = PROCESSOR_FEEDBACK_COUNTER_FREQUENCY;
        counters[0].NominalRate = nominalMhz;
        counters[1].Type = PROCESSOR_FEEDBACK_TYPE_INSTANTANEOUS;
        counters[1].Counter = PROCESSOR_FEEDBACK_COUNTER_PERFORMANCE;
        counters[1].NominalRate = nominalMhz;
        return nominalMhz != 0;
    }
    case PEP_NOTIFY_PPM_FEEDBACK_READ: {
        PPEP_PPM_FEEDBACK_READ p = (PPEP_PPM_FEEDBACK_READ)Data;
        ULONG curState;
        ULONG curMhz;

        if (p->CounterIndex > 1)
            return FALSE;
        curState = ReadDomainCurrentState(cpu->Domain);
        if (curState < d->MinState || curState > d->MaxState)
            return FALSE;
        curMhz = AppleCpuFreqStateMhz(gProfile, cpu->Domain, curState);
        p->InstantaneousValue = curMhz;
        return p->InstantaneousValue != 0;
    }
    case PEP_NOTIFY_PPM_PERF_CONSTRAINTS: {
        PPEP_PPM_PERF_CONSTRAINTS p = (PPEP_PPM_PERF_CONSTRAINTS)Data;
        ULONG cap = (ULONG)InterlockedCompareExchange(&d->ThermalMaxState, 0, 0);
        if (cap < d->MinState || cap > d->MaxState)
            cap = d->MaxState;
        p->GuaranteedPerformanceLimit = AppleCpuFreqStateMhz(gProfile, cpu->Domain, cap);
        p->LimitReasons = (cap < d->MaxState) ? PERFORMANCE_LIMIT_THERMAL : 0u;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_PERF_CHECK_COMPLETE:
        return TRUE;
    case PEP_NOTIFY_PPM_QUERY_PERF_CAPABILITIES: {
        PPEP_PPM_QUERY_PERF_CAPABILITIES p =
            (PPEP_PPM_QUERY_PERF_CAPABILITIES)Data;
        const APPLE_CPUFREQ_DOMAIN_DESC *desc = &gProfile->Domains[cpu->Domain];
        ULONG maxMhz = AppleCpuFreqStateMhz(gProfile, cpu->Domain, d->MaxState);
        p->HighestPerformance = maxMhz;
        p->NominalPerformance = maxMhz;
        p->LowestNonlinearPerformance =
            AppleCpuFreqStateMhz(gProfile, cpu->Domain, desc->LowestNonlinearState);
        p->LowestPerformance = AppleCpuFreqStateMhz(gProfile, cpu->Domain, d->MinState);
        p->DomainId = cpu->Domain;
        p->DomainMembers = d->Members;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_PERF_SET: {
        PPEP_PPM_PERF_SET p = (PPEP_PPM_PERF_SET)Data;
        ULONG minMhz = AppleCpuFreqStateMhz(gProfile, cpu->Domain, d->MinState);
        ULONG maxMhz = AppleCpuFreqStateMhz(gProfile, cpu->Domain, d->MaxState);
        ULONG loMhz = p->MinimumPerformance;
        ULONG hiMhz = p->MaximumPerformance;
        ULONG wantMhz = p->DesiredPerformance;
        ULONG desiredState;
        NTSTATUS st;

        if (loMhz < minMhz) loMhz = minMhz;
        if (hiMhz > maxMhz) hiMhz = maxMhz;
        if (hiMhz < minMhz) hiMhz = minMhz;
        if (loMhz > hiMhz)  loMhz = hiMhz;
        if (wantMhz < loMhz) wantMhz = loMhz;
        if (wantMhz > hiMhz) wantMhz = hiMhz;

        desiredState = AppleCpuFreqMhzToNearestState(gProfile, cpu->Domain, wantMhz);
        if (desiredState < d->MinState)
            desiredState = d->MinState;
        if (desiredState > d->MaxState)
            desiredState = d->MaxState;

        InterlockedExchange(&cpu->DesiredState, (LONG)desiredState);
        InterlockedExchange(&cpu->IsIdle, 0);

        {
            KIRQL oldIrql;
            ULONG thermalCap;
            ULONG aggState = desiredState;
            ULONG targetState;
            ULONG i;

            KeAcquireSpinLock(&d->Lock, &oldIrql);
            /* SW_ANY cluster aggregation: never let an idle or low-load sibling
             * core slam a shared clock domain down while another active core in
             * the same cluster still wants a higher P-state (e.g. dwm.exe on
             * one P-core while the other 3 P-cores are idle at 1308 MHz). */
            for (i = 0u; i < gProfile->MaxCpus && i < APPLE_CPUFREQ_CORE_MAX_CPUS; i++) {
                if (gCpus[i].Registered && gCpus[i].Domain == cpu->Domain &&
                    &gCpus[i] != cpu &&
                    InterlockedCompareExchange(&gCpus[i].IsIdle, 0, 0) == 0) {
                    ULONG siblingState =
                        (ULONG)InterlockedCompareExchange(&gCpus[i].DesiredState, 0, 0);
                    if (siblingState > aggState && siblingState <= d->MaxState)
                        aggState = siblingState;
                }
            }
            d->LastDesiredState = aggState;
            thermalCap = (ULONG)InterlockedCompareExchange(&d->ThermalMaxState, 0, 0);
            if (thermalCap < d->MinState || thermalCap > d->MaxState)
                thermalCap = d->MaxState;
            targetState = (aggState < thermalCap) ? aggState : thermalCap;
            if (InterlockedCompareExchange(&gLowPowerEpoch, 0, 0) != 0)
                targetState = d->MinState;
            st = ApplyDomainPStateLocked(cpu->Domain, targetState);
            d->LastStatus = st;
            d->Requests++;
            if (!NT_SUCCESS(st))
                d->Failures++;
            KeReleaseSpinLock(&d->Lock, oldIrql);
        }

        if (NT_SUCCESS(st)) {
            ULONG granted = ReadDomainCurrentState(cpu->Domain);
            p->DesiredPerformance = AppleCpuFreqStateMhz(gProfile, cpu->Domain, granted);
        } else {
            p->DesiredPerformance =
                AppleCpuFreqStateMhz(gProfile, cpu->Domain, ReadDomainCurrentState(cpu->Domain));
        }
        return TRUE;
    }
    case PEP_NOTIFY_PPM_QUERY_PERF_EPP_SUPPORT:
        ((PPEP_PPM_QUERY_PERF_EPP_SUPPORT)Data)->EnergyPerformancePreferenceSupported = FALSE;
        return TRUE;
    case PEP_NOTIFY_PPM_QUERY_AUTONOMOUS_SUPPORT:
        ((PPEP_PPM_QUERY_PERF_AUTONOMOUS_SUPPORT)Data)->AutonomousCapability =
            PROCESSOR_AUTONOMOUS_CAPABILITY_UNSUPPORTED;
        return TRUE;
    default:
        return FALSE;
    }
}

/* -- Passive-level SMC thermal protection thread --------------------------- */

static BOOLEAN
SmcReadTempDeciC(
    PFILE_OBJECT FileObj,
    PDEVICE_OBJECT DevObj,
    const char Key[4],
    int32_t *OutDeciC)
{
    APPLE_SMCGPIO_DIAG_IN inBuf;
    APPLE_SMCGPIO_DIAG_OUT outBuf;
    KEVENT evt;
    IO_STATUS_BLOCK iosb;
    PIRP irp;
    NTSTATUS status;
    uint32_t bits;

    RtlZeroMemory(&inBuf, sizeof(inBuf));
    RtlZeroMemory(&outBuf, sizeof(outBuf));
    inBuf.Version = APPLE_SMCGPIO_DIAG_VERSION;
    inBuf.Function = APPLE_SMCGPIO_DIAG_READ_KEY;
    RtlCopyMemory(inBuf.Key, Key, 4u);
    inBuf.Size = 4u;

    KeInitializeEvent(&evt, NotificationEvent, FALSE);
    irp = IoBuildDeviceIoControlRequest(
        IOCTL_GPIO_CONTROLLER_SPECIFIC_FUNCTION_RAW,
        DevObj, &inBuf, sizeof(inBuf), &outBuf, sizeof(outBuf),
        FALSE, &evt, &iosb);
    if (irp == NULL)
        return FALSE;

    IoGetNextIrpStackLocation(irp)->FileObject = FileObj;
    status = IoCallDriver(DevObj, irp);
    if (status == STATUS_PENDING) {
        (VOID)KeWaitForSingleObject(&evt, Executive, KernelMode, FALSE, NULL);
        status = iosb.Status;
    }
    if (!NT_SUCCESS(status) || outBuf.Size < 4u)
        return FALSE;

    bits = (uint32_t)outBuf.Data[0] |
           ((uint32_t)outBuf.Data[1] << 8) |
           ((uint32_t)outBuf.Data[2] << 16) |
           ((uint32_t)outBuf.Data[3] << 24);
    return AppleCpuFreqSmcFloatBitsToDeciC(bits, OutDeciC) ? TRUE : FALSE;
}

static VOID
ThermalMonitorThread(PVOID Context)
{
    const APPLE_CPUFREQ_THERMAL_CFG *cfg = &gProfile->Thermal;
    HANDLE smcHandle = NULL;
    PFILE_OBJECT smcFile = NULL;
    PDEVICE_OBJECT smcDev = NULL;
    LARGE_INTEGER delay;

    UNREFERENCED_PARAMETER(Context);
    AppleCpuFreqThermalInit(&gThermal, gProfile);

    /* Wait 10 s after boot before probing SMC (AppleSmcGpio loads in PnP). */
    delay.QuadPart = -10LL * 1000LL * 10000LL;
    (VOID)KeDelayExecutionThread(KernelMode, FALSE, &delay);

    for (;;) {
        if (InterlockedCompareExchange(&gLowPowerEpoch, 0, 0) != 0) {
            /* Zero 1 Hz SMC wakeups only while Modern Standby (LowPowerEpoch)
             * is active and P-states are clamped to MinState; keep thermal
             * monitoring running whenever gLowPowerEpoch == 0 even if the
             * display is off under active CPU load. */
            (VOID)KeWaitForSingleObject(&gThermalWakeEvent, Executive,
                                        KernelMode, FALSE, NULL);
            continue;
        }
        if (smcHandle == NULL) {
            PZZWSTR links = NULL;
            if (NT_SUCCESS(IoGetDeviceInterfaces(
                    &kAppleSmcInterfaceGuid, NULL, 0u, &links)) &&
                links != NULL && links[0] != L'\0') {
                UNICODE_STRING path;
                OBJECT_ATTRIBUTES oa;
                IO_STATUS_BLOCK iosb;
                RtlInitUnicodeString(&path, links);
                InitializeObjectAttributes(
                    &oa, &path, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE,
                    NULL, NULL);
                if (NT_SUCCESS(ZwCreateFile(
                        &smcHandle, GENERIC_READ | GENERIC_WRITE | SYNCHRONIZE,
                        &oa, &iosb, NULL, FILE_ATTRIBUTE_NORMAL,
                        FILE_SHARE_READ | FILE_SHARE_WRITE, FILE_OPEN,
                        FILE_SYNCHRONOUS_IO_NONALERT, NULL, 0u))) {
                    if (NT_SUCCESS(ObReferenceObjectByHandle(
                            smcHandle, 0, *IoFileObjectType, KernelMode,
                            (PVOID *)&smcFile, NULL))) {
                        smcDev = IoGetRelatedDeviceObject(smcFile);
                        InterlockedExchange(&gSmcConnected, 1);
                    } else {
                        ZwClose(smcHandle);
                        smcHandle = NULL;
                    }
                }
            }
            if (links != NULL)
                ExFreePool(links);
        }

        if (smcHandle != NULL && smcFile != NULL && smcDev != NULL) {
            int32_t maxDie = 0;
            int32_t maxSkin = 0;
            int32_t val = 0;
            ULONG okCount = 0;
            ULONG i;

            for (i = 0; i < cfg->DieSmcKeyCount; i++) {
                if (SmcReadTempDeciC(smcFile, smcDev, cfg->DieSmcKeys[i], &val)) {
                    if (val > maxDie)
                        maxDie = val;
                    okCount++;
                }
            }
            for (i = 0; i < cfg->SkinSmcKeyCount; i++) {
                if (SmcReadTempDeciC(smcFile, smcDev, cfg->SkinSmcKeys[i], &val)) {
                    if (val > maxSkin)
                        maxSkin = val;
                    okCount++;
                }
            }

            if (okCount == 0u) {
                ObDereferenceObject(smcFile);
                ZwClose(smcHandle);
                smcFile = NULL;
                smcDev = NULL;
                smcHandle = NULL;
                InterlockedExchange(&gSmcConnected, 0);
            } else {
                BOOLEAN changed = AppleCpuFreqThermalUpdate(&gThermal, maxDie, maxSkin) ? TRUE : FALSE;
                InterlockedIncrement(&gSmcPolls);
                InterlockedExchange(&gDieDeciC, maxDie);
                InterlockedExchange(&gSkinDeciC, cfg->UseSkinTemp ? maxSkin : 0);
                InterlockedExchange(&gThermalLevel, (LONG)gThermal.Level);
                if (changed && gThermal.Level > AppleCpuFreqThermalNormal)
                    InterlockedIncrement(&gThermalThrottleEvents);

                for (i = 0; i < gProfile->DomainCount; i++) {
                    ULONG cap = gThermal.MaxState[i];
                    ULONG prevCap = (ULONG)InterlockedExchange(
                        &gDomains[i].ThermalMaxState, (LONG)cap);
                    ULONG cur = ReadDomainCurrentState(i);
                    KIRQL oldIrql;

                    if (InterlockedCompareExchange(&gDomains[i].Faulted, 0, 0) != 0)
                        continue;

                    if (cur > cap || cap > prevCap) {
                        NTSTATUS st = STATUS_SUCCESS;
                        KeAcquireSpinLock(&gDomains[i].Lock, &oldIrql);
                        cur = ReadDomainCurrentState(i);
                        if (cur > cap) {
                            st = ApplyDomainPStateLocked(i, cap);
                        } else if (cap > prevCap) {
                            ULONG desired = gDomains[i].LastDesiredState;
                            ULONG target;

                            if (desired < gDomains[i].MinState ||
                                desired > gDomains[i].MaxState) {
                                desired = gDomains[i].MaxState;
                            }
                            target = (desired < cap) ? desired : cap;
                            if (target > cur)
                                st = ApplyDomainPStateLocked(i, target);
                        }
                        if (!NT_SUCCESS(st)) {
                            gDomains[i].LastStatus = st;
                            gDomains[i].Failures++;
                        }
                        KeReleaseSpinLock(&gDomains[i].Lock, oldIrql);
                    }
                }
            }
        }

        /* Poll every 250 ms while die is warm or throttled to react before HW
         * emergency thermal clamping; stay at 1 s cadence when cool/idle. */
        delay.QuadPart = (gThermal.Level > AppleCpuFreqThermalNormal || gDieDeciC >= 800)
                             ? (-250LL * 10000LL)
                             : (-1000LL * 10000LL);
        (VOID)KeWaitForSingleObject(&gThermalWakeEvent, Executive, KernelMode,
                                    FALSE, &delay);
    }
}

/* -- Control device for status queries (\\.\AuroraCpuFreq) ----------------- */

static NTSTATUS
PepControlDispatch(PDEVICE_OBJECT DeviceObject, PIRP Irp)
{
    PIO_STACK_LOCATION s = IoGetCurrentIrpStackLocation(Irp);
    NTSTATUS status = STATUS_SUCCESS;
    ULONG_PTR info = 0;

    UNREFERENCED_PARAMETER(DeviceObject);
    if (s->MajorFunction == IRP_MJ_DEVICE_CONTROL) {
        if (s->Parameters.DeviceIoControl.IoControlCode !=
            IOCTL_APPLE_CPUFREQ_PEP_STATUS) {
            status = STATUS_INVALID_DEVICE_REQUEST;
        } else if (s->Parameters.DeviceIoControl.OutputBufferLength <
                   sizeof(APPLE_CPUFREQ_PEP_STATUS)) {
            status = STATUS_BUFFER_TOO_SMALL;
        } else {
            APPLE_CPUFREQ_PEP_STATUS *out =
                (APPLE_CPUFREQ_PEP_STATUS *)Irp->AssociatedIrp.SystemBuffer;
            ULONG i;

            RtlZeroMemory(out, sizeof(*out));
            out->Version = APPLE_CPUFREQ_PEP_STATUS_VERSION;
            out->ChipId = gProfile->ChipId;
            out->Domains = gProfile->DomainCount;
            out->RegisteredProcessors =
                (ULONG)InterlockedCompareExchange(&gRegisteredProcessors, 0, 0);
            out->RegistrationStatus = (ULONG)gRegistrationStatus;
            out->ThermalLevel =
                (ULONG)InterlockedCompareExchange(&gThermalLevel, 0, 0);
            out->DieDeciC = InterlockedCompareExchange(&gDieDeciC, 0, 0);
            out->SkinDeciC = InterlockedCompareExchange(&gSkinDeciC, 0, 0);
            out->SmcPolls = (ULONG)InterlockedCompareExchange(&gSmcPolls, 0, 0);
            out->SmcConnected =
                (ULONG)InterlockedCompareExchange(&gSmcConnected, 0, 0);
            out->ThermalThrottleEvents =
                (ULONG)InterlockedCompareExchange(&gThermalThrottleEvents, 0, 0);
            out->IdleStatesAdvertised = gDeepWfiSupported ? 2u : 1u;
            out->IdleExecutes =
                (ULONGLONG)InterlockedCompareExchange64(&gIdleExecutes, 0, 0);
            out->DeepIdleExecutes =
                (ULONGLONG)InterlockedCompareExchange64(&gDeepIdleExecutes, 0, 0);
            for (i = 0; i < 64u; i++) {
                out->Notifications[i] =
                    (ULONGLONG)InterlockedCompareExchange64(&gNotifications[i], 0, 0);
            }
            for (i = 0; i < gProfile->DomainCount && i < APPLE_CPUFREQ_MAX_DOMAINS; i++) {
                APPLE_PEP_DOMAIN *d = &gDomains[i];
                ULONG cur = ReadDomainCurrentState(i);
                uint32_t cmdState = 0;
                KIRQL oldIrql;

                if (d->Base != NULL)
                    (VOID)AppleCpuFreqDecodePState(ReadClusterPState(d), &cmdState);

                KeAcquireSpinLock(&d->Lock, &oldIrql);
                out->Domain[i].MinimumState = d->MinState;
                out->Domain[i].MaximumState = d->MaxState;
                out->Domain[i].ThermalMaxState =
                    (ULONG)InterlockedCompareExchange(&d->ThermalMaxState, 0, 0);
                out->Domain[i].Members = d->Members;
                out->Domain[i].CurrentState = cur;
                out->Domain[i].DesiredState = cmdState;
                out->Domain[i].CurrentMhz = AppleCpuFreqStateMhz(gProfile, i, cur);
                out->Domain[i].MaxMhz = AppleCpuFreqStateMhz(gProfile, i, d->MaxState);
                out->Domain[i].LastStatus = (ULONG)d->LastStatus;
                out->Domain[i].Requests = (ULONGLONG)d->Requests;
                out->Domain[i].Failures = (ULONGLONG)d->Failures;
                KeReleaseSpinLock(&d->Lock, oldIrql);
            }
            info = sizeof(*out);
        }
    } else if (s->MajorFunction != IRP_MJ_CREATE &&
               s->MajorFunction != IRP_MJ_CLOSE) {
        status = STATUS_INVALID_DEVICE_REQUEST;
    }

    Irp->IoStatus.Status = status;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return status;
}

static VOID
UnmapDomains(VOID)
{
    ULONG i;

    for (i = 0; i < APPLE_CPUFREQ_CORE_MAX_DOMAINS; i++) {
        if (gDomains[i].Base != NULL) {
            MmUnmapIoSpace((PVOID)gDomains[i].Base, APPLE_CPUFREQ_PAGE_SIZE);
            gDomains[i].Base = NULL;
        }
    }
}

NTSTATUS
DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath)
{
    static const GUID kDevCls = {
        0x5a4c1b7eu, 0x912du, 0x4e81u,
        { 0xa3u, 0x19u, 0x62u, 0xd4u, 0x7fu, 0x05u, 0x16u, 0xc0u }
    };
    OBJECT_ATTRIBUTES oa;
    UNICODE_STRING devName;
    UNICODE_STRING sddl;
    PDEVICE_OBJECT devObj = NULL;
    PEP_INFORMATION pepInfo;
    HANDLE threadHandle = NULL;
    NTSTATUS status;
    ULONG i;

    ExInitializeDriverRuntime(DrvRtPoolNxOptIn);
    KeInitializeEvent(&gThermalWakeEvent, SynchronizationEvent, FALSE);

    InitializeObjectAttributes(
        &oa, RegistryPath, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE,
        NULL, NULL);
    if (!NT_SUCCESS(ZwOpenKey(&gEntryTrace, KEY_SET_VALUE, &oa)))
        gEntryTrace = NULL;
    EntryTraceWrite(1u, STATUS_PENDING);

    gProfile = DetectSocProfileFromAdt();
    if (gEntryTrace != NULL) {
        UNICODE_STRING maskName;
        ULONG oppMask = gResolvedProfile.AdtOppDomainMask;
        ULONG cppcOwned = gResolvedProfile.AuraCppcOwned ? 1u : 0u;
        RtlInitUnicodeString(&maskName, L"AdtOppDomainMask");
        (VOID)ZwSetValueKey(gEntryTrace, &maskName, 0, REG_DWORD, &oppMask,
                            sizeof(oppMask));
        RtlInitUnicodeString(&maskName, L"AuraCppcOwned");
        (VOID)ZwSetValueKey(gEntryTrace, &maskName, 0, REG_DWORD, &cppcOwned,
                            sizeof(cppcOwned));
    }
    if (gProfile == NULL || gProfile->DomainCount == 0u ||
        gProfile->DomainCount > APPLE_CPUFREQ_CORE_MAX_DOMAINS) {
        return EntryTraceDone(1u, STATUS_NOT_SUPPORTED);
    }

    /* Map and validate all cluster DVFS pages before registering PEP. */
    for (i = 0; i < gProfile->DomainCount; i++) {
        const APPLE_CPUFREQ_DOMAIN_DESC *desc = &gProfile->Domains[i];
        ULONG timeoutUs = AppleCpuFreqTransitionTimeoutUs(gProfile);
        PHYSICAL_ADDRESS pa;
        ULONGLONG reg;
        uint32_t state = 0;
        ULONG spin;

        KeInitializeSpinLock(&gDomains[i].Lock);
        gDomains[i].MinState = desc->MinState;
        gDomains[i].MaxState = desc->MaxState;
        gDomains[i].ThermalMaxState = (LONG)desc->MaxState;
        gDomains[i].Members = desc->Members;
        gDomains[i].Faulted = 0;
        gDomains[i].LastStatus = STATUS_SUCCESS;

        pa.QuadPart = (LONGLONG)desc->BasePa;
        gDomains[i].Base = (volatile PUCHAR)MmMapIoSpaceEx(
            pa, APPLE_CPUFREQ_PAGE_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
        if (gDomains[i].Base == NULL) {
            UnmapDomains();
            return EntryTraceDone(2u, STATUS_INSUFFICIENT_RESOURCES);
        }
        reg = ReadClusterPState(&gDomains[i]);
        for (spin = 0;
             (reg & APPLE_CPUFREQ_PSTATE_BUSY_BIT) != 0ULL && spin < timeoutUs;
             spin++) {
            KeStallExecutionProcessor(1);
            reg = ReadClusterPState(&gDomains[i]);
        }
        if ((reg & APPLE_CPUFREQ_PSTATE_BUSY_BIT) != 0 ||
            !AppleCpuFreqDecodePState(reg, &state) ||
            state < 1u || state > gDomains[i].MaxState) {
            UnmapDomains();
            return EntryTraceDone(3u, STATUS_DEVICE_DATA_ERROR);
        }
        if (state < gDomains[i].MinState)
            state = gDomains[i].MinState;
        gDomains[i].CurrentState = (LONG)state;
        gDomains[i].LastDesiredState = state;
    }

    RtlInitUnicodeString(&devName, L"\\Device\\AuroraCpuFreq");
    RtlInitUnicodeString(&gLinkName, L"\\DosDevices\\AuroraCpuFreq");
    RtlInitUnicodeString(&sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)(A;;GR;;;AU)");
    status = IoCreateDeviceSecure(
        DriverObject, 0, &devName, APPLE_CPUFREQ_DEVICE_TYPE,
        FILE_DEVICE_SECURE_OPEN, FALSE, &sddl, &kDevCls, &devObj);
    if (!NT_SUCCESS(status)) {
        UnmapDomains();
        return EntryTraceDone(4u, status);
    }

    DriverObject->MajorFunction[IRP_MJ_CREATE] = PepControlDispatch;
    DriverObject->MajorFunction[IRP_MJ_CLOSE] = PepControlDispatch;
    DriverObject->MajorFunction[IRP_MJ_DEVICE_CONTROL] = PepControlDispatch;

    status = IoCreateSymbolicLink(&gLinkName, &devName);
    if (!NT_SUCCESS(status)) {
        IoDeleteDevice(devObj);
        UnmapDomains();
        return EntryTraceDone(5u, status);
    }

    RtlZeroMemory(&pepInfo, sizeof(pepInfo));
    pepInfo.Version = PEP_INFORMATION_VERSION;
    pepInfo.Size = sizeof(pepInfo);
    pepInfo.AcceptDeviceNotification = PepDeviceNotify;
    pepInfo.AcceptProcessorNotification = PepProcessorNotify;
    RtlZeroMemory(&gKernelInfo, sizeof(gKernelInfo));
    gKernelInfo.Version = PEP_KERNEL_INFORMATION_VERSION;
    gKernelInfo.Size = sizeof(gKernelInfo);

    {
        ULONGLONG caps = QueryAuraHvCaps();
        gDeepWfiSupported =
            ((caps & HV_AURA_CAP_VALID) != 0ULL &&
             (caps & HV_AURA_CAP_DEEP_WFI) != 0ULL) ? TRUE : FALSE;
    }

    EntryTraceWrite(6u, STATUS_PENDING);
    gRegistrationStatus = PoFxRegisterPlugin(&pepInfo, &gKernelInfo);
    if (!NT_SUCCESS(gRegistrationStatus)) {
        IoDeleteSymbolicLink(&gLinkName);
        IoDeleteDevice(devObj);
        UnmapDomains();
        return EntryTraceDone(6u, gRegistrationStatus);
    }

    /* Best-effort passive SMC thermal monitor thread. */
    if (gProfile->Thermal.DieSmcKeyCount > 0u ||
        gProfile->Thermal.SkinSmcKeyCount > 0u) {
        InitializeObjectAttributes(&oa, NULL, OBJ_KERNEL_HANDLE, NULL, NULL);
        if (NT_SUCCESS(PsCreateSystemThread(
                &threadHandle, THREAD_ALL_ACCESS, &oa, NULL, NULL,
                ThermalMonitorThread, NULL))) {
            ZwClose(threadHandle);
        }
    }

    DriverObject->DriverUnload = NULL;
    devObj->Flags |= DO_BUFFERED_IO;
    devObj->Flags &= ~DO_DEVICE_INITIALIZING;
    return EntryTraceDone(7u, STATUS_SUCCESS);
}
