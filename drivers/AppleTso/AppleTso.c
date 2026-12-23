/* SPDX-License-Identifier: MIT */
/*
 * AppleTso.sys - Apple Silicon hardware TSO control, ISA audit, and
 * refcounted per-session / automatic AppCompatFlags TSO driver.
 *
 * Works uniformly across all Apple Silicon SoCs implementing AIDR_EL1[9]
 * and ACTLR_EL1[1] (M1 through M5).
 *
 * Exposes \\.\AppleTso with:
 *   IOCTL_APPLE_TSO_QUERY           - Snapshot per-CPU MIDR/MPIDR/AIDR/ACTLR/SCTLR/ID_AA64*.
 *   IOCTL_APPLE_TSO_SET_TSO         - Manual TSO override (tso-ctl on / off).
 *   IOCTL_APPLE_TSO_SESSION_ACQUIRE - Acquire a handle-bound TSO session (auto-released on close/crash).
 *   IOCTL_APPLE_TSO_SESSION_RELEASE - Explicitly release a handle-bound TSO session.
 *   IOCTL_APPLE_TSO_GET_STATE       - Query refcount & auto-watcher telemetry.
 *   IOCTL_APPLE_TSO_SET_CONFIG      - Enable/disable automatic AppCompatFlags process watcher.
 */

#include <ntifs.h>
#include <wdmsec.h>
#include <intrin.h>

#include "AppleTsoIoctl.h"
#include "AppleTsoState.h"

#define APPLE_TSO_POOL_TAG                'osTA'

#define APPLE_TSO_SYSREG_MIDR_EL1         ARM64_SYSREG(3, 0, 0, 0, 0)
#define APPLE_TSO_SYSREG_MPIDR_EL1        ARM64_SYSREG(3, 0, 0, 0, 5)
#define APPLE_TSO_SYSREG_AIDR_EL1         ARM64_SYSREG(3, 1, 0, 0, 7)
#define APPLE_TSO_SYSREG_SCTLR_EL1        ARM64_SYSREG(3, 0, 1, 0, 0)
#define APPLE_TSO_SYSREG_ACTLR_EL1        ARM64_SYSREG(3, 0, 1, 0, 1)
#define APPLE_TSO_SYSREG_ID_AA64PFR0_EL1  ARM64_SYSREG(3, 0, 0, 4, 0)
#define APPLE_TSO_SYSREG_ID_AA64PFR1_EL1  ARM64_SYSREG(3, 0, 0, 4, 1)
#define APPLE_TSO_SYSREG_ID_AA64ISAR0_EL1 ARM64_SYSREG(3, 0, 0, 6, 0)
#define APPLE_TSO_SYSREG_ID_AA64ISAR1_EL1 ARM64_SYSREG(3, 0, 0, 6, 1)
#define APPLE_TSO_SYSREG_ID_AA64ISAR2_EL1 ARM64_SYSREG(3, 0, 0, 6, 2)
#define APPLE_TSO_SYSREG_ID_AA64MMFR0_EL1 ARM64_SYSREG(3, 0, 0, 7, 0)
#define APPLE_TSO_SYSREG_ID_AA64MMFR1_EL1 ARM64_SYSREG(3, 0, 0, 7, 1)
#define APPLE_TSO_SYSREG_ID_AA64MMFR2_EL1 ARM64_SYSREG(3, 0, 0, 7, 2)
#define APPLE_TSO_SYSREG_ID_AA64MMFR3_EL1 ARM64_SYSREG(3, 0, 0, 7, 3)

#define APPLE_TSO_HKLM_LAYERS_PATH \
    L"\\Registry\\Machine\\SOFTWARE\\Microsoft\\Windows NT\\CurrentVersion\\AppCompatFlags\\Layers"
#define APPLE_TSO_HKU_PREFIX \
    L"\\Registry\\User\\"
#define APPLE_TSO_HKCU_LAYERS_SUFFIX \
    L"\\Software\\Microsoft\\Windows NT\\CurrentVersion\\AppCompatFlags\\Layers"

static PDEVICE_OBJECT   g_DeviceObject = NULL;
static FAST_MUTEX       g_StateLock;
static APPLE_TSO_STATE  g_State;
static PCALLBACK_OBJECT g_PowerCallbackObj = NULL;
static PVOID            g_PowerCallbackReg = NULL;

/* Atomically broadcast ACTLR_EL1[EN_TSO] across all active CPUs at IPI_LEVEL. */
static ULONG_PTR
AppleTsoIpiSetAll(_In_ ULONG_PTR Context)
{
    BOOLEAN enable = (Context != 0);
    uint64_t before = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ACTLR_EL1);
    uint64_t target = enable
        ? (before | APPLE_ACTLR_EL1_TSO_BIT)
        : (before & ~APPLE_ACTLR_EL1_TSO_BIT);

    if (target != before) {
        __dsb(_ARM64_BARRIER_ISH);
        _WriteStatusReg(APPLE_TSO_SYSREG_ACTLR_EL1, (__int64)target);
        __isb(_ARM64_BARRIER_SY);
    }
    return 0;
}

static void
AppleTsoApplyTransition(_In_ APPLE_TSO_TRANSITION Transition)
{
    if (Transition == APPLE_TSO_TRANSITION_ENABLE) {
        KeIpiGenericCall(AppleTsoIpiSetAll, (ULONG_PTR)1);
    } else if (Transition == APPLE_TSO_TRANSITION_DISABLE) {
        KeIpiGenericCall(AppleTsoIpiSetAll, (ULONG_PTR)0);
    }
}

static void
AppleTsoSnapshotState(_Out_ APPLE_TSO_STATE_OUT *Out)
{
    Out->ManualPin             = g_State.ManualPin;
    Out->HandleSessions        = g_State.HandleSessions;
    Out->AutoSessions          = g_State.AutoSessions;
    Out->EffectiveTso          = g_State.EffectiveTso;
    Out->AutoWatchEnabled      = g_State.AutoWatchEnabled;
    Out->AutoWatcherRegistered = g_State.AutoWatcherRegistered;
    Out->TotalAcquires         = g_State.TotalAcquires;
    Out->TotalReleases         = g_State.TotalReleases;
    Out->TotalTransitionsOn    = g_State.TotalTransitionsOn;
    Out->TotalTransitionsOff   = g_State.TotalTransitionsOff;
    Out->AutoTableOverflow     = g_State.AutoTableOverflow;
    Out->Reserved              = 0;
}

/* Query a single AppCompatFlags\Layers key for an executable DOS path. */
static BOOLEAN
AppleTsoRegistryKeyHasLayer(_In_ PCUNICODE_STRING KeyPath, _In_ PCUNICODE_STRING ValueName)
{
    OBJECT_ATTRIBUTES oa;
    HANDLE hKey = NULL;
    NTSTATUS st;
    BOOLEAN found = FALSE;

    InitializeObjectAttributes(&oa, (PUNICODE_STRING)KeyPath,
                               OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);
    st = ZwOpenKey(&hKey, KEY_QUERY_VALUE, &oa);
    if (!NT_SUCCESS(st)) {
        return FALSE;
    }

    UCHAR stackBuf[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 512];
    ULONG resultLen = 0;
    PKEY_VALUE_PARTIAL_INFORMATION info = (PKEY_VALUE_PARTIAL_INFORMATION)stackBuf;
    PVOID heapBuf = NULL;

    st = ZwQueryValueKey(hKey, (PUNICODE_STRING)ValueName, KeyValuePartialInformation,
                         info, sizeof(stackBuf), &resultLen);
    if (st == STATUS_BUFFER_OVERFLOW || st == STATUS_BUFFER_TOO_SMALL) {
        if (resultLen > 0 && resultLen <= 16384) {
            heapBuf = ExAllocatePool2(POOL_FLAG_PAGED, resultLen, APPLE_TSO_POOL_TAG);
            if (heapBuf != NULL) {
                info = (PKEY_VALUE_PARTIAL_INFORMATION)heapBuf;
                st = ZwQueryValueKey(hKey, (PUNICODE_STRING)ValueName, KeyValuePartialInformation,
                                     info, resultLen, &resultLen);
            }
        }
    }

    if (NT_SUCCESS(st) &&
        (info->Type == REG_SZ || info->Type == REG_EXPAND_SZ) &&
        info->DataLength >= sizeof(uint16_t)) {
        found = apple_tso_layers_has_token_u16(
            (const uint16_t *)info->Data,
            (size_t)(info->DataLength / sizeof(uint16_t)),
            "ARM64SINGLECORESPECIFIC") ? TRUE : FALSE;
    }

    if (heapBuf != NULL) {
        ExFreePoolWithTag(heapBuf, APPLE_TSO_POOL_TAG);
    }
    ZwClose(hKey);
    return found;
}

/* Check both HKLM and the creating user's HKU\<SID> AppCompatFlags\Layers for the DOS path. */
static BOOLEAN
AppleTsoImageHasBarrierFreeLayer(_In_ PCUNICODE_STRING DosPath)
{
    UNICODE_STRING hklmPath;
    RtlInitUnicodeString(&hklmPath, APPLE_TSO_HKLM_LAYERS_PATH);
    if (AppleTsoRegistryKeyHasLayer(&hklmPath, DosPath)) {
        return TRUE;
    }

    SECURITY_SUBJECT_CONTEXT subjCtx;
    SeCaptureSubjectContext(&subjCtx);
    PACCESS_TOKEN token = SeQuerySubjectContextToken(&subjCtx);
    if (token == NULL) {
        SeReleaseSubjectContext(&subjCtx);
        return FALSE;
    }

    PTOKEN_USER tokenUser = NULL;
    NTSTATUS st = SeQueryInformationToken(token, TokenUser, (PVOID *)&tokenUser);
    SeReleaseSubjectContext(&subjCtx);
    if (!NT_SUCCESS(st) || tokenUser == NULL) {
        return FALSE;
    }

    UNICODE_STRING sidStr = { 0 };
    st = RtlConvertSidToUnicodeString(&sidStr, tokenUser->User.Sid, TRUE);
    ExFreePool(tokenUser);
    if (!NT_SUCCESS(st) || sidStr.Length == 0) {
        return FALSE;
    }

    UNICODE_STRING prefix, suffix;
    RtlInitUnicodeString(&prefix, APPLE_TSO_HKU_PREFIX);
    RtlInitUnicodeString(&suffix, APPLE_TSO_HKCU_LAYERS_SUFFIX);

    BOOLEAN found = FALSE;
    ULONG totalBytes32 = (ULONG)prefix.Length + (ULONG)sidStr.Length +
                         (ULONG)suffix.Length + (ULONG)sizeof(WCHAR);
    if (totalBytes32 <= 4096) {
        USHORT totalBytes = (USHORT)totalBytes32;
        PWCHAR fullBuf = (PWCHAR)ExAllocatePool2(POOL_FLAG_PAGED, totalBytes, APPLE_TSO_POOL_TAG);
        if (fullBuf != NULL) {
            UNICODE_STRING hkuPath;
            hkuPath.Buffer = fullBuf;
            hkuPath.Length = 0;
            hkuPath.MaximumLength = totalBytes;
            if (NT_SUCCESS(RtlAppendUnicodeStringToString(&hkuPath, &prefix)) &&
                NT_SUCCESS(RtlAppendUnicodeStringToString(&hkuPath, &sidStr)) &&
                NT_SUCCESS(RtlAppendUnicodeStringToString(&hkuPath, &suffix))) {
                found = AppleTsoRegistryKeyHasLayer(&hkuPath, DosPath);
            }
            ExFreePoolWithTag(fullBuf, APPLE_TSO_POOL_TAG);
        }
    }

    RtlFreeUnicodeString(&sidStr);
    return found;
}

static VOID
AppleTsoProcessNotifyEx(
    _Inout_ PEPROCESS Process,
    _In_ HANDLE ProcessId,
    _Inout_opt_ PPS_CREATE_NOTIFY_INFO CreateInfo)
{
    UNREFERENCED_PARAMETER(Process);

    uint64_t pid = (uint64_t)(ULONG_PTR)ProcessId;
    if (pid == 0) {
        return;
    }

    if (CreateInfo == NULL) {
        ExAcquireFastMutex(&g_StateLock);
        APPLE_TSO_TRANSITION tr = apple_tso_state_auto_remove(&g_State, pid);
        if (tr != APPLE_TSO_TRANSITION_NONE) {
            AppleTsoApplyTransition(tr);
        }
        ExReleaseFastMutex(&g_StateLock);
        return;
    }

    /* Fast exit if auto-watch is disabled or no FileObject is available. */
    if (!g_State.AutoWatchEnabled || CreateInfo->FileObject == NULL) {
        return;
    }

    POBJECT_NAME_INFORMATION dosName = NULL;
    NTSTATUS st = IoQueryFileDosDeviceName(CreateInfo->FileObject, &dosName);
    if (!NT_SUCCESS(st) || dosName == NULL) {
        return;
    }

    BOOLEAN optedIn = FALSE;
    if (dosName->Name.Length > 0 && dosName->Name.Buffer != NULL) {
        optedIn = AppleTsoImageHasBarrierFreeLayer(&dosName->Name);
    }
    ExFreePool(dosName);

    if (!optedIn) {
        return;
    }

    ExAcquireFastMutex(&g_StateLock);
    if (g_State.AutoWatchEnabled) {
        APPLE_TSO_TRANSITION tr = apple_tso_state_auto_add(&g_State, pid);
        if (tr != APPLE_TSO_TRANSITION_NONE) {
            AppleTsoApplyTransition(tr);
        }
    }
    ExReleaseFastMutex(&g_StateLock);
}

static void
AppleTsoReadCurrentCpuInfo(_Out_ APPLE_TSO_CPU_INFO *Info, _In_ ULONG CpuIndex)
{
    RtlZeroMemory(Info, sizeof(*Info));
    Info->CpuIndex    = CpuIndex;
    Info->MidrEl1     = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_MIDR_EL1);
    Info->MpidrEl1    = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_MPIDR_EL1);
    Info->AidrEl1     = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_AIDR_EL1);
    Info->ActlrEl1    = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ACTLR_EL1);
    Info->SctlrEl1    = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_SCTLR_EL1);
    Info->IdAa64Pfr0  = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ID_AA64PFR0_EL1);
    Info->IdAa64Pfr1  = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ID_AA64PFR1_EL1);
    Info->IdAa64Isar0 = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ID_AA64ISAR0_EL1);
    Info->IdAa64Isar1 = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ID_AA64ISAR1_EL1);
    Info->IdAa64Isar2 = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ID_AA64ISAR2_EL1);
    Info->IdAa64Mmfr0 = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ID_AA64MMFR0_EL1);
    Info->IdAa64Mmfr1 = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ID_AA64MMFR1_EL1);
    Info->IdAa64Mmfr2 = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ID_AA64MMFR2_EL1);
    Info->IdAa64Mmfr3 = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ID_AA64MMFR3_EL1);
    Info->TsoSupported = (Info->AidrEl1 & APPLE_AIDR_EL1_TSO_BIT) ? 1u : 0u;
}

static NTSTATUS
AppleTsoHandleQuery(_Out_ APPLE_TSO_QUERY_OUT *Out)
{
    ULONG count = KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS);
    if (count > APPLE_TSO_MAX_CPUS) {
        count = APPLE_TSO_MAX_CPUS;
    }

    RtlZeroMemory(Out, sizeof(*Out));
    Out->CpuCount = count;

    for (ULONG i = 0; i < count; i++) {
        PROCESSOR_NUMBER procNum;
        GROUP_AFFINITY aff, prevAff;
        NTSTATUS st = KeGetProcessorNumberFromIndex(i, &procNum);
        if (!NT_SUCCESS(st)) {
            continue;
        }
        RtlZeroMemory(&aff, sizeof(aff));
        aff.Group = procNum.Group;
        aff.Mask = (KAFFINITY)1ULL << procNum.Number;
        KeSetSystemGroupAffinityThread(&aff, &prevAff);

        AppleTsoReadCurrentCpuInfo(&Out->Cpu[i], i);
        if (Out->Cpu[i].ActlrEl1 & APPLE_ACTLR_EL1_TSO_BIT) {
            Out->TsoEnabledCount++;
        }

        KeRevertToUserGroupAffinityThread(&prevAff);
    }

    return STATUS_SUCCESS;
}

static NTSTATUS
AppleTsoHandleSet(_In_ const APPLE_TSO_SET_IN *In, _Out_ APPLE_TSO_SET_OUT *Out)
{
    ULONG count = KeQueryActiveProcessorCountEx(ALL_PROCESSOR_GROUPS);
    if (count > APPLE_TSO_MAX_CPUS) {
        count = APPLE_TSO_MAX_CPUS;
    }

    RtlZeroMemory(Out, sizeof(*Out));
    Out->CpuCount = count;

    ExAcquireFastMutex(&g_StateLock);
    if (In->CpuMask == 0ULL) {
        (void)apple_tso_state_set_manual(&g_State, In->Enable ? 1u : 0u);
    }

    for (ULONG i = 0; i < count; i++) {
        PROCESSOR_NUMBER procNum;
        GROUP_AFFINITY aff, prevAff;
        NTSTATUS st = KeGetProcessorNumberFromIndex(i, &procNum);
        if (!NT_SUCCESS(st)) {
            continue;
        }
        RtlZeroMemory(&aff, sizeof(aff));
        aff.Group = procNum.Group;
        aff.Mask = (KAFFINITY)1ULL << procNum.Number;
        KeSetSystemGroupAffinityThread(&aff, &prevAff);

        uint64_t before = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ACTLR_EL1);
        Out->BeforeActlr[i] = before;

        uint64_t bit = (i < 64) ? (1ULL << i) : 0ULL;
        BOOLEAN apply = (In->CpuMask == 0ULL) || ((In->CpuMask & bit) != 0ULL);
        uint64_t after = before;

        if (apply) {
            /* For all-CPU manual calls, honor the effective refcounted state if sessions remain. */
            BOOLEAN wantOn = (In->CpuMask == 0ULL)
                ? (g_State.EffectiveTso != 0)
                : (In->Enable != 0);
            uint64_t target = wantOn
                ? (before | APPLE_ACTLR_EL1_TSO_BIT)
                : (before & ~APPLE_ACTLR_EL1_TSO_BIT);
            if (target != before) {
                __dsb(_ARM64_BARRIER_ISH);
                _WriteStatusReg(APPLE_TSO_SYSREG_ACTLR_EL1, (__int64)target);
                __isb(_ARM64_BARRIER_SY);
            }
            after = (uint64_t)_ReadStatusReg(APPLE_TSO_SYSREG_ACTLR_EL1);
        }

        Out->AfterActlr[i] = after;
        if (after & APPLE_ACTLR_EL1_TSO_BIT) {
            Out->TsoEnabledCount++;
        }

        KeRevertToUserGroupAffinityThread(&prevAff);
    }
    ExReleaseFastMutex(&g_StateLock);

    return STATUS_SUCCESS;
}

static NTSTATUS
AppleTsoCreate(_In_ PDEVICE_OBJECT DeviceObject, _Inout_ PIRP Irp)
{
    UNREFERENCED_PARAMETER(DeviceObject);
    PIO_STACK_LOCATION irpSp = IoGetCurrentIrpStackLocation(Irp);
    if (irpSp->FileObject != NULL) {
        irpSp->FileObject->FsContext = NULL;
    }
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = 0;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

/* Guaranteed by Windows on handle close, process exit, crash, or Task Manager kill. */
static NTSTATUS
AppleTsoCleanupClose(_In_ PDEVICE_OBJECT DeviceObject, _Inout_ PIRP Irp)
{
    UNREFERENCED_PARAMETER(DeviceObject);
    PIO_STACK_LOCATION irpSp = IoGetCurrentIrpStackLocation(Irp);
    PFILE_OBJECT fo = irpSp->FileObject;

    if (fo != NULL) {
        ExAcquireFastMutex(&g_StateLock);
        uint32_t held = (fo->FsContext != NULL) ? 1u : 0u;
        if (held) {
            APPLE_TSO_TRANSITION tr = apple_tso_state_handle_release(&g_State, &held);
            fo->FsContext = NULL;
            if (tr != APPLE_TSO_TRANSITION_NONE) {
                AppleTsoApplyTransition(tr);
            }
        }
        ExReleaseFastMutex(&g_StateLock);
    }

    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = 0;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

static NTSTATUS
AppleTsoDeviceControl(_In_ PDEVICE_OBJECT DeviceObject, _Inout_ PIRP Irp)
{
    UNREFERENCED_PARAMETER(DeviceObject);

    PIO_STACK_LOCATION irpSp = IoGetCurrentIrpStackLocation(Irp);
    ULONG code = irpSp->Parameters.DeviceIoControl.IoControlCode;
    ULONG inLen = irpSp->Parameters.DeviceIoControl.InputBufferLength;
    ULONG outLen = irpSp->Parameters.DeviceIoControl.OutputBufferLength;
    PVOID buf = Irp->AssociatedIrp.SystemBuffer;
    PFILE_OBJECT fo = irpSp->FileObject;
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    ULONG_PTR info = 0;

    switch (code) {
    case IOCTL_APPLE_TSO_QUERY:
        if (outLen < sizeof(APPLE_TSO_QUERY_OUT) || buf == NULL) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = AppleTsoHandleQuery((APPLE_TSO_QUERY_OUT *)buf);
        if (NT_SUCCESS(status)) {
            info = sizeof(APPLE_TSO_QUERY_OUT);
        }
        break;

    case IOCTL_APPLE_TSO_SET_TSO:
        if (inLen < sizeof(APPLE_TSO_SET_IN) || outLen < sizeof(APPLE_TSO_SET_OUT) || buf == NULL) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        {
            APPLE_TSO_SET_IN req;
            RtlCopyMemory(&req, buf, sizeof(req));
            status = AppleTsoHandleSet(&req, (APPLE_TSO_SET_OUT *)buf);
            if (NT_SUCCESS(status)) {
                info = sizeof(APPLE_TSO_SET_OUT);
            }
        }
        break;

    case IOCTL_APPLE_TSO_SESSION_ACQUIRE:
        if (fo == NULL) {
            status = STATUS_INVALID_HANDLE;
            break;
        }
        if (outLen > 0 && (outLen < sizeof(APPLE_TSO_STATE_OUT) || buf == NULL)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        ExAcquireFastMutex(&g_StateLock);
        {
            uint32_t held = (fo->FsContext != NULL) ? 1u : 0u;
            APPLE_TSO_TRANSITION tr = apple_tso_state_handle_acquire(&g_State, &held);
            fo->FsContext = held ? (PVOID)(ULONG_PTR)1 : NULL;
            if (tr != APPLE_TSO_TRANSITION_NONE) {
                AppleTsoApplyTransition(tr);
            }
            if (outLen >= sizeof(APPLE_TSO_STATE_OUT) && buf != NULL) {
                AppleTsoSnapshotState((APPLE_TSO_STATE_OUT *)buf);
                info = sizeof(APPLE_TSO_STATE_OUT);
            }
        }
        ExReleaseFastMutex(&g_StateLock);
        status = STATUS_SUCCESS;
        break;

    case IOCTL_APPLE_TSO_SESSION_RELEASE:
        if (fo == NULL) {
            status = STATUS_INVALID_HANDLE;
            break;
        }
        if (outLen > 0 && (outLen < sizeof(APPLE_TSO_STATE_OUT) || buf == NULL)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        ExAcquireFastMutex(&g_StateLock);
        {
            uint32_t held = (fo->FsContext != NULL) ? 1u : 0u;
            APPLE_TSO_TRANSITION tr = apple_tso_state_handle_release(&g_State, &held);
            fo->FsContext = held ? (PVOID)(ULONG_PTR)1 : NULL;
            if (tr != APPLE_TSO_TRANSITION_NONE) {
                AppleTsoApplyTransition(tr);
            }
            if (outLen >= sizeof(APPLE_TSO_STATE_OUT) && buf != NULL) {
                AppleTsoSnapshotState((APPLE_TSO_STATE_OUT *)buf);
                info = sizeof(APPLE_TSO_STATE_OUT);
            }
        }
        ExReleaseFastMutex(&g_StateLock);
        status = STATUS_SUCCESS;
        break;

    case IOCTL_APPLE_TSO_GET_STATE:
        if (outLen < sizeof(APPLE_TSO_STATE_OUT) || buf == NULL) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        ExAcquireFastMutex(&g_StateLock);
        AppleTsoSnapshotState((APPLE_TSO_STATE_OUT *)buf);
        ExReleaseFastMutex(&g_StateLock);
        info = sizeof(APPLE_TSO_STATE_OUT);
        status = STATUS_SUCCESS;
        break;

    case IOCTL_APPLE_TSO_SET_CONFIG:
        if (inLen < sizeof(APPLE_TSO_CONFIG_IN) || buf == NULL) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        if (outLen > 0 && outLen < sizeof(APPLE_TSO_STATE_OUT)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        {
            APPLE_TSO_CONFIG_IN cfg;
            RtlCopyMemory(&cfg, buf, sizeof(cfg));
            ExAcquireFastMutex(&g_StateLock);
            g_State.AutoWatchEnabled = cfg.AutoWatchEnabled ? 1u : 0u;
            if (!g_State.AutoWatchEnabled) {
                APPLE_TSO_TRANSITION tr = apple_tso_state_auto_clear_all(&g_State);
                if (tr != APPLE_TSO_TRANSITION_NONE) {
                    AppleTsoApplyTransition(tr);
                }
            }
            if (outLen >= sizeof(APPLE_TSO_STATE_OUT)) {
                AppleTsoSnapshotState((APPLE_TSO_STATE_OUT *)buf);
                info = sizeof(APPLE_TSO_STATE_OUT);
            }
            ExReleaseFastMutex(&g_StateLock);
            status = STATUS_SUCCESS;
        }
        break;

    default:
        status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    Irp->IoStatus.Status = status;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return status;
}

static VOID
AppleTsoPowerStateCallback(
    _In_opt_ PVOID CallbackContext,
    _In_opt_ PVOID Argument1,
    _In_opt_ PVOID Argument2)
{
    UNREFERENCED_PARAMETER(CallbackContext);

    if ((ULONG_PTR)Argument1 != PO_CB_SYSTEM_STATE_LOCK ||
        (ULONG_PTR)Argument2 == 0) {
        return;
    }

    /* S0 resume (after S4 hibernate / cold CPU reset clears ACTLR_EL1[EN_TSO]):
     * re-broadcast EN_TSO=1 across all CPUs if any TSO pin/session is active. */
    if (KeGetCurrentIrql() <= APC_LEVEL) {
        ExAcquireFastMutex(&g_StateLock);
        if (g_State.EffectiveTso) {
            KeIpiGenericCall(AppleTsoIpiSetAll, (ULONG_PTR)1);
        }
        ExReleaseFastMutex(&g_StateLock);
    } else if (g_State.EffectiveTso) {
        KeIpiGenericCall(AppleTsoIpiSetAll, (ULONG_PTR)1);
    }
}

static VOID
AppleTsoUnload(_In_ PDRIVER_OBJECT DriverObject)
{
    UNREFERENCED_PARAMETER(DriverObject);

    if (g_PowerCallbackReg != NULL) {
        ExUnregisterCallback(g_PowerCallbackReg);
        g_PowerCallbackReg = NULL;
    }
    if (g_PowerCallbackObj != NULL) {
        ObDereferenceObject(g_PowerCallbackObj);
        g_PowerCallbackObj = NULL;
    }

    if (g_State.AutoWatcherRegistered) {
        (void)PsSetCreateProcessNotifyRoutineEx(AppleTsoProcessNotifyEx, TRUE);
        g_State.AutoWatcherRegistered = 0;
    }

    ExAcquireFastMutex(&g_StateLock);
    (void)apple_tso_state_auto_clear_all(&g_State);
    if (g_State.EffectiveTso) {
        g_State.ManualPin = 0;
        g_State.HandleSessions = 0;
        APPLE_TSO_TRANSITION tr = apple_tso_state_recompute(&g_State);
        if (tr != APPLE_TSO_TRANSITION_NONE) {
            AppleTsoApplyTransition(tr);
        }
    }
    ExReleaseFastMutex(&g_StateLock);

    UNICODE_STRING symLink;
    RtlInitUnicodeString(&symLink, APPLE_TSO_SYMLINK_NAME);
    IoDeleteSymbolicLink(&symLink);

    if (g_DeviceObject != NULL) {
        IoDeleteDevice(g_DeviceObject);
        g_DeviceObject = NULL;
    }
}

NTSTATUS
DriverEntry(_In_ PDRIVER_OBJECT DriverObject, _In_ PUNICODE_STRING RegistryPath)
{
    UNREFERENCED_PARAMETER(RegistryPath);

    ExInitializeDriverRuntime(DrvRtPoolNxOptIn);

    ExInitializeFastMutex(&g_StateLock);
    apple_tso_state_init(&g_State, 1u);

    UNICODE_STRING devName;
    UNICODE_STRING symLink;
    UNICODE_STRING sddl;
    RtlInitUnicodeString(&devName, APPLE_TSO_DEVICE_NAME);
    RtlInitUnicodeString(&symLink, APPLE_TSO_SYMLINK_NAME);
    /* SYSTEM + Administrators: full access; Authenticated Users: read-only (session acquire/release/state) */
    RtlInitUnicodeString(&sddl, L"D:P(A;;GA;;;SY)(A;;GA;;;BA)(A;;GR;;;AU)");
    static const GUID devClassGuid = {
        0x7b4c2d91, 0x8f1a, 0x4c35, { 0x92, 0x41, 0x50, 0x73, 0x8a, 0xb1, 0x05, 0xe2 }
    };

    NTSTATUS status = IoCreateDeviceSecure(
        DriverObject,
        0,
        &devName,
        FILE_DEVICE_APPLE_TSO,
        FILE_DEVICE_SECURE_OPEN,
        FALSE,
        &sddl,
        &devClassGuid,
        &g_DeviceObject);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = IoCreateSymbolicLink(&symLink, &devName);
    if (!NT_SUCCESS(status)) {
        IoDeleteDevice(g_DeviceObject);
        g_DeviceObject = NULL;
        return status;
    }

    DriverObject->MajorFunction[IRP_MJ_CREATE]         = AppleTsoCreate;
    DriverObject->MajorFunction[IRP_MJ_CLEANUP]        = AppleTsoCleanupClose;
    DriverObject->MajorFunction[IRP_MJ_CLOSE]          = AppleTsoCleanupClose;
    DriverObject->MajorFunction[IRP_MJ_DEVICE_CONTROL] = AppleTsoDeviceControl;
    DriverObject->DriverUnload                         = AppleTsoUnload;

    /* Register automatic AppCompatFlags\Layers process watcher (best-effort if CI blocks) */
    NTSTATUS notifyStatus = PsSetCreateProcessNotifyRoutineEx(AppleTsoProcessNotifyEx, FALSE);
    if (NT_SUCCESS(notifyStatus)) {
        g_State.AutoWatcherRegistered = 1u;
    }

    /* Restore ACTLR_EL1[EN_TSO] across S4 hibernate / cold resume. */
    {
        UNICODE_STRING cbName;
        OBJECT_ATTRIBUTES cbOa;
        RtlInitUnicodeString(&cbName, L"\\Callback\\PowerState");
        InitializeObjectAttributes(&cbOa, &cbName, OBJ_CASE_INSENSITIVE, NULL, NULL);
        if (NT_SUCCESS(ExCreateCallback(&g_PowerCallbackObj, &cbOa, FALSE, TRUE))) {
            g_PowerCallbackReg = ExRegisterCallback(g_PowerCallbackObj,
                                                    AppleTsoPowerStateCallback,
                                                    NULL);
            if (g_PowerCallbackReg == NULL) {
                ObDereferenceObject(g_PowerCallbackObj);
                g_PowerCallbackObj = NULL;
            }
        }
    }

    g_DeviceObject->Flags |= DO_BUFFERED_IO;
    g_DeviceObject->Flags &= ~DO_DEVICE_INITIALIZING;

    return STATUS_SUCCESS;
}
