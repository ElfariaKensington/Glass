/* SPDX-License-Identifier: MIT */
/*
 * AppleMcaAudio -- J316s (T6000) and J414s (T6020).
 *
 * KMDF + ACX driver for ACPI\NTAS0080. J316s uses the cluster-2 headphone
 * and headset capture links while holding the speaker GPIO in shutdown.
 * J414s uses its thermal and I/V supervisor for speaker phase-1 bring-up.
 * IOCTLs expose telemetry only.
 */

#include <initguid.h>

#include "AppleMcaAudio.h"
#include "AppleMcaSpeakerSafety.h"
#include "AppleMcaIoctl.h"

/* After AppleMcaAudio.h: acpiioct.h is written against ntddk.h's typedefs and
 * does not include it itself. */
#include <acpiioct.h>

#include "../AppleAgxGpu/cores/agx-dsd-core/agx_dsd.h"

/* {6c1f37e0-2c9a-4b3e-9d1a-51a4e0c6a501} -- AppleMcaAudio telemetry interface */
DEFINE_GUID(GUID_DEVINTERFACE_APPLE_MCA_AUDIO, 0x6c1f37e0, 0x2c9a, 0x4b3e, 0x9d, 0x1a,
            0x51, 0xa4, 0xe0, 0xc6, 0xa5, 0x01);

DRIVER_INITIALIZE DriverEntry;

typedef struct _NTASI_MCA_DEVICE_CONTEXT {
    NTASI_MCA_ADAPTER Adapter;
} NTASI_MCA_DEVICE_CONTEXT, *PNTASI_MCA_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(NTASI_MCA_DEVICE_CONTEXT, AppleMcaGetContext)

PNTASI_MCA_ADAPTER AppleMcaAdapterFromDevice(WDFDEVICE Device)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);

    return (ctx != NULL) ? &ctx->Adapter : NULL;
}

/* ---------------------------------------------------------------- helpers */

static VOID AppleMcaFillTelemetryReport(PNTASI_MCA_ADAPTER Adapter,
                                        PNTASI_MCA_TELEMETRY_REPORT Report)
{
    ULONG i;

    RtlZeroMemory(Report, sizeof(*Report));
    Report->Version = NTASI_MCA_TELEMETRY_VERSION;
    Report->Size = sizeof(*Report);

    Report->ClusterCount = Adapter->Telemetry.ClusterCount;
    Report->AdmacImprint = Adapter->Telemetry.AdmacImprint;
    Report->AdmacTxSramSize = Adapter->Telemetry.AdmacTxSramSize;
    Report->AdmacRxSramSize = Adapter->Telemetry.AdmacRxSramSize;

    for (i = 0; i < RTL_NUMBER_OF(Report->PmgrBefore); i++) {
        Report->PmgrBefore[i] = Adapter->Telemetry.PmgrBefore[i];
        Report->PmgrAfter[i] = Adapter->Telemetry.PmgrAfter[i];
    }
    Report->PmgrFailedOffset = Adapter->Telemetry.PmgrFailedOffset;

    for (i = 0; i < NTASI_MCA_MAX_CLUSTERS && i < RTL_NUMBER_OF(Report->ClusterStatus);
         i++) {
        Report->ClusterStatus[i] = Adapter->Telemetry.ClusterStatus[i];
        Report->SyncgenStatus[i] = Adapter->Telemetry.SyncgenStatus[i];
        Report->NcoCtrl[i] = Adapter->Telemetry.NcoCtrl[i];
    }

    Report->AmpProbeMask = Adapter->Telemetry.AmpProbeMask;
    for (i = 0; i < NTASI_MCA_AMP_COUNT && i < NTASI_TAS2764_J414S_AMP_COUNT; i++) {
        Report->AmpTemp[i] = Adapter->Telemetry.AmpTemp[i];
        Report->AmpLatchedFault[i] = Adapter->Telemetry.AmpLatchedFault[i];
        Report->AmpDvcReadback[i] = Adapter->Telemetry.AmpDvcReadback[i];
        Report->AmpGainReadback[i] = Adapter->Telemetry.AmpGainReadback[i];
    }

    Report->ClkMuxWindowPresent = Adapter->Telemetry.ClkMuxWindowPresent ? 1 : 0;
    Report->RenderPermitted = Adapter->Telemetry.RenderPermitted ? 1 : 0;
    Report->AmpsInitialised = Adapter->Telemetry.AmpsInitialised ? 1 : 0;
    Report->HardwareReady = Adapter->HardwareReady ? 1 : 0;
    Report->LastError = (LONG)Adapter->Telemetry.LastError;
}

static VOID AppleMcaFillSafetyPosture(PNTASI_MCA_ADAPTER Adapter,
                                      PNTASI_MCA_SAFETY_POSTURE Posture)
{
    RtlZeroMemory(Posture, sizeof(*Posture));
    Posture->Version = NTASI_MCA_TELEMETRY_VERSION;
    Posture->Size = sizeof(*Posture);

    Posture->DvcFloor = NTASI_TAS2764_DVC_FLOOR;
    Posture->DvcResting = NTASI_TAS2764_DVC_LOCKED;
    Posture->DvcChipMax = NTASI_TAS2764_DVC_CHIP_MAX;
    Posture->AmpGainCeiling = NTASI_TAS2764_AMP_GAIN_MAX;
    Posture->AmpGainChipMax = NTASI_TAS2764_AMP_GAIN_CHIP_MAX;

    Posture->AcpiRenderOptIn = Adapter->AcpiRenderOptIn ? 1 : 0;
    Posture->RegistryRenderOptIn = Adapter->RegistryRenderOptIn ? 1 : 0;
    Posture->RenderPermitted = Adapter->RenderPermitted ? 1 : 0;
    /*
     * The thermal protection now exists in-driver, and this field reports
     * whether it is actually ARMED rather than whether the code is present.
     * Armed means the supervisor has been fed at least
     * NTASI_SPKSAFE_ARM_MIN_BLOCKS of live I/V sense; a 1 here therefore says
     * the sense transport works, not that the amplifiers are safe to drive.
     */
    Posture->ThermalProtectionPresent =
        (UCHAR)((Adapter->Safety.armed && !Adapter->Safety.tripped) ? 1 : 0);
}

static VOID AppleMcaFillCaptureReport(PNTASI_MCA_ADAPTER Adapter,
                                      PNTASI_MCA_CAPTURE_REPORT Report)
{
    ULONG i;

    RtlZeroMemory(Report, sizeof(*Report));
    Report->Version = NTASI_MCA_CAPTURE_VERSION;
    Report->Size = sizeof(*Report);

    for (i = 0; i < RTL_NUMBER_OF(Report->DartParams); i++)
        Report->DartParams[i] = Adapter->Telemetry.DartParams[i];
    Report->DartProtect = Adapter->Telemetry.DartProtect;
    Report->DartTcrBefore = Adapter->Telemetry.DartTcrBefore;
    Report->DartTtbrBefore = Adapter->Telemetry.DartTtbrBefore;
    Report->DartTcrAfter = Adapter->Telemetry.DartTcrAfter;
    Report->DartTtbrAfter = Adapter->Telemetry.DartTtbrAfter;
    Report->DartStatus = (LONG)Adapter->Telemetry.DartStatus;
    Report->DmaStatus = (LONG)Adapter->Telemetry.DmaStatus;
    Report->DmaArenaPhysical = Adapter->Telemetry.DmaArenaPhysical;
    Report->DmaArenaLength = Adapter->Telemetry.DmaArenaLength;

    Report->SenseIova = Adapter->Telemetry.SenseIova;
    Report->SensePeriodsDone = Adapter->Telemetry.SensePeriodsDone;
    Report->SenseBlocksSubmitted = Adapter->Telemetry.SenseBlocksSubmitted;
    Report->SenseStatus = (LONG)Adapter->Telemetry.SenseStatus;

    Report->MicIova = Adapter->Telemetry.MicIova;
    Report->MicPeriodsDone = Adapter->Telemetry.MicPeriodsDone;
    Report->JackStatus = (LONG)Adapter->Telemetry.JackStatus;
    Report->JackDeviceId = Adapter->Telemetry.JackDeviceId;
    Report->JackRevision = Adapter->Telemetry.JackRevision;
    Report->JackPlugStatus = Adapter->Telemetry.JackPlugStatus;
    Report->JackHeadsetType = Adapter->Telemetry.JackHeadsetType;

    Report->CaptureResourcesPresent = Adapter->Telemetry.CaptureResourcesPresent ? 1 : 0;
    Report->DartInstalled = Adapter->Telemetry.DartInstalled ? 1 : 0;
    Report->SenseRunning = Adapter->Telemetry.SenseRunning ? 1 : 0;
    Report->MicRunning = Adapter->Telemetry.MicRunning ? 1 : 0;
    Report->SafetyArmed = Adapter->Telemetry.SafetyArmed ? 1 : 0;
    Report->AcxCircuitCreated = Adapter->Telemetry.AcxCircuitCreated ? 1 : 0;
}

static VOID AppleMcaPublishRegistryTelemetry(PNTASI_MCA_ADAPTER Adapter)
{
    DECLARE_CONST_UNICODE_STRING(telemetryName, L"AppleMcaAudioStartTelemetry");
    DECLARE_CONST_UNICODE_STRING(captureName, L"AppleMcaAudioCaptureReport");
    DECLARE_CONST_UNICODE_STRING(renderCircuitName, L"RenderCircuitCreated");
    NTASI_MCA_TELEMETRY_REPORT telemetry;
    NTASI_MCA_CAPTURE_REPORT capture;
    ULONG renderCircuit;
    WDFKEY key = NULL;
    NTSTATUS status;

    if (Adapter == NULL || Adapter->Device == NULL)
        return;

    AppleMcaFillTelemetryReport(Adapter, &telemetry);
    WdfSpinLockAcquire(Adapter->CaptureLock);
    AppleMcaFillCaptureReport(Adapter, &capture);
    WdfSpinLockRelease(Adapter->CaptureLock);
    renderCircuit = Adapter->Telemetry.RenderCircuitCreated ? 1u : 0u;

    status = WdfDeviceOpenRegistryKey(Adapter->Device, PLUGPLAY_REGKEY_DEVICE,
                                      KEY_WRITE, WDF_NO_OBJECT_ATTRIBUTES, &key);
    if (!NT_SUCCESS(status))
        return;

    (VOID)WdfRegistryAssignValue(key, &telemetryName, REG_BINARY,
                                 (ULONG)sizeof(telemetry), &telemetry);
    (VOID)WdfRegistryAssignValue(key, &captureName, REG_BINARY,
                                 (ULONG)sizeof(capture), &capture);
    (VOID)WdfRegistryAssignULong(key, &renderCircuitName, renderCircuit);
    WdfRegistryClose(key);
}

/* --------------------------------------------------------- resource setup */

/* J316s _CRS contains exclusive windows only. SPI3 already claims
 * both GPIO banks, so the validated _DSD identifies the two shared words. */
static const struct {
    ULONGLONG Base;
    ULONG Length;
    ULONG Slot;
} AppleMcaJ316sResources[] = {
    { 0x39b600000ULL, 0x10000u, NTASI_MCA_RES_MCA_CLUSTERS },
    { 0x39b500000ULL, 0x20000u, NTASI_MCA_RES_MCA_SWITCH },
    { 0x39b400000ULL, 0x34000u, NTASI_MCA_RES_ADMAC },
    { 0x28e03c000ULL, 0x14000u, NTASI_MCA_RES_NCO },
    { 0x39b044000ULL, 0x4000u, NTASI_MCA_RES_I2C1 },
    { 0x39b04c000ULL, 0x4000u, NTASI_MCA_RES_I2C3 },
    { 0x28e038098ULL, 0x18u, NTASI_MCA_RES_CLK_MUX },
    { 0x39b048000ULL, 0x4000u, NTASI_MCA_RES_I2C2 },
    { 0x39b004000ULL, NTASI_MCA_J316S_DART_BANKS * NTASI_MCA_J316S_DART_STRIDE,
      NTASI_MCA_RES_SIO_DART }
};

C_ASSERT(RTL_NUMBER_OF(AppleMcaJ316sResources) == NTASI_MCA_RES_CAPTURE_SET - 3u);

#define J316S_AP_GPIO_BASE  0x39b028000ULL
#define J316S_NUB_GPIO_BASE 0x2921f0000ULL

static const struct {
    ULONGLONG Base;
    ULONG Pin;
    ULONG Slot;
} AppleMcaJ316sSharedPins[] = {
    { J316S_AP_GPIO_BASE, NTASI_MCA_J316S_GPIO_SPEAKER_SDZ, NTASI_MCA_RES_GPIO_AP },
    { J316S_NUB_GPIO_BASE, NTASI_MCA_J316S_GPIO_NUB_JACK_RESET, NTASI_MCA_RES_GPIO_NUB }
};

static NTSTATUS AppleMcaMapResources(PNTASI_MCA_ADAPTER Adapter,
                                     WDFCMRESLIST ResourcesTranslated)
{
    ULONG count = WdfCmResourceListGetCount(ResourcesTranslated);
    ULONG memIndex = 0;
    ULONG i;

    for (i = 0; i < count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc =
            WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        ULONG logicalIndex = memIndex;

        if (desc == NULL)
            continue;
        if (desc->Type != CmResourceTypeMemory && desc->Type != CmResourceTypeMemoryLarge)
            continue;
        if (memIndex >= NTASI_MCA_RES_MAX || desc->Type != CmResourceTypeMemory)
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        if (Adapter->J316s) {
            if (memIndex >= RTL_NUMBER_OF(AppleMcaJ316sResources) ||
                (ULONGLONG)desc->u.Memory.Start.QuadPart != AppleMcaJ316sResources[memIndex].Base ||
                desc->u.Memory.Length != AppleMcaJ316sResources[memIndex].Length) {
                return STATUS_DEVICE_CONFIGURATION_ERROR;
            }
            logicalIndex = AppleMcaJ316sResources[memIndex].Slot;
        } else if (memIndex == NTASI_MCA_RES_PMGR_EAST &&
                   (ULONGLONG)desc->u.Memory.Start.QuadPart ==
                       AppleMcaJ316sResources[4].Base) {
            /* A missing _DSD must never reinterpret J316s I2C1 as J414s PMGR. */
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        }

        Adapter->Mapped[logicalIndex] =
            MmMapIoSpaceEx(desc->u.Memory.Start, desc->u.Memory.Length,
                           PAGE_NOCACHE | PAGE_READWRITE);
        if (Adapter->Mapped[logicalIndex] == NULL)
            return STATUS_INSUFFICIENT_RESOURCES;

        Adapter->MappedLength[logicalIndex] = desc->u.Memory.Length;
        memIndex++;
    }

    Adapter->ResourceCount = memIndex;
    if (Adapter->J316s) {
        PHYSICAL_ADDRESS address;

        if (memIndex != RTL_NUMBER_OF(AppleMcaJ316sResources))
            return STATUS_DEVICE_CONFIGURATION_ERROR;

        for (i = 0; i < RTL_NUMBER_OF(AppleMcaJ316sSharedPins); ++i) {
            ULONG slot = AppleMcaJ316sSharedPins[i].Slot;
            address.QuadPart = AppleMcaJ316sSharedPins[i].Base +
                AppleMcaJ316sSharedPins[i].Pin * NTASI_MCA_GPIO_REG_STRIDE;
            Adapter->Mapped[slot] = MmMapIoSpaceEx(
                address, sizeof(ULONG), PAGE_NOCACHE | PAGE_READWRITE);
            if (Adapter->Mapped[slot] == NULL)
                return STATUS_INSUFFICIENT_RESOURCES;
            Adapter->MappedLength[slot] = sizeof(ULONG);
        }

        address.QuadPart = NTASI_MCA_J316S_PMGR_BASE;
        Adapter->Mapped[NTASI_MCA_RES_PMGR_EAST] =
            MmMapIoSpaceEx(address, NTASI_MCA_J316S_PMGR_LENGTH,
                           PAGE_NOCACHE | PAGE_READWRITE);
        if (Adapter->Mapped[NTASI_MCA_RES_PMGR_EAST] == NULL)
            return STATUS_INSUFFICIENT_RESOURCES;
        Adapter->MappedLength[NTASI_MCA_RES_PMGR_EAST] = NTASI_MCA_J316S_PMGR_LENGTH;

        Adapter->CaptureResourcesPresent = TRUE;
        Adapter->Telemetry.CaptureResourcesPresent = TRUE;
        return STATUS_SUCCESS;
    }

    if (memIndex < NTASI_MCA_RES_REQUIRED) {
        /*
         * Fail closed and say exactly what was missing.  The _CRS order is a
         * contract with the SSDT (integration/hardware/m2-pro/project-mu/MCA.asl)
         * and a short list means the SSDT and the driver disagree.
         */
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    /*
     * The capture windows (i2c2, pinctrl_nub, sio_dart) are all-or-nothing.
     * Because the list is matched positionally, a partial set would silently
     * shift the meaning of every index after the gap -- window 9 would be read
     * as i2c2 whatever it actually was, and this driver would then reset a GPIO
     * and program a DART through the wrong aperture.  Accept only the two shapes
     * that can be interpreted unambiguously.
     */
    if (memIndex >= NTASI_MCA_RES_CAPTURE_SET) {
        Adapter->CaptureResourcesPresent = TRUE;
    } else if (memIndex <= NTASI_MCA_RES_CLK_MUX + 1u) {
        Adapter->CaptureResourcesPresent = FALSE;
    } else {
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }
    Adapter->Telemetry.CaptureResourcesPresent = Adapter->CaptureResourcesPresent;

    return STATUS_SUCCESS;
}

static VOID AppleMcaUnmapResources(PNTASI_MCA_ADAPTER Adapter)
{
    ULONG i;

    for (i = 0; i < NTASI_MCA_RES_MAX; i++) {
        if (Adapter->Mapped[i] != NULL) {
            MmUnmapIoSpace(Adapter->Mapped[i], Adapter->MappedLength[i]);
            Adapter->Mapped[i] = NULL;
            Adapter->MappedLength[i] = 0;
        }
    }
    Adapter->ResourceCount = 0;
}

/*
 * The ACPI half of the render gate: `ntasp,mca-allow-render` in this device's
 * _DSD.
 *
 * Absence means no, and so does every failure -- a missing property, an ACPI
 * implementation that does not answer, a malformed package, a value that is
 * not exactly 1.  There is no path through this function that opens the gate
 * on anything other than firmware saying so unambiguously, which is why the
 * result is assigned once at the end from a single comparison rather than set
 * progressively.
 *
 * The parse itself is ntasi_agx_dsd_parse_named_u32(), the tree's one ACPI
 * package walker; it validates the whole properties package on every call, so
 * a garbled neighbour property fails this read closed too.
 */
static uint32_t AppleMcaAcpiProperty(const ACPI_EVAL_OUTPUT_BUFFER *Output,
                                     const char *Name)
{
    uint32_t value = 0;

    if (ntasi_agx_dsd_parse_named_u32(
            Output->Argument,
            (size_t)(Output->Length - FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument)),
            Output->Count, Name, &value) != NTASI_AGX_DSD_OK)
        return 0;
    return value;
}

static NTSTATUS AppleMcaReadAcpiProfile(PNTASI_MCA_ADAPTER Adapter)
{
    union {
        ULONG64 Alignment;
        UCHAR Bytes[NTASI_MCA_ACPI_REPLY_BYTES];
    } reply;
    ACPI_EVAL_INPUT_BUFFER input;
    WDF_MEMORY_DESCRIPTOR inputDescriptor;
    WDF_MEMORY_DESCRIPTOR outputDescriptor;
    WDF_REQUEST_SEND_OPTIONS options;
    const ACPI_EVAL_OUTPUT_BUFFER *output;
    ULONG_PTR returned = 0;
    uint32_t soc;
    NTSTATUS status;

    Adapter->AcpiRenderOptIn = FALSE;
    Adapter->J316s = FALSE;

    if (Adapter->Device == NULL)
        return STATUS_SUCCESS;

    RtlZeroMemory(&reply, sizeof(reply));
    RtlZeroMemory(&input, sizeof(input));
    input.Signature = ACPI_EVAL_INPUT_BUFFER_SIGNATURE;
    RtlCopyMemory(input.MethodName, "_DSD", sizeof(input.MethodName));

    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inputDescriptor, &input, (ULONG)sizeof(input));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outputDescriptor, reply.Bytes,
                                      (ULONG)sizeof(reply.Bytes));
    WDF_REQUEST_SEND_OPTIONS_INIT(&options, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(
        &options, WDF_REL_TIMEOUT_IN_SEC(NTASI_MCA_ACPI_EVAL_TIMEOUT_SECONDS));

    /* IOCTL_ACPI_EVAL_METHOD uses IRP_MJ_DEVICE_CONTROL. */
    status = WdfIoTargetSendIoctlSynchronously(
        WdfDeviceGetIoTarget(Adapter->Device), NULL, IOCTL_ACPI_EVAL_METHOD,
        &inputDescriptor, &outputDescriptor, &options, &returned);
    if (!NT_SUCCESS(status))
        return STATUS_SUCCESS;
    if (returned < FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument))
        return STATUS_SUCCESS;

    output = (const ACPI_EVAL_OUTPUT_BUFFER *)reply.Bytes;
    if (output->Signature != ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE)
        return STATUS_SUCCESS;
    if (output->Length > returned || output->Length > sizeof(reply.Bytes))
        return STATUS_SUCCESS;
    if (output->Length < FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument))
        return STATUS_SUCCESS;

    soc = AppleMcaAcpiProperty(output, "ntasp,audio-soc-id");
    if (soc == NTASI_MCA_J316S_SOC) {
        if (AppleMcaAcpiProperty(output, "ntasp,mca-shared-gpio-version") != 1u ||
            AppleMcaAcpiProperty(output, "ntasp,mca-ap-gpio-low") != (ULONG)J316S_AP_GPIO_BASE ||
            AppleMcaAcpiProperty(output, "ntasp,mca-ap-gpio-high") != (ULONG)(J316S_AP_GPIO_BASE >> 32) ||
            AppleMcaAcpiProperty(output, "ntasp,mca-nub-gpio-low") != (ULONG)J316S_NUB_GPIO_BASE ||
            AppleMcaAcpiProperty(output, "ntasp,mca-nub-gpio-high") != (ULONG)(J316S_NUB_GPIO_BASE >> 32) ||
            AppleMcaAcpiProperty(output, "ntasp,mca-pmgr-base-low") !=
                (ULONG)NTASI_MCA_J316S_PMGR_BASE ||
            AppleMcaAcpiProperty(output, "ntasp,mca-pmgr-base-high") !=
                (ULONG)(NTASI_MCA_J316S_PMGR_BASE >> 32) ||
            AppleMcaAcpiProperty(output, "ntasp,mca-pmgr-size") !=
                NTASI_MCA_J316S_PMGR_LENGTH ||
            AppleMcaAcpiProperty(output, "ntasp,mca-dart-bank-count") !=
                NTASI_MCA_J316S_DART_BANKS ||
            AppleMcaAcpiProperty(output, "ntasp,mca-dart-bank-stride") !=
                NTASI_MCA_J316S_DART_STRIDE ||
            AppleMcaAcpiProperty(output, "ntasp,mca-dart-stream-admac") !=
                NTASI_MCA_DART_SID_ADMAC ||
            AppleMcaAcpiProperty(output, "ntasp,speaker-sdz-gpio") !=
                NTASI_MCA_J316S_GPIO_SPEAKER_SDZ ||
            AppleMcaAcpiProperty(output, "ntasp,jack-reset-gpio") !=
                NTASI_MCA_J316S_GPIO_NUB_JACK_RESET ||
            AppleMcaAcpiProperty(output, "ntasp,jack-reset-release-high") != 1u ||
            AppleMcaAcpiProperty(output, "ntasp,jack-i2c-address") !=
                NTASI_CS42L84_I2C_ADDRESS ||
            AppleMcaAcpiProperty(output, "ntasp,admac-channel-jack-render") !=
                ntasi_mca_j316s_headphone_render.admac_channel ||
            AppleMcaAcpiProperty(output, "ntasp,admac-channel-jack-capture") !=
                ntasi_mca_j414s_capture[NTASI_MCA_CAPTURE_MIC].admac_channel)
            return STATUS_DEVICE_CONFIGURATION_ERROR;
        Adapter->J316s = TRUE;
    } else if (soc != 0 && soc != 0x6020u) {
        return STATUS_NOT_SUPPORTED;
    } else {
        Adapter->AcpiRenderOptIn =
            (BOOLEAN)(AppleMcaAcpiProperty(output, "ntasp,mca-allow-render") == 1u);
    }
    return STATUS_SUCCESS;
}

static VOID AppleMcaReadRegistryRenderOptIn(PNTASI_MCA_ADAPTER Adapter)
{
    WDFKEY key = NULL;
    ULONG value = 0;
    DECLARE_CONST_UNICODE_STRING(name, L"AllowSpeakerRender");
    NTSTATUS status;

    Adapter->RegistryRenderOptIn = FALSE;

    status = WdfDeviceOpenRegistryKey(Adapter->Device, PLUGPLAY_REGKEY_DEVICE,
                                      KEY_READ, WDF_NO_OBJECT_ATTRIBUTES, &key);
    if (!NT_SUCCESS(status))
        return;

    status = WdfRegistryQueryULong(key, &name, &value);
    if (NT_SUCCESS(status) && value == 1)
        Adapter->RegistryRenderOptIn = TRUE;

    WdfRegistryClose(key);
}

/* ------------------------------------------------------------- bring-up */

static VOID AppleMcaReadAdmacIdentity(PNTASI_MCA_ADAPTER Adapter)
{
    PVOID admac = Adapter->Mapped[NTASI_MCA_RES_ADMAC];

    if (admac == NULL)
        return;

    Adapter->Telemetry.AdmacImprint = AppleMcaRead32(admac, NTASI_ADMAC_REG_IMPRINT);
    Adapter->Telemetry.AdmacTxSramSize =
        AppleMcaRead32(admac, NTASI_ADMAC_REG_TX_SRAM_SIZE);
    Adapter->Telemetry.AdmacRxSramSize =
        AppleMcaRead32(admac, NTASI_ADMAC_REG_RX_SRAM_SIZE);
}

/* ------------------------------------------------------ the capture timer */

/*
 * The whole capture path is polled.  Every AIC line this subsystem owns --
 * MCA clusters 1211-1213, ADMAC 1218, i2c 1220/1222 -- is above 1019 and is
 * therefore illegal as a GSIV under the GIC carrier, so connecting an interrupt
 * would first require CSRT ALI2 translation entries that do not exist yet.  See
 * README.md, "No interrupt by design", and the report accompanying this driver
 * for the exact aliases requested.
 *
 * Ordering: CaptureLock is taken here and the sense drain calls into
 * AppleMcaSpeakerSafety, which takes HwLock.  Nothing that holds HwLock reaches
 * back into the capture path, so the order CaptureLock -> HwLock is total.
 */
/* Called by the passive jack worker with JackLock. Save changes only.
 * No sample data, DMA addresses or writes from the refill callback. */
static VOID AppleMcaRecordHeadphoneState(PNTASI_MCA_ADAPTER Adapter)
{
    DECLARE_CONST_UNICODE_STRING(name, L"AppleMcaHeadphoneState");
    DECLARE_CONST_UNICODE_STRING(pktName, L"AppleMcaHeadphonePktDiag");
    ULONG report[5];
    ULONG pktDiag[6];
    ULONG flags;
    WDFKEY key;
    NTSTATUS result;

    if (!Adapter->J316s)
        return;
    WdfSpinLockAcquire(Adapter->CaptureLock);
    flags = 1u << 16; /* schema version */
    if (Adapter->JackReady) flags |= 1u;
    if (Adapter->JackTipState == NTASI_CS42L84_PLUG) flags |= 2u;
    if (Adapter->Render.Running) flags |= 4u;
    if (Adapter->Telemetry.RenderPortConnected) flags |= 8u;
    if (Adapter->HeadphoneUnmuted) flags |= 16u;
    if (Adapter->HeadphonePcmSeen) flags |= 32u;
    if (Adapter->Render.Ring.faulted) flags |= 64u;
    if (Adapter->Mic.Running) flags |= 128u;
    report[0] = flags;
    report[1] = (ULONG)Adapter->Telemetry.RenderStatus;
    report[2] = (ULONG)Adapter->Telemetry.RenderPeriodsDone;
    report[3] = Adapter->Telemetry.RenderUnderruns;
    report[4] = Adapter->Telemetry.JackPlugStatus;
    pktDiag[0] = Adapter->HeadphonePktCount;
    pktDiag[1] = Adapter->HeadphonePktSize;
    pktDiag[2] = Adapter->HeadphoneSetPktOk;
    pktDiag[3] = Adapter->HeadphoneSetPktLate;
    pktDiag[4] = Adapter->HeadphoneSetPktOverrun;
    pktDiag[5] = Adapter->HeadphoneSetPktOther;
    WdfSpinLockRelease(Adapter->CaptureLock);
    if (flags == Adapter->LastHeadphoneFlags &&
        report[1] == (ULONG)Adapter->LastHeadphoneStatus) {
        /* Record an allocation even when Run never happened. Only refresh
         * moving packet counters every two seconds while streaming. */
        if (RtlCompareMemory(pktDiag, Adapter->LastHeadphonePacketDiag,
                             sizeof(pktDiag)) == sizeof(pktDiag))
            return;
        if (pktDiag[0] == Adapter->LastHeadphonePacketDiag[0] &&
            pktDiag[1] == Adapter->LastHeadphonePacketDiag[1] &&
            ++Adapter->HeadphoneReportTicks < 20u)
            return;
    }

    result = WdfDeviceOpenRegistryKey(Adapter->Device, PLUGPLAY_REGKEY_DEVICE,
                                     KEY_WRITE, WDF_NO_OBJECT_ATTRIBUTES, &key);
    if (!NT_SUCCESS(result))
        return;
    result = WdfRegistryAssignValue(key, &name, REG_BINARY, sizeof(report), report);
    if (NT_SUCCESS(result))
        result = WdfRegistryAssignValue(key, &pktName, REG_BINARY, sizeof(pktDiag), pktDiag);
    WdfRegistryClose(key);
    if (NT_SUCCESS(result)) {
        Adapter->HeadphoneReportTicks = 0;
        RtlCopyMemory(Adapter->LastHeadphonePacketDiag, pktDiag, sizeof(pktDiag));
        Adapter->LastHeadphoneFlags = flags;
        Adapter->LastHeadphoneStatus = (NTSTATUS)report[1];
    }
}

static VOID AppleMcaJackPollWork(WDFWORKITEM WorkItem)
{
    PNTASI_MCA_ADAPTER adapter = AppleMcaAdapterFromDevice(
        (WDFDEVICE)WdfWorkItemGetParentObject(WorkItem));

    if (adapter != NULL) {
        UCHAR tip;
        UCHAR headset;
        BOOLEAN ready;
        BOOLEAN changed;

        WdfWaitLockAcquire(adapter->JackLock, NULL);
        tip = adapter->JackTipState;
        headset = adapter->JackHeadsetType;
        ready = adapter->JackReady;
        AppleMcaJackPoll(adapter);
        AppleMcaRecordHeadphoneState(adapter);
        changed = (BOOLEAN)(tip != adapter->JackTipState ||
                             headset != adapter->JackHeadsetType ||
                             ready != adapter->JackReady);
        WdfWaitLockRelease(adapter->JackLock);
        if (changed)
            AppleMcaAcxNotifyJackState(adapter);
    }
}

static VOID AppleMcaCaptureTimerFunc(WDFTIMER Timer)
{
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(Timer);
    PNTASI_MCA_ADAPTER adapter = AppleMcaAdapterFromDevice(device);

    if (adapter == NULL) {
        return;
    }

    WdfSpinLockAcquire(adapter->CaptureLock);
    AppleMcaSenseDrainLocked(adapter);
    /*
     * Render refill AFTER the sense drain, not before.  The block just
     * submitted has already updated the supervisor's verdict, so the
     * authorisation the refill mints is at most one tick old; the other order
     * would authorise a period against a verdict computed a tick ago.
     */
    AppleMcaRenderRefillLocked(adapter);
    AppleMcaJackDrainLocked(adapter);
    WdfSpinLockRelease(adapter->CaptureLock);

    if (adapter->J316s && ++adapter->JackPollTicks >= (100u / NTASI_MCA_HEADPHONE_TIMER_MS)) {
        adapter->JackPollTicks = 0;
        WdfWorkItemEnqueue(adapter->JackPollWork);
    }
}

static NTSTATUS AppleMcaStartCaptureTimer(PNTASI_MCA_ADAPTER Adapter)
{
    WDF_TIMER_CONFIG config;
    WDF_OBJECT_ATTRIBUTES attributes;
    ULONG periodMs = Adapter->J316s ? NTASI_MCA_HEADPHONE_TIMER_MS
                                    : NTASI_MCA_CAPTURE_TIMER_MS;
    NTSTATUS status;

    if (Adapter->CaptureTimer != NULL) {
        (VOID)WdfTimerStart(Adapter->CaptureTimer,
                            WDF_REL_TIMEOUT_IN_MS(periodMs));
        return STATUS_SUCCESS;
    }

    WDF_TIMER_CONFIG_INIT_PERIODIC(&config, AppleMcaCaptureTimerFunc,
                                   periodMs);
    config.AutomaticSerialization = FALSE;
    if (Adapter->J316s) {
        config.UseHighResolutionTimer = WdfTrue;
    }
    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = Adapter->Device;

    status = WdfTimerCreate(&config, &attributes, &Adapter->CaptureTimer);
    if (!NT_SUCCESS(status)) {
        Adapter->CaptureTimer = NULL;
        return status;
    }

    (VOID)WdfTimerStart(Adapter->CaptureTimer,
                        WDF_REL_TIMEOUT_IN_MS(periodMs));
    return STATUS_SUCCESS;
}

/*
 * Bring up everything the capture paths need, in dependency order, and treat
 * every step as optional: a machine whose SSDT predates the capture windows,
 * or whose SIO DART is already owned, must still complete PrepareHardware with
 * its bring-up telemetry intact.  What is NOT optional is the consequence --
 * without the sense capture the thermal supervisor never arms, and without an
 * armed supervisor no output path can ever open.
 */
static VOID AppleMcaStartCapture(PNTASI_MCA_ADAPTER Adapter)
{
    if (!Adapter->CaptureResourcesPresent) {
        return;
    }

    if (!NT_SUCCESS(AppleMcaDmaStart(Adapter)) && !Adapter->J316s) {
        return;
    }

    /* J316s uses the jack only until it has its own I/V calibration. */
    if (!Adapter->J316s)
        (VOID)AppleMcaSenseStart(Adapter);

    /* Then the jack.  A codec that does not answer costs the microphone
     * endpoint and nothing else. */
    (VOID)AppleMcaJackStart(Adapter);

    if (!NT_SUCCESS(AppleMcaStartCaptureTimer(Adapter))) {
        AppleMcaSenseStop(Adapter);
        AppleMcaJackStop(Adapter);
        return;
    }

    /* Circuits are device-scoped and survive a power transition; only the
     * streams and the hardware behind them are torn down and rebuilt.  Guarded
     * so a resume does not publish a second microphone. */
    if (Adapter->JackReady && Adapter->DartInstalled && Adapter->AcxCircuit == NULL) {
        (VOID)AppleMcaAcxCreateCaptureCircuit(Adapter);
    }

    /*
     * Take the amplifiers out of SHUTDOWN into MUTE with I/V sense powered up.
     *
     * This makes no sound and it is what turns the thermal model from
     * something running on zeros into something running on measurements.  Done
     * after the sense capture is started so the first real samples have
     * somewhere to land, and unconditionally -- the measurement is worth
     * having whether or not anybody has opted into output.
     */
    if (Adapter->Telemetry.AmpsInitialised) {
        (VOID)AppleMcaAmpSenseArmAll(Adapter);
    }

    /*
     * The speaker endpoint, last, and only when both opt-ins are present.
     * AppleMcaAcxCreateRenderCircuit() returns success without publishing
     * anything when they are not, which is the shipped configuration.
     */
    if (Adapter->AcxRenderCircuit == NULL) {
        (VOID)AppleMcaAcxCreateRenderCircuit(Adapter);
    }
    if (Adapter->J316s)
        AppleMcaAcxNotifyJackState(Adapter);
}

static VOID AppleMcaStopCapture(PNTASI_MCA_ADAPTER Adapter)
{
    if (Adapter->CaptureTimer != NULL) {
        (VOID)WdfTimerStop(Adapter->CaptureTimer, TRUE);
    }
    if (Adapter->J316s)
        WdfWorkItemFlush(Adapter->JackPollWork);
    /* Render first: it is the only thing here that can be driving anything,
     * and the sense capture it depends on is stopped immediately below. */
    AppleMcaRenderStop(Adapter);
    AppleMcaJackStop(Adapter);
    AppleMcaSenseStop(Adapter);
    AppleMcaDmaStop(Adapter);
}

static NTSTATUS AppleMcaBringUpHardware(PNTASI_MCA_ADAPTER adapter);

NTSTATUS AppleMcaEvtPrepareHardware(WDFDEVICE Device, WDFCMRESLIST ResourcesRaw,
                                    WDFCMRESLIST ResourcesTranslated)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;
    NTSTATUS status;

    UNREFERENCED_PARAMETER(ResourcesRaw);

    status = AppleMcaReadAcpiProfile(adapter);
    if (NT_SUCCESS(status))
        status = AppleMcaMapResources(adapter, ResourcesTranslated);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        AppleMcaPublishRegistryTelemetry(adapter);
        AppleMcaUnmapResources(adapter);
        return status;
    }
    adapter->RenderPermitted = (BOOLEAN)(adapter->AcpiRenderOptIn &&
                                         adapter->RegistryRenderOptIn);
    adapter->Telemetry.RenderPermitted = adapter->RenderPermitted;

    /*
     * Start the voice-coil thermal supervisor BEFORE anything is powered.  It
     * comes up closed and latched-closed-on-fault, so from this point on there
     * is no window in which the amplifiers could be driven without protection,
     * not even a failed-part-way-through start.  If the watchdog timer cannot
     * be created, the supervisor panics and render stays impossible.
     */
    if (!adapter->J316s) {
        status = AppleMcaSafetyStart(adapter);
        if (!NT_SUCCESS(status)) {
            adapter->Telemetry.LastError = status;
            AppleMcaPublishRegistryTelemetry(adapter);
            return status;
        }
    }

    status = AppleMcaBringUpHardware(adapter);
    if (!NT_SUCCESS(status)) {
        /*
         * Keep the windows mapped on failure so the telemetry IOCTL can still
         * be served: a failed start whose evidence is unreadable is a wasted
         * boot.  ReleaseHardware unmaps.
         */
        AppleMcaPublishRegistryTelemetry(adapter);
        return status;
    }

    /*
     * The capture paths.  The supervisor is still not armed at this point and
     * cannot be: arming requires NTASI_SPKSAFE_ARM_MIN_BLOCKS of I/V sense
     * blocks, which only start arriving once the ring is running and the poll
     * timer has drained it a few times.  A driver that reaches this line has
     * initialised every amplifier and can make no sound whatsoever, and that
     * stays true whether or not any of the following succeeds.
     */
    AppleMcaStartCapture(adapter);
    AppleMcaPublishRegistryTelemetry(adapter);
    return STATUS_SUCCESS;
}

/*
 * Everything between "the windows are mapped" and "the amplifiers are
 * initialised and silent".
 *
 * Split out of PrepareHardware because a D0 transition has to do all of it
 * again: leaving D0 drops the shared SDZ line, and a TAS2764 loses every
 * register across that.  Replaying an amplifier register cache would be the
 * other option and is worse -- the cache would be the only record of what the
 * clamps were, and the whole design of AppleTas2764Core is that the clamps are
 * rebuilt from the compiled constants every time.
 */
static NTSTATUS AppleMcaBringUpHardware(PNTASI_MCA_ADAPTER adapter)
{
    NTSTATUS status;

    /* Cluster count comes from the mapped window, exactly as mca.c derives it. */
    adapter->ClusterCount =
        ntasi_mca_cluster_count(adapter->MappedLength[NTASI_MCA_RES_MCA_CLUSTERS]);
    adapter->Telemetry.ClusterCount = adapter->ClusterCount;
    if (adapter->ClusterCount == 0 || adapter->ClusterCount > NTASI_MCA_MAX_CLUSTERS) {
        status = STATUS_DEVICE_CONFIGURATION_ERROR;
        adapter->Telemetry.LastError = status;
        goto fail;
    }

    ntasi_nco_compute_tables(&adapter->NcoTables);

    if (adapter->J316s) {
        status = AppleMcaGpioSetOutput(adapter, NTASI_MCA_J316S_GPIO_SPEAKER_SDZ,
                                       FALSE);
        if (!NT_SUCCESS(status))
            goto fail;
    }

    /*
     * Step 2 of the hardware test order: the parent power chain.  ps_mca0..3 are
     * deliberately excluded here; they are raised per-cluster after their NCO is
     * running, because they carry apple,externally-clocked.
     */
    status = AppleMcaPowerUpChain(adapter);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        goto fail;
    }

    /* Step 4: ADMAC identity proves the block is powered and mapped. */
    AppleMcaReadAdmacIdentity(adapter);

    /*
     * Step 3: the clock muxes.  Fail-open by design -- the ADT window address is
     * not derivable, so absence is recorded rather than treated as fatal, and
     * the cluster read-backs below tell us whether it mattered.
     */
    status = AppleMcaProgramClkMuxes(adapter);
    if (adapter->J316s) {
        if (!NT_SUCCESS(status)) {
            AppleMcaPowerDownChain(adapter);
            goto fail;
        }
        adapter->HardwareReady = TRUE;
        return STATUS_SUCCESS;
    }

    /* Step 7: NCO + cluster configuration for the two speaker clusters. */
    status = AppleMcaConfigureSpeakerLink(adapter, NTASI_MCA_DEFAULT_RATE,
                                          NTASI_MCA_DEFAULT_BITS);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        goto fail_power;
    }

    /* Step 5: raise SDZ and see which amplifiers answer on I2C. */
    status = AppleMcaAmpProbeAll(adapter);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        goto fail_power;
    }

    /* Step 6: full amp init with the clamps, leaving every part in SHUTDOWN. */
    status = AppleMcaAmpInitAll(adapter);
    if (!NT_SUCCESS(status)) {
        adapter->Telemetry.LastError = status;
        goto fail_amps;
    }

    adapter->HardwareReady = TRUE;

    AppleMcaSafetyPollAmps(adapter);
    return STATUS_SUCCESS;

fail_amps:
    AppleMcaAmpShutdownAll(adapter);
fail_power:
    AppleMcaClusterDisableClocks(adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_LEFT);
    AppleMcaClusterDisableClocks(adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_RIGHT);
    AppleMcaPowerDownChain(adapter);
fail:
    adapter->Telemetry.LastError = status;
    return status;
}

static VOID AppleMcaPowerDownHardware(PNTASI_MCA_ADAPTER Adapter)
{
    if (!Adapter->HardwareReady)
        return;

    if (!Adapter->J316s) {
        AppleMcaAmpShutdownAll(Adapter);
        AppleMcaClusterDisableClocks(Adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_LEFT);
        AppleMcaClusterDisableClocks(Adapter, NTASI_MCA_J414S_SPEAKER_CLUSTER_RIGHT);
    } else {
        (VOID)AppleMcaGpioSetOutput(Adapter, NTASI_MCA_J316S_GPIO_SPEAKER_SDZ, FALSE);
    }
    AppleMcaPowerDownChain(Adapter);
    Adapter->HardwareReady = FALSE;
}

NTSTATUS AppleMcaEvtReleaseHardware(WDFDEVICE Device, WDFCMRESLIST ResourcesTranslated)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;

    UNREFERENCED_PARAMETER(ResourcesTranslated);

    /* Capture first: the DART domain must come down before the windows it was
     * programmed through are unmapped, and no ADMAC channel may still be
     * running when the arena is freed. */
    AppleMcaStopCapture(adapter);

    if (!adapter->J316s)
        AppleMcaSafetyStop(adapter);
    AppleMcaPowerDownHardware(adapter);

    AppleMcaUnmapResources(adapter);
    return STATUS_SUCCESS;
}

NTSTATUS AppleMcaEvtD0Entry(WDFDEVICE Device, WDF_POWER_DEVICE_STATE PreviousState)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;
    NTSTATUS status;

    /* The first entry after PrepareHardware has nothing to do: PrepareHardware
     * has just done all of it. */
    if (PreviousState == WdfPowerDeviceD0 || adapter->HardwareReady) {
        return STATUS_SUCCESS;
    }

    /*
     * Coming back from D1/D2/D3.  D0Exit dropped SDZ, so every amplifier has
     * lost every register including its clamps, and the whole bring-up runs
     * again rather than replaying a cache.  Rebuilding the clamps from the
     * compiled constants is the entire design of AppleTas2764Core; a cache
     * would make itself the record of what they were.
     *
     * AppleMcaSafetyStart re-initialises the supervisor, which clears a
     * latched trip.  That is correct here and only here: a D3 transition tore
     * the amplifiers down to no power and built them back up, so a latch from
     * the previous power cycle describes hardware that no longer exists.  The
     * supervisor comes back assuming the voice coils are hot, as it always
     * does.
     */
    if (!adapter->J316s) {
        status = AppleMcaSafetyStart(adapter);
        if (!NT_SUCCESS(status)) {
            adapter->Telemetry.LastError = status;
            AppleMcaPublishRegistryTelemetry(adapter);
            return status;
        }
    }

    status = AppleMcaBringUpHardware(adapter);
    if (!NT_SUCCESS(status)) {
        AppleMcaPublishRegistryTelemetry(adapter);
        return status;
    }

    AppleMcaStartCapture(adapter);
    AppleMcaPublishRegistryTelemetry(adapter);
    return STATUS_SUCCESS;
}

NTSTATUS AppleMcaEvtD0Exit(WDFDEVICE Device, WDF_POWER_DEVICE_STATE TargetState)
{
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(Device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;

    UNREFERENCED_PARAMETER(TargetState);

    /*
     * Leaving D0 with the amplifiers driven would leave a DMA engine writing
     * into a suspending SoC and six amplifiers holding whatever the last frame
     * was.  Everything comes down, in the same order the stop paths use:
     * render (which mutes the amplifiers while the clock is still running),
     * then the capture streams, then the amplifiers to SHUTDOWN and SDZ low.
     */
    AppleMcaStopCapture(adapter);

    AppleMcaPowerDownHardware(adapter);

    /*
     * The supervisor has to earn its arming again from live sense blocks after
     * a resume.  Clearing this here rather than in D0Entry means a resume that
     * fails part-way through still cannot leave a stale "armed" behind it.
     */
    adapter->SafetyArmed = FALSE;
    adapter->SenseBlocksSubmitted = 0;
    adapter->Telemetry.SafetyArmed = FALSE;
    adapter->Telemetry.AmpsSenseArmed = FALSE;
    adapter->Telemetry.AmpsOutputActive = FALSE;
    return STATUS_SUCCESS;
}

/* ---------------------------------------------------------------- IOCTL */

VOID AppleMcaEvtIoDeviceControl(WDFQUEUE Queue, WDFREQUEST Request, size_t OutputLength,
                                size_t InputLength, ULONG IoControlCode)
{
    WDFDEVICE device = WdfIoQueueGetDevice(Queue);
    PNTASI_MCA_DEVICE_CONTEXT ctx = AppleMcaGetContext(device);
    PNTASI_MCA_ADAPTER adapter = &ctx->Adapter;
    NTSTATUS status = STATUS_INVALID_DEVICE_REQUEST;
    size_t written = 0;

    UNREFERENCED_PARAMETER(InputLength);

    switch (IoControlCode) {
    case IOCTL_NTASI_MCA_REFRESH_AMP_STATE:
    case IOCTL_NTASI_MCA_GET_TELEMETRY: {
        PNTASI_MCA_TELEMETRY_REPORT report = NULL;

        if (OutputLength < sizeof(*report)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*report), (PVOID *)&report,
                                                NULL);
        if (!NT_SUCCESS(status))
            break;

        if (IoControlCode == IOCTL_NTASI_MCA_REFRESH_AMP_STATE && adapter->HardwareReady) {
            WdfSpinLockAcquire(adapter->HwLock);
            /*
             * Re-read only the volatile registers.  This is a pure read: no
             * amplifier state is changed, and there is no code path from here
             * to PWR_CTRL or DVC.
             */
            {
                unsigned int i;

                for (i = 0; i < NTASI_TAS2764_J414S_AMP_COUNT; i++) {
                    const struct ntasi_tas2764_amp_desc *amp =
                        &ntasi_tas2764_j414s_amps[i];
                    PVOID bus = (amp->bus_index == 1)
                                    ? adapter->Mapped[NTASI_MCA_RES_I2C1]
                                    : adapter->Mapped[NTASI_MCA_RES_I2C3];

                    if (bus == NULL || (adapter->Telemetry.AmpProbeMask & (1u << i)) == 0)
                        continue;

                    (VOID)AppleMcaI2cReadReg(bus, amp->i2c_addr, NTASI_TAS2764_REG_TEMP,
                                             &adapter->Telemetry.AmpTemp[i]);
                    (VOID)AppleMcaI2cReadReg(bus, amp->i2c_addr,
                                             NTASI_TAS2764_REG_INT_LTCH0,
                                             &adapter->Telemetry.AmpLatchedFault[i]);
                }
            }
            WdfSpinLockRelease(adapter->HwLock);
        }

        AppleMcaFillTelemetryReport(adapter, report);
        written = sizeof(*report);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_GET_SAFETY_POSTURE: {
        PNTASI_MCA_SAFETY_POSTURE posture = NULL;

        if (OutputLength < sizeof(*posture)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*posture),
                                                (PVOID *)&posture, NULL);
        if (!NT_SUCCESS(status))
            break;

        AppleMcaFillSafetyPosture(adapter, posture);
        written = sizeof(*posture);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_ARM_RENDER_SNAPSHOT: {
        PNTASI_MCA_RENDER_SNAPSHOT snapshot = NULL;

        if (OutputLength < sizeof(*snapshot)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*snapshot),
                                                (PVOID *)&snapshot, NULL);
        if (!NT_SUCCESS(status))
            break;

        if (adapter->RenderSnapshot == NULL) {
            status = STATUS_DEVICE_NOT_READY;
            break;
        }

        /*
         * Arming invalidates the previous capture before it requests the next
         * one, so a caller that arms and reads without waiting cannot mistake
         * a stale period for a fresh one.  Under CaptureLock because the
         * refill is the other writer of these two fields.
         */
        WdfSpinLockAcquire(adapter->CaptureLock);
        adapter->RenderSnapshot->Valid = 0;
        adapter->RenderSnapshotArmed = TRUE;
        RtlCopyMemory(snapshot, adapter->RenderSnapshot, sizeof(*snapshot));
        WdfSpinLockRelease(adapter->CaptureLock);
        written = sizeof(*snapshot);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_GET_RENDER_SNAPSHOT: {
        PNTASI_MCA_RENDER_SNAPSHOT snapshot = NULL;

        if (OutputLength < sizeof(*snapshot)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*snapshot),
                                                (PVOID *)&snapshot, NULL);
        if (!NT_SUCCESS(status))
            break;

        if (adapter->RenderSnapshot == NULL) {
            status = STATUS_DEVICE_NOT_READY;
            break;
        }

        /*
         * Under CaptureLock, which is the other writer.  It costs the refill a
         * 12 KiB copy at DISPATCH_LEVEL -- around two microseconds, against a
         * 10 ms tick -- and it is the difference between a reader that always
         * sees one whole period and one that can catch a capture halfway
         * through and read a frame from each of two.  A lock-free flag would
         * have to be a full seqlock with a retry loop to say as much.
         */
        WdfSpinLockAcquire(adapter->CaptureLock);
        RtlCopyMemory(snapshot, adapter->RenderSnapshot, sizeof(*snapshot));
        WdfSpinLockRelease(adapter->CaptureLock);
        written = sizeof(*snapshot);
        status = STATUS_SUCCESS;
        break;
    }

    case IOCTL_NTASI_MCA_GET_CAPTURE_STATE: {
        PNTASI_MCA_CAPTURE_REPORT report = NULL;

        if (OutputLength < sizeof(*report)) {
            status = STATUS_BUFFER_TOO_SMALL;
            break;
        }

        status = WdfRequestRetrieveOutputBuffer(Request, sizeof(*report),
                                                (PVOID *)&report, NULL);
        if (!NT_SUCCESS(status))
            break;

        WdfSpinLockAcquire(adapter->CaptureLock);
        AppleMcaFillCaptureReport(adapter, report);
        WdfSpinLockRelease(adapter->CaptureLock);
        written = sizeof(*report);
        status = STATUS_SUCCESS;
        break;
    }

    default:
        break;
    }

    WdfRequestCompleteWithInformation(Request, status, written);
}

/* ---------------------------------------------------------------- PnP */

NTSTATUS AppleMcaEvtDeviceAdd(WDFDRIVER Driver, PWDFDEVICE_INIT DeviceInit)
{
    WDF_PNPPOWER_EVENT_CALLBACKS pnp;
    WDF_OBJECT_ATTRIBUTES attributes;
    WDF_IO_QUEUE_CONFIG queueConfig;
    WDFDEVICE device = NULL;
    WDFQUEUE queue = NULL;
    PNTASI_MCA_DEVICE_CONTEXT ctx;
    NTSTATUS status;

    UNREFERENCED_PARAMETER(Driver);

    /*
     * ACX must be told about the device init BEFORE WdfDeviceCreate.  Doing it
     * afterwards is the classic ACX mistake and produces a device that
     * enumerates cleanly and has no audio endpoint anywhere.
     */
    status = AppleMcaAcxPrepareDeviceInit(DeviceInit);
    if (!NT_SUCCESS(status))
        return status;

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnp);
    pnp.EvtDevicePrepareHardware = AppleMcaEvtPrepareHardware;
    pnp.EvtDeviceReleaseHardware = AppleMcaEvtReleaseHardware;
    pnp.EvtDeviceD0Entry = AppleMcaEvtD0Entry;
    pnp.EvtDeviceD0Exit = AppleMcaEvtD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &pnp);

    WdfDeviceInitSetIoType(DeviceInit, WdfDeviceIoBuffered);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&attributes, NTASI_MCA_DEVICE_CONTEXT);
    status = WdfDeviceCreate(&DeviceInit, &attributes, &device);
    if (!NT_SUCCESS(status))
        return status;

    ctx = AppleMcaGetContext(device);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->Adapter.Device = device;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;
    status = WdfSpinLockCreate(&attributes, &ctx->Adapter.HwLock);
    if (!NT_SUCCESS(status))
        return status;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;
    status = WdfSpinLockCreate(&attributes, &ctx->Adapter.CaptureLock);
    if (!NT_SUCCESS(status))
        return status;

    WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
    attributes.ParentObject = device;
    status = WdfWaitLockCreate(&attributes, &ctx->Adapter.JackLock);
    if (!NT_SUCCESS(status))
        return status;
    {
        WDF_WORKITEM_CONFIG workConfig;

        WDF_WORKITEM_CONFIG_INIT(&workConfig, AppleMcaJackPollWork);
        workConfig.AutomaticSerialization = FALSE;
        status = WdfWorkItemCreate(&workConfig, &attributes, &ctx->Adapter.JackPollWork);
        if (!NT_SUCCESS(status))
            return status;
    }

    status = AppleMcaAcxInitializeDevice(&ctx->Adapter);
    if (!NT_SUCCESS(status))
        return status;

    /*
     * The render snapshot buffer, allocated once here because the refill that
     * fills it runs at DISPATCH_LEVEL and cannot allocate.  Parented to the
     * device so WDF frees it on removal; there is no other owner and no
     * teardown path that would otherwise remember to.
     *
     * Its absence is not fatal: it costs the phase-1 evidence IOCTLs, which
     * then report STATUS_DEVICE_NOT_READY, and nothing else.
     */
    {
        WDFMEMORY snapshotMemory = NULL;
        PVOID snapshot = NULL;

        WDF_OBJECT_ATTRIBUTES_INIT(&attributes);
        attributes.ParentObject = device;
        if (NT_SUCCESS(WdfMemoryCreate(&attributes, NonPagedPoolNx,
                                       NTASI_MCA_POOL_TAG,
                                       sizeof(NTASI_MCA_RENDER_SNAPSHOT),
                                       &snapshotMemory, &snapshot))) {
            RtlZeroMemory(snapshot, sizeof(NTASI_MCA_RENDER_SNAPSHOT));
            ctx->Adapter.RenderSnapshot = (PNTASI_MCA_RENDER_SNAPSHOT)snapshot;
            ctx->Adapter.RenderSnapshot->Version =
                NTASI_MCA_RENDER_SNAPSHOT_VERSION;
            ctx->Adapter.RenderSnapshot->Size =
                sizeof(NTASI_MCA_RENDER_SNAPSHOT);
            ctx->Adapter.RenderSnapshot->Phase = (ULONG)NTASI_MCA_RENDER_PHASE;
            ctx->Adapter.RenderSnapshot->Channels =
                NTASI_MCA_RENDER_SNAPSHOT_CHANNELS;
        }
    }
    ctx->Adapter.Telemetry.RenderPhase = (UCHAR)NTASI_MCA_RENDER_PHASE;

    /*
     * Evaluate both halves of the render gate now, so the safety-posture IOCTL
     * reports the truth even if PrepareHardware later fails.  Both default to
     * FALSE and the AND of them is the only thing that could ever permit output.
     */
    AppleMcaReadRegistryRenderOptIn(&ctx->Adapter);

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&queueConfig, WdfIoQueueDispatchSequential);
    queueConfig.EvtIoDeviceControl = AppleMcaEvtIoDeviceControl;
    status = WdfIoQueueCreate(device, &queueConfig, WDF_NO_OBJECT_ATTRIBUTES, &queue);
    if (!NT_SUCCESS(status))
        return status;

    status = WdfDeviceCreateDeviceInterface(device, &GUID_DEVINTERFACE_APPLE_MCA_AUDIO,
                                            NULL);
    if (!NT_SUCCESS(status))
        return status;

    return STATUS_SUCCESS;
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath)
{
    WDF_DRIVER_CONFIG config;
    ACX_DRIVER_CONFIG acxConfig;
    WDFDRIVER driver = NULL;
    NTSTATUS status;

    WDF_DRIVER_CONFIG_INIT(&config, AppleMcaEvtDeviceAdd);
    status = WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES,
                             &config, &driver);
    if (!NT_SUCCESS(status))
        return status;

    /* Bind to the audio class extension.  Without this every Acx* call
     * dereferences a null function table. */
    ACX_DRIVER_CONFIG_INIT(&acxConfig);
    return AcxDriverInitialize(driver, &acxConfig);
}
