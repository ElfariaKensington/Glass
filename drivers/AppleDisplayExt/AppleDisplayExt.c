/* SPDX-License-Identifier: MIT */
/* Jackson Sparks was here.. */
/*
 * AppleDisplayExt.c -- External DisplayPort (dcpext) KMDF driver for Apple Silicon.
 *
 * Drives an external Display Coprocessor (e.g. dcpext1 on T8142 / J813 Port 1)
 * over RTKit + AFK/EPIC (EP 0x23 disp0-service + EP 0x2a dcpdptx-port-epic:0),
 * coordinating DP Alt Mode PHY/AUX/AUSPLL/DPXBAR state with \Device\AppleTypeC
 * and exposing scanout/mode IOCTLs for the IddCx indirect display driver.
 */

#include <ntddk.h>
#include <wdf.h>
#include <intrin.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "AppleAdtCore.h"
#include "AppleDisplayExtIoctl.h"
#include "../AppleTypeC/AppleTypeCIoctl.h"
#include "../AppleDisplay/AppleDisplayDartPlatform.h"
#include "../AppleRtkit/AppleAscCore.h"
#include "../AppleRtkit/AppleRtkitCore.h"
#include "../AppleRtkit/AppleRtkitRuntimeCore.h"
#include "../AppleRtkit/AppleAfkCore.h"
#include "../AppleRtkit/AppleAfkRuntimeCore.h"
#include "../AppleDcp/AppleDcpRtkitTransportCore.h"
#include "../AppleDcp/AppleDcpAfkTransportCore.h"
#include "../AppleDcp/AppleDcpServiceCore.h"
#include "../AppleDcp/AppleDcpIbootCore.h"
#include "../AppleDcp/AppleDcpIbootRuntimeCore.h"
#include "../AppleDcp/AppleDcpDptxCore.h"

#define DISPEXT_TAG 'txED'

#define DISPEXT_DEFAULT_MBOX_OFF    0x08000u
#define DISPEXT_HW_SOURCE_NONE      0u
#define DISPEXT_HW_SOURCE_PNP       1u
#define DISPEXT_HW_SOURCE_ADT       2u
#define DISPEXT_HW_SOURCE_FALLBACK  3u

/* T8142 (J813) fallback physical addresses when neither PnP _CRS nor live ADT resolves hardware */
#define T8142_DCPEXT0_COPROC_PA     UINT64_C(0x506e00000)
#define T8142_DCPEXT0_COPROC_SIZE   0x10000u
#define T8142_DCPEXT0_MBOX_OFF      DISPEXT_DEFAULT_MBOX_OFF
#define T8142_DART_DCPEXT0_PA       UINT64_C(0x506340000)
#define T8142_DART_DCPEXT0_SIZE     0x20000u
#define T8142_DART_DCPEXT0_SID      23u
#define T8142_DART_DISPEXT0_PA      UINT64_C(0x506300000)
#define T8142_DART_DISPEXT0_SIZE    0x0c000u
#define T8142_DART_DISPEXT0_SID     0u

#define T8142_DCPEXT1_COPROC_PA     UINT64_C(0x3aae00000)
#define T8142_DCPEXT1_COPROC_SIZE   0x10000u
#define T8142_DCPEXT1_MBOX_OFF      DISPEXT_DEFAULT_MBOX_OFF
#define T8142_DART_DCPEXT1_PA       UINT64_C(0x3aa340000)
#define T8142_DART_DCPEXT1_SIZE     0x20000u
#define T8142_DART_DCPEXT1_SID      23u
#define T8142_DART_DISPEXT1_PA      UINT64_C(0x3aa300000)
#define T8142_DART_DISPEXT1_SIZE    0x0c000u
#define T8142_DART_DISPEXT1_SID     0u

#define DISPEXT_EP_SYSTEM           0x20u
#define DISPEXT_EP_IBOOT            0x23u
#define DISPEXT_EP_DPTX_CTRL        0x24u
#define DISPEXT_EP_DPTX             0x2au
#define DISPEXT_EP_REMOTE_ALLOC     0x2du

#define DISPEXT_DART_PAGE_SIZE      0x4000u
#define DISPEXT_OOL_BUF_SIZE        0x4000u
/* Triple-buffered scanout so a rapid animation burst never overwrites a live scanning buffer */
#define DISPEXT_FB_SIZE             (36u * 1024u * 1024u)
#define DISPEXT_FB_COUNT            3u

/* Bringup step markers for telemetry */
#define STEP_NONE                   0u
#define STEP_MAP_MMIO               1u
#define STEP_ATTACH_DARTS           2u
#define STEP_RTKIT_BOOT             3u
#define STEP_START_AFK              4u
#define STEP_DISCOVER_SERVICES      5u
#define STEP_DPTX_CONNECT           6u
#define STEP_DPTX_REQUEST_DISP      7u
#define STEP_DPTX_SET_HPD           8u
#define STEP_IBOOT_SET_POWER        9u
#define STEP_IBOOT_WAIT_HPD         10u
#define STEP_IBOOT_GET_MODES        11u
#define STEP_IBOOT_SET_MODE         12u
#define STEP_ALLOC_FB               13u
#define STEP_INITIAL_SWAP           14u
#define STEP_STREAMING              15u

typedef struct _DISPEXT_DMA_BUF {
    uint8_t  *CpuVa;
    uint64_t *PhysPages;
    size_t    PageCount;
    size_t    Size;
    uint64_t  Iova;
    uint64_t  MappedLength;
    BOOLEAN   Mapped;
} DISPEXT_DMA_BUF;

typedef struct _DISPEXT_CONTEXT {
    WDFDEVICE Device;
    KMUTEX Lock;

    /* PnP _CRS memory descriptors captured in PrepareHardware (optional) */
    PHYSICAL_ADDRESS PnpMemPa[4];
    ULONG            PnpMemLen[4];
    ULONG            PnpMemCount;

    /* Resolved hardware aperture & DART parameters */
    uint64_t CoprocPa;
    uint64_t DcpDartPa;
    uint64_t DispDartPa;
    uint32_t MboxOffset;
    uint32_t DcpDartSid;
    uint32_t DispDartSid;
    BOOLEAN  DcpDartIsT6000;
    BOOLEAN  DispDartIsT6000;
    BOOLEAN  DcpDartIsT8020;
    BOOLEAN  DispDartIsT8020;
    uint32_t ChipId;
    uint32_t HwSource;

    /* Mapped MMIO regions */
    PUCHAR CoprocBase;
    SIZE_T CoprocSize;
    PUCHAR DcpDartBase;
    SIZE_T DcpDartSize;
    PUCHAR DispDartBase;
    SIZE_T DispDartSize;

    /* DART platforms */
    APPLE_DISPLAY_DART_PLATFORM DcpDart;
    APPLE_DISPLAY_DART_PLATFORM DispDart;

    /* RTKit + AFK + iBoot runtimes */
    struct ntasi_asc_transport Asc;
    struct asi_dcp_rtkit_transport Rtkit;
    struct asi_dcp_afk_transport AfkSystem;
    struct asi_dcp_afk_transport AfkIboot;
    struct asi_dcp_afk_transport AfkDptxCtrl;
    struct asi_dcp_afk_transport AfkDptx;
    struct asi_dcp_iboot_runtime Iboot;

    /* Diagnostic RX counters & headers */
    uint32_t SysRxCount;
    uint32_t CtrlRxCount;
    uint32_t DptxRxCount;
    uint64_t FirstDptxHdr;
    uint64_t FirstCtrlHdr;

    /* EP 0x23 iBoot AFKV2 state */
    BOOLEAN  IbootAnnounced;
    BOOLEAN  IbootWireV2;
    uint32_t IbootChannel;
    uint16_t IbootSeq;
    uint8_t  IbootCmdId;
    DISPEXT_DMA_BUF IbootTxBuf;
    DISPEXT_DMA_BUF IbootRxBuf;
    BOOLEAN  IbootReplyReceived;
    uint32_t IbootReplyRetcode;
    uint32_t IbootReplyLen;

    /* EP 0x2a DPTX state */
    BOOLEAN  DptxAnnounced;
    BOOLEAN  DptxWireV2;
    uint32_t DptxChannel;
    uint16_t DptxSeq;
    uint16_t CtrlSeq;
    uint8_t  DptxCmdId;
    DISPEXT_DMA_BUF DptxTxBuf;
    DISPEXT_DMA_BUF DptxRxBuf;
    BOOLEAN  DptxReplyReceived;
    uint32_t DptxReplyRetcode;
    uint32_t DptxReplyLen;
    uint8_t  DptxReplyData[256];

    /* Cached DP link settings */
    uint32_t PortIndex;
    uint32_t LinkRateEnum;    /* ASI_DCPDPTX_LINK_RATE_* */
    uint32_t LinkRateMbps;
    uint32_t ActiveLanes;
    uint32_t MaxLanes;
    uint8_t  DriveVolt[4];
    uint8_t  DrivePre[4];
    BOOLEAN  DownSpread;

    /* Raw timing/color modes from disp0-service */
    uint8_t  RawTimingModes[APPLE_DISPEXT_MAX_MODES][ASI_DCP_TIMING_MODE_SIZE];
    uint32_t TimingModeCount;
    uint8_t  RawColorModes[16][ASI_DCP_COLOR_MODE_SIZE];
    uint32_t ColorModeCount;
    uint32_t ActiveTimingIdx;
    uint32_t ActiveColorIdx;
    uint32_t LayerFmt;
    uint32_t LayerColorspace;
    uint32_t LayerEotf;
    uint32_t UseSetSurface;

    /* Triple-buffered linear BGRA scanout in dart-dispext SID 0 */
    DISPEXT_DMA_BUF Fb[DISPEXT_FB_COUNT];
    ULONGLONG FbSupersededUs[DISPEXT_FB_COUNT];
    uint32_t FrontFb;

    /* Background worker thread */
    PKTHREAD WorkerThread;
    KEVENT   StopEvent;
    KEVENT   ReconnectEvent;
    KEVENT   DisplayWakeEvent;
    volatile LONG Stopping;
    volatile LONG DisplayOff;
    PVOID    DisplayStateHandle;
    BOOLEAN  ParkedForSleep;      /* D0Exit to D3 stopped the worker; D0Entry restarts it */
    BOOLEAN  ParkedForHibernate;  /* D0Exit observed PowerActionHibernate */

    /* Public telemetry snapshot */
    APPLE_DISPEXT_STATUS Status;
} DISPEXT_CONTEXT, *PDISPEXT_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(DISPEXT_CONTEXT, DispExtGetContext)

/* -------------------------------------------------------------------------
 * Helpers: delays, cache maintenance, contiguous 16 KiB DMA allocation
 * ------------------------------------------------------------------------- */

static VOID DispExtSleepMs(_In_ ULONG Milliseconds)
{
    LARGE_INTEGER Interval;
    Interval.QuadPart = -((LONGLONG)Milliseconds * 10000LL);
    KeDelayExecutionThread(KernelMode, FALSE, &Interval);
}

static ULONGLONG DispExtNowMs(VOID)
{
    return (ULONGLONG)KeQueryInterruptTime() / 10000ULL;
}

static ULONGLONG DispExtNowUs(VOID)
{
    ULONG64 Qpc = 0ULL;
    return (ULONGLONG)KeQueryInterruptTimePrecise(&Qpc) / 10ULL;
}

static __forceinline VOID DispExtDrainWriteCombine(VOID)
{
#if defined(_M_ARM64)
    __dsb(_ARM64_BARRIER_SY);
#else
    KeMemoryBarrier();
#endif
}

/* Wait (without holding Ctx->Lock) until Fb[Back] has been off active scanout
 * for at least one full display refresh period after being superseded. Under
 * triple buffering, steady 60/120 Hz pacing incurs zero wait; only bursts that
 * queue 3+ frames inside a single VSync wait briefly to avoid mid-scanout tear. */
static NTSTATUS DispExtWaitBackBufferRetiredLocked(
    _Inout_ PDISPEXT_CONTEXT Ctx,
    _Out_ uint32_t *OutBack)
{
    for (;;) {
        uint32_t Back;
        ULONGLONG SupersededUs;
        ULONGLONG NowUs;
        ULONGLONG FrameUs;
        ULONGLONG SafeRetireUs;

        if (Ctx->Status.State != APPLE_DISPEXT_STATE_STREAMING) {
            return STATUS_DEVICE_NOT_READY;
        }
        Back = (Ctx->FrontFb + 1u) % DISPEXT_FB_COUNT;
        SupersededUs = Ctx->FbSupersededUs[Back];
        if (SupersededUs == 0ULL) {
            *OutBack = Back;
            return STATUS_SUCCESS;
        }
        FrameUs = (Ctx->Status.ActiveFps >= 24u && Ctx->Status.ActiveFps <= 240u)
                      ? (1000000ULL / (ULONGLONG)Ctx->Status.ActiveFps)
                      : 16667ULL;
        SafeRetireUs = FrameUs + 1000ULL;
        NowUs = DispExtNowUs();
        if (NowUs >= SupersededUs && (NowUs - SupersededUs) >= SafeRetireUs) {
            *OutBack = Back;
            return STATUS_SUCCESS;
        }
        {
            ULONGLONG RemUs = (NowUs >= SupersededUs) ? (SafeRetireUs - (NowUs - SupersededUs)) : SafeRetireUs;
            LARGE_INTEGER WaitInt;
            LARGE_INTEGER LockTmo;
            if (RemUs > 25000ULL) RemUs = 25000ULL;
            if (RemUs < 250ULL)   RemUs = 250ULL;
            KeReleaseMutex(&Ctx->Lock, FALSE);
            WaitInt.QuadPart = -((LONGLONG)RemUs * 10LL);
            KeDelayExecutionThread(KernelMode, FALSE, &WaitInt);
            LockTmo.QuadPart = -(5000LL * 10000LL);
            if (KeWaitForSingleObject(&Ctx->Lock, Executive, KernelMode, FALSE, &LockTmo) != STATUS_SUCCESS) {
                return STATUS_DEVICE_BUSY;
            }
        }
    }
}

static uint32_t DispExtRateEnumToMbps(uint32_t RateEnum)
{
    switch (RateEnum) {
    case ASI_DCPDPTX_LINK_RATE_RBR:  return 1620u;
    case ASI_DCPDPTX_LINK_RATE_HBR:  return 2700u;
    case ASI_DCPDPTX_LINK_RATE_HBR2: return 5400u;
    case ASI_DCPDPTX_LINK_RATE_HBR3: return 8100u;
    default:                         return 0u;
    }
}

static uint32_t DispExtMbpsToRateEnum(uint32_t Mbps)
{
    if (Mbps >= 8100u) return ASI_DCPDPTX_LINK_RATE_HBR3;
    if (Mbps >= 5400u) return ASI_DCPDPTX_LINK_RATE_HBR2;
    if (Mbps >= 2700u) return ASI_DCPDPTX_LINK_RATE_HBR;
    if (Mbps >= 1620u) return ASI_DCPDPTX_LINK_RATE_RBR;
    return ASI_DCPDPTX_LINK_RATE_HBR2;
}

static int DispExtAllocContigPages(
    _In_ size_t Size,
    _In_ MEMORY_CACHING_TYPE CacheType,
    _Out_ uint8_t **OutCpuVa,
    _Out_ uint64_t **OutPhysPages,
    _Out_ size_t *OutPageCount,
    _Out_ size_t *OutRoundedSize)
{
    PHYSICAL_ADDRESS Low = { 0 };
    PHYSICAL_ADDRESS High;
    PHYSICAL_ADDRESS Boundary = { 0 };
    size_t Rounded;
    size_t AllocSize;
    size_t Pages;
    uint8_t *RawVa;
    uint8_t *AlignedVa;
    uint64_t *PhysArr;
    uint64_t RawPa;
    uint64_t AlignedPa;
    size_t Offset;
    size_t i;

    High.QuadPart = -1LL;
    Rounded = (Size + DISPEXT_DART_PAGE_SIZE - 1u) & ~((size_t)DISPEXT_DART_PAGE_SIZE - 1u);
    if (Rounded == 0) {
        Rounded = DISPEXT_DART_PAGE_SIZE;
    }
    Pages = Rounded / DISPEXT_DART_PAGE_SIZE;
    /* Over-allocate by 16 KiB so we can always align physical address to 16 KiB DART page boundary */
    AllocSize = Rounded + DISPEXT_DART_PAGE_SIZE;

    RawVa = (uint8_t *)MmAllocateContiguousMemorySpecifyCache(
        AllocSize, Low, High, Boundary, CacheType);
    if (RawVa == NULL) {
        return -1;
    }
    RtlZeroMemory(RawVa, AllocSize);

    RawPa = (uint64_t)MmGetPhysicalAddress(RawVa).QuadPart;
    AlignedPa = (RawPa + DISPEXT_DART_PAGE_SIZE - 1u) & ~((uint64_t)DISPEXT_DART_PAGE_SIZE - 1u);
    Offset = (size_t)(AlignedPa - RawPa);
    AlignedVa = RawVa + Offset;

    /* Store RawVa at PhysArr[Pages] so Free can recover it if needed */
    PhysArr = (uint64_t *)ExAllocatePool2(
        POOL_FLAG_NON_PAGED, (Pages + 1u) * sizeof(uint64_t), DISPEXT_TAG);
    if (PhysArr == NULL) {
        MmFreeContiguousMemory(RawVa);
        return -1;
    }

    for (i = 0; i < Pages; i++) {
        PhysArr[i] = AlignedPa + (uint64_t)i * DISPEXT_DART_PAGE_SIZE;
    }
    PhysArr[Pages] = (uint64_t)(uintptr_t)RawVa;

    *OutCpuVa = AlignedVa;
    *OutPhysPages = PhysArr;
    *OutPageCount = Pages;
    *OutRoundedSize = Rounded;
    return 0;
}

static VOID DispExtFreeContigPages(
    _In_opt_ uint8_t *CpuVa,
    _In_opt_ uint64_t *PhysPages,
    _In_ size_t PageCount)
{
    uint8_t *RawVa = CpuVa;
    if (PhysPages != NULL) {
        if (PageCount > 0 && PhysPages[PageCount] != 0) {
            RawVa = (uint8_t *)(uintptr_t)PhysPages[PageCount];
        }
        ExFreePoolWithTag(PhysPages, DISPEXT_TAG);
    }
    if (RawVa != NULL) {
        MmFreeContiguousMemory(RawVa);
    }
}

static NTSTATUS DispExtAllocAndMapDmaBuf(
    _Inout_ struct ntasi_dart_handoff_runtime *Dart,
    _In_ size_t Size,
    _In_ MEMORY_CACHING_TYPE CacheType,
    _Inout_ DISPEXT_DMA_BUF *Buf)
{
    int rc;
    if (Buf->CpuVa != NULL && Buf->PhysPages != NULL && Buf->Size >= Size) {
        /* Reuse backing pages kept across cold S4 sleep instead of leaking them. */
        if (Buf->Mapped)
            return STATUS_SUCCESS;
        RtlZeroMemory(Buf->CpuVa, Buf->Size);
        rc = ntasi_dart_handoff_map_pages(
            Dart, Buf->PhysPages, Buf->PageCount, &Buf->Iova);
        if (rc != 0) {
            Buf->Iova = 0u;
            Buf->MappedLength = 0u;
            return STATUS_UNSUCCESSFUL;
        }
        Buf->MappedLength = Buf->Size;
        Buf->Mapped = TRUE;
        return STATUS_SUCCESS;
    }
    RtlZeroMemory(Buf, sizeof(*Buf));
    if (DispExtAllocContigPages(Size, CacheType, &Buf->CpuVa, &Buf->PhysPages,
                                &Buf->PageCount, &Buf->Size) != 0) {
        return STATUS_INSUFFICIENT_RESOURCES;
    }
    rc = ntasi_dart_handoff_map_pages(
        Dart, Buf->PhysPages, Buf->PageCount, &Buf->Iova);
    Buf->MappedLength = Buf->Size;
    if (rc != 0) {
        DispExtFreeContigPages(Buf->CpuVa, Buf->PhysPages, Buf->PageCount);
        RtlZeroMemory(Buf, sizeof(*Buf));
        return STATUS_UNSUCCESSFUL;
    }
    Buf->Mapped = TRUE;
    return STATUS_SUCCESS;
}

/* -------------------------------------------------------------------------
 * Kernel-to-kernel IOCTL client for \Device\AppleTypeC
 * ------------------------------------------------------------------------- */

static NTSTATUS DispExtCallTypeCIoctl(
    _In_ ULONG IoControlCode,
    _In_reads_bytes_opt_(InLen) PVOID InBuf,
    _In_ ULONG InLen,
    _Out_writes_bytes_opt_(OutLen) PVOID OutBuf,
    _In_ ULONG OutLen)
{
    UNICODE_STRING Name;
    OBJECT_ATTRIBUTES Attr;
    IO_STATUS_BLOCK Iosb;
    HANDLE Handle = NULL;
    NTSTATUS Status;

    RtlInitUnicodeString(&Name, APPLE_TYPEC_NT_DEVICE_NAME);
    InitializeObjectAttributes(&Attr, &Name, OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE, NULL, NULL);

    Status = ZwCreateFile(
        &Handle,
        GENERIC_READ | GENERIC_WRITE,
        &Attr,
        &Iosb,
        NULL,
        FILE_ATTRIBUTE_NORMAL,
        FILE_SHARE_READ | FILE_SHARE_WRITE,
        FILE_OPEN,
        FILE_SYNCHRONOUS_IO_NONALERT,
        NULL,
        0);
    if (!NT_SUCCESS(Status)) {
        return Status;
    }

    RtlZeroMemory(&Iosb, sizeof(Iosb));
    Status = ZwDeviceIoControlFile(
        Handle,
        NULL,
        NULL,
        NULL,
        &Iosb,
        IoControlCode,
        InBuf,
        InLen,
        OutBuf,
        OutLen);

    ZwClose(Handle);
    return Status;
}

/* -------------------------------------------------------------------------
 * ASC / RTKit / AFK / iBoot callbacks
 * ------------------------------------------------------------------------- */

static uint32_t DispExtAscCpuRead32(void *Opaque, uint32_t Offset)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Opaque;
    return READ_REGISTER_ULONG((volatile ULONG *)(Ctx->CoprocBase + Offset));
}

static void DispExtAscCpuWrite32(void *Opaque, uint32_t Offset, uint32_t Value)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Opaque;
    WRITE_REGISTER_ULONG((volatile ULONG *)(Ctx->CoprocBase + Offset), Value);
}

static uint32_t DispExtAscMboxRead32(void *Opaque, uint32_t Offset)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Opaque;
    uint32_t Val = READ_REGISTER_ULONG((volatile ULONG *)(Ctx->CoprocBase + Ctx->MboxOffset + Offset));
    if (Offset == NTASI_ASC_MBOX_I2A_CONTROL && (Val & NTASI_ASC_MBOX_CONTROL_EMPTY) != 0u) {
        KeStallExecutionProcessor(5u);
    }
    return Val;
}

static uint64_t DispExtAscMboxRead64(void *Opaque, uint32_t Offset)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Opaque;
    return READ_REGISTER_ULONG64((volatile ULONG64 *)(Ctx->CoprocBase + Ctx->MboxOffset + Offset));
}

static void DispExtAscMboxWrite64(void *Opaque, uint32_t Offset, uint64_t Value)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Opaque;
    WRITE_REGISTER_ULONG64((volatile ULONG64 *)(Ctx->CoprocBase + Ctx->MboxOffset + Offset), Value);
}

static void DispExtAscMboxWritePair(void *Opaque, uint32_t Offset, uint64_t Lo, uint64_t Hi)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Opaque;
    PUCHAR Base = Ctx->CoprocBase + Ctx->MboxOffset + Offset;
    WRITE_REGISTER_ULONG64((volatile ULONG64 *)Base, Lo);
    WRITE_REGISTER_ULONG64((volatile ULONG64 *)(Base + 8u), Hi);
}

static void DispExtAscService(void *Opaque)
{
    UNREFERENCED_PARAMETER(Opaque);
    KeStallExecutionProcessor(10u);
}

static int DispExtRtkitAllocPages(
    void *Opaque, uint8_t Endpoint, size_t Size, size_t Alignment,
    struct asi_dcp_rtkit_page_allocation *Alloc)
{
    uint8_t *Va = NULL;
    uint64_t *Phys = NULL;
    size_t Pages = 0, Rounded = 0;
    UNREFERENCED_PARAMETER(Opaque);
    UNREFERENCED_PARAMETER(Endpoint);
    UNREFERENCED_PARAMETER(Alignment);

    if (DispExtAllocContigPages(Size, MmNonCached, &Va, &Phys, &Pages, &Rounded) != 0) {
        return -1;
    }
    Alloc->cpu_address = Va;
    Alloc->size = Rounded;
    Alloc->physical_pages = Phys;
    Alloc->page_count = Pages;
    Alloc->cookie = Phys;
    return 0;
}

static void DispExtRtkitReleasePages(
    void *Opaque, uint8_t Endpoint,
    struct asi_dcp_rtkit_page_allocation *Alloc)
{
    UNREFERENCED_PARAMETER(Opaque);
    UNREFERENCED_PARAMETER(Endpoint);
    DispExtFreeContigPages(Alloc->cpu_address, (uint64_t *)Alloc->cookie, Alloc->page_count);
    RtlZeroMemory(Alloc, sizeof(*Alloc));
}

static void DispExtRtkitCrashed(
    void *Opaque, const struct ntasi_rtkit_shared_buffer *Crashlog)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Opaque;
    UNREFERENCED_PARAMETER(Crashlog);
    Ctx->Status.State = APPLE_DISPEXT_STATE_ERROR;
    Ctx->Status.LastError = -999;
    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_ERROR_LEVEL, "AppleDisplayExt: dcpext1 CRASHED!\n"));
}

static int DispExtAfkAllocPages(
    void *Opaque, size_t Size, size_t Alignment,
    struct asi_dcp_afk_page_allocation *Alloc)
{
    uint8_t *Va = NULL;
    uint64_t *Phys = NULL;
    size_t Pages = 0, Rounded = 0;
    UNREFERENCED_PARAMETER(Opaque);
    UNREFERENCED_PARAMETER(Alignment);

    if (DispExtAllocContigPages(Size, MmNonCached, &Va, &Phys, &Pages, &Rounded) != 0) {
        return -1;
    }
    Alloc->cpu_address = Va;
    Alloc->size = Rounded;
    Alloc->physical_pages = Phys;
    Alloc->page_count = Pages;
    Alloc->cookie = Phys;
    return 0;
}

static void DispExtAfkReleasePages(
    void *Opaque, struct asi_dcp_afk_page_allocation *Alloc)
{
    UNREFERENCED_PARAMETER(Opaque);
    DispExtFreeContigPages(Alloc->cpu_address, (uint64_t *)Alloc->cookie, Alloc->page_count);
    RtlZeroMemory(Alloc, sizeof(*Alloc));
}

static int DispExtAfkSend(void *Opaque, uint8_t Endpoint, uint64_t Payload)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Opaque;
    return ntasi_rtkit_runtime_send_application(&Ctx->Rtkit.rtkit, Endpoint, Payload);
}

static void DispExtMemoryBarrier(void *Opaque)
{
    UNREFERENCED_PARAMETER(Opaque);
    KeMemoryBarrier();
}

static int DispExtIbootAllocPages(
    void *Opaque, size_t Size, size_t Alignment,
    struct asi_dcp_iboot_page_allocation *Alloc)
{
    uint8_t *Va = NULL;
    uint64_t *Phys = NULL;
    size_t Pages = 0, Rounded = 0;
    UNREFERENCED_PARAMETER(Opaque);
    UNREFERENCED_PARAMETER(Alignment);

    if (DispExtAllocContigPages(Size, MmNonCached, &Va, &Phys, &Pages, &Rounded) != 0) {
        return -1;
    }
    Alloc->cpu_address = Va;
    Alloc->size = Rounded;
    Alloc->physical_pages = Phys;
    Alloc->page_count = Pages;
    Alloc->cookie = Phys;
    return 0;
}

static void DispExtIbootReleasePages(
    void *Opaque, struct asi_dcp_iboot_page_allocation *Alloc)
{
    UNREFERENCED_PARAMETER(Opaque);
    DispExtFreeContigPages(Alloc->cpu_address, (uint64_t *)Alloc->cookie, Alloc->page_count);
    RtlZeroMemory(Alloc, sizeof(*Alloc));
}

/* Forward declaration for pump */
static int DispExtPumpOnce(void *Opaque);

/* -------------------------------------------------------------------------
 * AFKV2 (Firmware 27.x / H17P / T8142) minimal wire codec (MIT)
 * ------------------------------------------------------------------------- */

#define DISPEXT_AFKV2_HDR_SIZE      24u
#define DISPEXT_AFKV2_CMD_SIZE      8u
#define DISPEXT_AFKV2_OOB_SIZE      24u
#define DISPEXT_AFKV2_CAT_REPORT    0u
#define DISPEXT_AFKV2_CAT_COMMAND   1u
#define DISPEXT_AFKV2_CAT_RESPONSE  2u
#define DISPEXT_AFKV2_TYPE_ANNOUNCE 0x11u
#define DISPEXT_AFKV2_TYPE_OPEN     0x12u
#define DISPEXT_AFKV2_TYPE_STD_SVC  0xc0u

typedef struct _DISPEXT_AFKV2_FRAME {
    uint8_t  Seq;
    uint16_t Iface;
    uint64_t Token;
    uint8_t  Type;
    uint8_t  Category;
    uint16_t Flags;
    const uint8_t *Payload;
    size_t   PayloadSize;
} DISPEXT_AFKV2_FRAME;

static uint16_t DispExtGet16(const uint8_t *p) { return (uint16_t)p[0] | ((uint16_t)p[1] << 8); }
static uint32_t DispExtGet32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static uint64_t DispExtGet64(const uint8_t *p) { return (uint64_t)DispExtGet32(p) | ((uint64_t)DispExtGet32(p + 4) << 32); }
static void DispExtPut16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void DispExtPut32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static void DispExtPut64(uint8_t *p, uint64_t v) { DispExtPut32(p, (uint32_t)v); DispExtPut32(p + 4, (uint32_t)(v >> 32)); }

static BOOLEAN DispExtAfkV2DecodeFrame(const uint8_t *Buf, size_t Size, DISPEXT_AFKV2_FRAME *Out)
{
    uint32_t Len;
    if (Buf == NULL || Out == NULL || Size < DISPEXT_AFKV2_HDR_SIZE) return FALSE;
    Len = DispExtGet32(Buf + 4u);
    if (Len < 16u || Len > Size - 8u || Buf[17] > DISPEXT_AFKV2_CAT_RESPONSE) return FALSE;
    Out->Seq = Buf[0];
    Out->Iface = DispExtGet16(Buf + 2u);
    Out->Token = DispExtGet64(Buf + 8u);
    Out->Type = Buf[16];
    Out->Category = Buf[17];
    Out->Flags = DispExtGet16(Buf + 18u);
    Out->Payload = Buf + DISPEXT_AFKV2_HDR_SIZE;
    Out->PayloadSize = (size_t)(Len - 16u);
    return TRUE;
}

static size_t DispExtAfkV2EncodeFrame(
    uint8_t *Out, size_t Cap, uint8_t Seq, uint16_t Iface, uint64_t Token,
    uint8_t Type, uint8_t Category, uint16_t Flags,
    const void *Payload, size_t PayloadSize)
{
    if (Cap < DISPEXT_AFKV2_HDR_SIZE + PayloadSize) return 0;
    if (PayloadSize > 0 && Payload != NULL) {
        RtlMoveMemory(Out + DISPEXT_AFKV2_HDR_SIZE, Payload, PayloadSize);
    }
    RtlZeroMemory(Out, DISPEXT_AFKV2_HDR_SIZE);
    Out[0] = Seq;
    DispExtPut16(Out + 2u, Iface);
    DispExtPut32(Out + 4u, (uint32_t)(PayloadSize + 16u));
    DispExtPut64(Out + 8u, Token);
    Out[16] = Type;
    Out[17] = Category;
    DispExtPut16(Out + 18u, Flags);
    return DISPEXT_AFKV2_HDR_SIZE + PayloadSize;
}

static VOID DispExtAfkV2SendOpen(
    struct asi_dcp_afk_transport *Afk, uint16_t *SeqPtr, uint16_t Iface)
{
    uint8_t Buf[DISPEXT_AFKV2_HDR_SIZE];
    size_t Len = DispExtAfkV2EncodeFrame(
        Buf, sizeof(Buf), (uint8_t)((*SeqPtr)++), Iface, 0ULL,
        DISPEXT_AFKV2_TYPE_OPEN, DISPEXT_AFKV2_CAT_REPORT, 1u, NULL, 0u);
    if (Len > 0) {
        (void)asi_dcp_afk_transport_tx(Afk, 0u, 0u, Buf, (uint32_t)Len);
    }
}

/* -------------------------------------------------------------------------
 * EP 0x2a (dcpdptx-port-epic:0) AP callback handler + service call client
 * ------------------------------------------------------------------------- */

static VOID DispExtHandleDptxApCall(
    _Inout_ PDISPEXT_CONTEXT Ctx,
    _In_ uint32_t Channel,
    _In_ uint16_t SubSeq,
    _In_ BOOLEAN IsV2,
    _In_ uint64_t V2Token,
    _In_ uint8_t V2CmdId,
    _In_reads_bytes_(PayloadLen) const uint8_t *Payload,
    _In_ size_t PayloadLen)
{
    uint32_t Unk0 = 0, Unk1 = 0, CallType = 0, CallLen = 0, CallMagic = 0;
    uint16_t Group = 0;
    const uint8_t *CallBody;
    size_t CallBodyLen;
    uint8_t ReplyBody[256];
    size_t ReplyBodyLen;
    uint8_t ReplyPayload[384];
    size_t ReplyPayloadLen = 0;
    uint8_t AckBuf[512];
    size_t AckLen = 0;
    uint32_t RateEnum = 0;
    uint64_t Lanes = 0;
    APPLE_TYPEC_DP_STATE_REQUEST StateReq;
    APPLE_TYPEC_DP_STATE_RESPONSE StateResp;
    APPLE_TYPEC_DP_RATE_REQUEST RateReq;
    APPLE_TYPEC_DP_DRIVE_REQUEST DriveReq;
    APPLE_TYPEC_DP_XBAR_REQUEST XbarReq;
    NTSTATUS St;

    if (IsV2) {
        if (PayloadLen < 64u) {
            return;
        }
        Group = DispExtGet16(Payload + 2u);
        CallType = DispExtGet32(Payload + 4u);
        CallLen = DispExtGet32(Payload + 8u);
        CallMagic = DispExtGet32(Payload + 12u);
        if (CallMagic != ASI_DCPDPTX_SVC_CALL_MAGIC) {
            return;
        }
        CallBody = Payload + 64u;
        CallBodyLen = PayloadLen - 64u;
    } else {
        if (PayloadLen < ASI_DCPDPTX_APCALL_HDR_SIZE) {
            return;
        }
        if (asi_dcpdptx_apcall_hdr_parse(Payload, &Unk0, &Unk1, &CallType, &CallLen, &CallMagic) != ASI_DCPDPTX_OK) {
            return;
        }
        CallBody = Payload + ASI_DCPDPTX_APCALL_HDR_SIZE;
        CallBodyLen = PayloadLen - ASI_DCPDPTX_APCALL_HDR_SIZE;
    }

    Ctx->Status.DptxApCallCount++;
    if (CallLen > sizeof(ReplyBody)) {
        CallLen = sizeof(ReplyBody);
    }

    /* Default: echo request body with retcode=0 (matching m1n1 ECHO_ACK) */
    RtlZeroMemory(ReplyBody, sizeof(ReplyBody));
    ReplyBodyLen = (CallLen > 0) ? CallLen : CallBodyLen;
    if (ReplyBodyLen > sizeof(ReplyBody)) {
        ReplyBodyLen = sizeof(ReplyBody);
    }
    if (CallBodyLen > 0 && ReplyBodyLen > 0) {
        size_t CopyLen = (CallBodyLen < ReplyBodyLen) ? CallBodyLen : ReplyBodyLen;
        RtlCopyMemory(ReplyBody, CallBody, CopyLen);
    }
    if (ReplyBodyLen >= 4u) {
        RtlZeroMemory(ReplyBody, 4u);
    }

    KdPrintEx((DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
               "AppleDisplayExt: DPTX AP call type=%u len=%u bodyLen=%Iu\n",
               CallType, CallLen, CallBodyLen));

    /* Firmware 27 (AFKv2): bit 0 of Group flags variable-length payload on the same call table. */
    uint16_t EffGroup = IsV2 ? (uint16_t)(Group & ~1u) : Group;

    if (EffGroup == 0u) switch (CallType) {
    case ASI_DCPDPTX_APCALL_ACTIVATE:
        RtlZeroMemory(&StateReq, sizeof(StateReq));
        RtlZeroMemory(&StateResp, sizeof(StateResp));
        StateReq.PortIndex = Ctx->PortIndex;
        St = DispExtCallTypeCIoctl(
            IOCTL_APPLE_TYPEC_DP_GET_STATE,
            &StateReq, sizeof(StateReq),
            &StateResp, sizeof(StateResp));
        if (NT_SUCCESS(St)) {
            Ctx->MaxLanes = (StateResp.MaxLanes >= 2u && StateResp.MaxLanes <= 4u) ? StateResp.MaxLanes : 2u;
            Ctx->ActiveLanes = Ctx->MaxLanes;
            if (StateResp.LinkRateMbps != 0u) {
                Ctx->LinkRateMbps = StateResp.LinkRateMbps;
                Ctx->LinkRateEnum = DispExtMbpsToRateEnum(StateResp.LinkRateMbps);
            }
        }
        /* Bring up DPXBAR + AUX + AUSPLL at initial rate */
        RtlZeroMemory(&RateReq, sizeof(RateReq));
        RateReq.PortIndex = Ctx->PortIndex;
        RateReq.LinkRateMbps = (Ctx->LinkRateMbps != 0u) ? Ctx->LinkRateMbps : 5400u;
        RateReq.BringXbarUp = 1u;
        Ctx->Status.LinkRateMbps = RateReq.LinkRateMbps;
        Ctx->Status.ActiveLanes  = Ctx->ActiveLanes ? Ctx->ActiveLanes : (Ctx->MaxLanes ? Ctx->MaxLanes : 2u);
        (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_SET_RATE, &RateReq, sizeof(RateReq), NULL, 0);
        break;

    case ASI_DCPDPTX_APCALL_DEACTIVATE:
        RtlZeroMemory(&XbarReq, sizeof(XbarReq));
        XbarReq.PortIndex = Ctx->PortIndex;
        XbarReq.Up = 0u;
        (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_XBAR_LINK, &XbarReq, sizeof(XbarReq), NULL, 0);
        break;

    case ASI_DCPDPTX_APCALL_GET_MAX_DRIVE_SETTINGS:
        if (IsV2 && ReplyBodyLen >= 28u) {
            /* Firmware 27: {retcode=0 at +0, type=0 at +16, max_voltage=3 at +20, max_pre=3 at +24} */
            uint32_t Zero = 0u, MaxLvl = 3u;
            RtlZeroMemory(ReplyBody, ReplyBodyLen);
            RtlCopyMemory(ReplyBody + 16u, &Zero, 4u);
            RtlCopyMemory(ReplyBody + 20u, &MaxLvl, 4u);
            RtlCopyMemory(ReplyBody + 24u, &MaxLvl, 4u);
        } else if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_MAX_DRIVE_SETTINGS_SIZE) {
            asi_dcpdptx_apcall_max_drive_settings_pack(0u, 3u, 3u, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_MAX_DRIVE_SETTINGS_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_SET_DRIVE_SETTINGS:
        /* Firmware 27: count at +16, 12-byte {type, volt, pre} entries at +32; status=0 at +0 */
        if (CallBodyLen >= 32u) {
            uint32_t LaneCnt = 0;
            uint32_t i;
            RtlCopyMemory(&LaneCnt, CallBody + 16u, 4u);
            if (!IsV2 && LaneCnt == 0u) {
                LaneCnt = Ctx->ActiveLanes ? Ctx->ActiveLanes : 2u;
            }
            if (LaneCnt > 4u) LaneCnt = 4u;
            if (LaneCnt > 0u && CallBodyLen >= 32u + LaneCnt * 12u) {
                RtlZeroMemory(&DriveReq, sizeof(DriveReq));
                DriveReq.PortIndex = Ctx->PortIndex;
                DriveReq.LaneCount = LaneCnt;
                for (i = 0; i < LaneCnt; i++) {
                    uint32_t Volt = 0, Pre = 0;
                    RtlCopyMemory(&Volt, CallBody + 32u + i * 12u + 4u, 4u);
                    RtlCopyMemory(&Pre,  CallBody + 32u + i * 12u + 8u, 4u);
                    if (Volt > 3u) Volt = 3u;
                    if (Pre > 3u) Pre = 3u;
                    if (Volt + Pre > 3u) Pre = 3u - Volt;
                    Ctx->DriveVolt[i] = (uint8_t)Volt;
                    Ctx->DrivePre[i]  = (uint8_t)Pre;
                    DriveReq.Voltage[i] = (uint8_t)Volt;
                    DriveReq.PreEmph[i] = (uint8_t)Pre;
                }
                (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_SET_DRIVE, &DriveReq, sizeof(DriveReq), NULL, 0);
            }
            if (IsV2 && ReplyBodyLen >= 32u + LaneCnt * 12u) {
                RtlZeroMemory(ReplyBody, ReplyBodyLen);
                RtlCopyMemory(ReplyBody + 16u, &LaneCnt, 4u);
                for (i = 0; i < LaneCnt; i++) {
                    uint32_t Type = 0u;
                    uint32_t Volt = Ctx->DriveVolt[i];
                    uint32_t Pre  = Ctx->DrivePre[i];
                    RtlCopyMemory(ReplyBody + 32u + i * 12u + 0u, &Type, 4u);
                    RtlCopyMemory(ReplyBody + 32u + i * 12u + 4u, &Volt, 4u);
                    RtlCopyMemory(ReplyBody + 32u + i * 12u + 8u, &Pre,  4u);
                }
            }
        }
        break;

    case ASI_DCPDPTX_APCALL_GET_DRIVE_SETTINGS:
        /* Firmware 27: count at +0 (preserved!), status=0 at +16, 12-byte entries at +32 */
        if (ReplyBodyLen >= 32u) {
            uint32_t LaneCnt = Ctx->ActiveLanes ? Ctx->ActiveLanes : 2u;
            uint32_t i;
            if (IsV2 && CallBodyLen >= 4u) {
                RtlCopyMemory(&LaneCnt, CallBody + 0u, 4u);
            }
            if (LaneCnt > 4u) LaneCnt = 4u;
            RtlZeroMemory(ReplyBody, ReplyBodyLen);
            RtlCopyMemory(ReplyBody + 0u, &LaneCnt, 4u);
            for (i = 0; i < LaneCnt && (32u + (i + 1u) * 12u) <= ReplyBodyLen; i++) {
                uint32_t Type = 0u;
                uint32_t Volt = Ctx->DriveVolt[i];
                uint32_t Pre  = Ctx->DrivePre[i];
                RtlCopyMemory(ReplyBody + 32u + i * 12u + 0u, &Type, 4u);
                RtlCopyMemory(ReplyBody + 32u + i * 12u + 4u, &Volt, 4u);
                RtlCopyMemory(ReplyBody + 32u + i * 12u + 8u, &Pre,  4u);
            }
        }
        break;

    case ASI_DCPDPTX_APCALL_WILL_CHANGE_LINK_CONFIG:
        RtlZeroMemory(&XbarReq, sizeof(XbarReq));
        XbarReq.PortIndex = Ctx->PortIndex;
        XbarReq.Up = 0u;
        (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_XBAR_LINK, &XbarReq, sizeof(XbarReq), NULL, 0);
        break;

    case ASI_DCPDPTX_APCALL_DID_CHANGE_LINK_CONFIG:
        DispExtSleepMs(10u);
        if (Ctx->LinkRateMbps != 0u) {
            RtlZeroMemory(&XbarReq, sizeof(XbarReq));
            XbarReq.PortIndex = Ctx->PortIndex;
            XbarReq.Up = 1u;
            (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_XBAR_LINK, &XbarReq, sizeof(XbarReq), NULL, 0);
        }
        break;

    case ASI_DCPDPTX_APCALL_GET_MAX_LINK_RATE:
        if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_LINK_RATE_SIZE) {
            asi_dcpdptx_apcall_link_rate_pack(0u, ASI_DCPDPTX_LINK_RATE_HBR3, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_LINK_RATE_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_GET_LINK_RATE:
        if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_LINK_RATE_SIZE) {
            asi_dcpdptx_apcall_link_rate_pack(0u, Ctx->LinkRateEnum, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_LINK_RATE_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_SET_LINK_RATE:
        if (CallBodyLen >= 17u) {
            RateEnum = (uint32_t)CallBody[16u];
            uint32_t Mbps = DispExtRateEnumToMbps(RateEnum);
            if (RateEnum == 0u || Mbps != 0u) {
                Ctx->LinkRateEnum = RateEnum;
                Ctx->LinkRateMbps = Mbps;
                Ctx->Status.LinkRateMbps = Mbps;
                if (Mbps == 0u) {
                    RtlZeroMemory(&XbarReq, sizeof(XbarReq));
                    XbarReq.PortIndex = Ctx->PortIndex;
                    XbarReq.Up = 0u;
                    (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_XBAR_LINK, &XbarReq, sizeof(XbarReq), NULL, 0);
                }
                RtlZeroMemory(&RateReq, sizeof(RateReq));
                RateReq.PortIndex = Ctx->PortIndex;
                RateReq.LinkRateMbps = Mbps;
                RateReq.BringXbarUp = (Mbps != 0u) ? 1u : 0u;
                (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_SET_RATE, &RateReq, sizeof(RateReq), NULL, 0);
            }
        }
        if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_LINK_RATE_SIZE) {
            asi_dcpdptx_apcall_link_rate_pack(0u, Ctx->LinkRateEnum, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_LINK_RATE_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_GET_MAX_LANE_COUNT:
        if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_LANE_COUNT_SIZE) {
            asi_dcpdptx_apcall_lane_count_pack(0u, (uint64_t)(Ctx->MaxLanes ? Ctx->MaxLanes : 2u), ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_LANE_COUNT_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_GET_ACTIVE_LANE_COUNT:
        if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_LANE_COUNT_SIZE) {
            asi_dcpdptx_apcall_lane_count_pack(0u, (uint64_t)Ctx->ActiveLanes, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_LANE_COUNT_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_SET_ACTIVE_LANE_COUNT:
        if (CallBodyLen >= 20u) {
            uint32_t LaneCnt = 0u;
            RtlCopyMemory(&LaneCnt, CallBody + 16u, 4u);
            if (LaneCnt <= 4u && LaneCnt != 3u) {
                Ctx->ActiveLanes = LaneCnt;
                Ctx->Status.ActiveLanes = LaneCnt;
            }
        }
        if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_LANE_COUNT_SIZE) {
            asi_dcpdptx_apcall_lane_count_pack(0u, (uint64_t)Ctx->ActiveLanes, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_LANE_COUNT_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_GET_SUPPORTS_DOWN_SPREAD:
    case ASI_DCPDPTX_APCALL_GET_DOWN_SPREAD:
    case 26u: /* GetVirtualDeviceMode: physical display path */
        if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_SUPPORT_SIZE) {
            asi_dcpdptx_apcall_support_pack(0u, 0u, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_SUPPORT_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_GET_SUPPORTS_LANE_MAPPING:
        if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_SUPPORT_SIZE) {
            asi_dcpdptx_apcall_support_pack(0u, 0u, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_SUPPORT_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_GET_SUPPORTS_HPD:
        if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_SUPPORT_SIZE) {
            asi_dcpdptx_apcall_support_pack(0u, 1u, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_SUPPORT_SIZE;
        }
        break;

    case ASI_DCPDPTX_APCALL_SET_TILED_DISPLAY_HINTS:
        if (IsV2 && CallBodyLen == 160u && ReplyBodyLen >= 160u) {
            /* Firmware 27 160-byte hints record: preserve hints[0] at +0, clear completion status at +0x90. */
            RtlCopyMemory(ReplyBody, CallBody, 160u);
            RtlZeroMemory(ReplyBody + 0x90u, 4u);
            ReplyBodyLen = 160u;
        } else if (ReplyBodyLen >= ASI_DCPDPTX_APCALL_TILED_SIZE) {
            asi_dcpdptx_apcall_tiled_reply_pack(ASI_DCPDPTX_TILED_RETCODE_UNSUPPORTED, ReplyBody);
            ReplyBodyLen = ASI_DCPDPTX_APCALL_TILED_SIZE;
        }
        break;

    default:
        break;
    }

    if (IsV2) {
        uint8_t CmdReply[DISPEXT_AFKV2_CMD_SIZE + 64u + sizeof(ReplyBody)];
        size_t OutBodyLen = (CallLen > 0 && CallLen <= sizeof(ReplyBody)) ? CallLen : ReplyBodyLen;
        RtlZeroMemory(CmdReply, DISPEXT_AFKV2_CMD_SIZE + 64u + OutBodyLen);
        CmdReply[0] = 0u;
        CmdReply[1] = V2CmdId;
        DispExtPut32(CmdReply + 4u, 0u);
        RtlCopyMemory(CmdReply + DISPEXT_AFKV2_CMD_SIZE, Payload, 64u);
        DispExtPut32(CmdReply + DISPEXT_AFKV2_CMD_SIZE + 8u, (uint32_t)OutBodyLen);
        if (ReplyBodyLen > 0) {
            size_t CopyLen = (ReplyBodyLen < OutBodyLen) ? ReplyBodyLen : OutBodyLen;
            RtlCopyMemory(CmdReply + DISPEXT_AFKV2_CMD_SIZE + 64u, ReplyBody, CopyLen);
        }
        AckLen = DispExtAfkV2EncodeFrame(
            AckBuf, sizeof(AckBuf), (uint8_t)(Ctx->DptxSeq++), (uint16_t)Channel,
            V2Token, DISPEXT_AFKV2_TYPE_STD_SVC, DISPEXT_AFKV2_CAT_RESPONSE, 0u,
            CmdReply, DISPEXT_AFKV2_CMD_SIZE + 64u + OutBodyLen);
        if (AckLen > 0) {
            (void)asi_dcp_afk_transport_tx(&Ctx->AfkDptx, 0u, 0u, AckBuf, (uint32_t)AckLen);
        }
        return;
    }

    if (asi_dcpdptx_apcall_reply_payload_pack(
            Payload, ReplyBody, ReplyBodyLen,
            ReplyPayload, sizeof(ReplyPayload), &ReplyPayloadLen) != ASI_DCPDPTX_OK) {
        return;
    }

    if (asi_dcpdptx_notify_ack_pack(
            Ctx->DptxSeq++, SubSeq, ReplyPayload, ReplyPayloadLen,
            AckBuf, sizeof(AckBuf), &AckLen) != ASI_DCPDPTX_OK) {
        return;
    }

    (void)asi_dcp_afk_transport_tx(
        &Ctx->AfkDptx, Channel, NTASI_EPIC_TYPE_NOTIFY_ACK, AckBuf, (uint32_t)AckLen);
}

static VOID DispExtDrainSystemRx(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    struct ntasi_afk_runtime_entry Entry;

    while (asi_dcp_afk_transport_rx_peek(&Ctx->AfkSystem, &Entry) == NTASI_AFK_RUNTIME_DATA_READY) {
        Ctx->SysRxCount++;
        (void)asi_dcp_afk_transport_rx_ack(&Ctx->AfkSystem);
    }
}

static VOID DispExtDrainDptxCtrlRx(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    struct ntasi_afk_runtime_entry Entry;

    while (asi_dcp_afk_transport_rx_peek(&Ctx->AfkDptxCtrl, &Entry) == NTASI_AFK_RUNTIME_DATA_READY) {
        DISPEXT_AFKV2_FRAME Frame;
        Ctx->CtrlRxCount++;
        if (DispExtAfkV2DecodeFrame(Entry.payload, Entry.size, &Frame)) {
            if (Ctx->FirstCtrlHdr == 0u) {
                Ctx->FirstCtrlHdr =
                    ((uint64_t)Frame.Iface << 48) |
                    ((uint64_t)Frame.Type << 40) |
                    ((uint64_t)Frame.Category << 32) |
                    (uint32_t)Frame.PayloadSize;
            }
            if (Frame.Category == DISPEXT_AFKV2_CAT_REPORT &&
                Frame.Type == DISPEXT_AFKV2_TYPE_ANNOUNCE &&
                Frame.Iface != 0u) {
                DispExtAfkV2SendOpen(&Ctx->AfkDptxCtrl, &Ctx->CtrlSeq, Frame.Iface);
            }
        }
        (void)asi_dcp_afk_transport_rx_ack(&Ctx->AfkDptxCtrl);
    }
}

static VOID DispExtDrainDptxRx(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    struct ntasi_afk_runtime_entry Entry;

    while (asi_dcp_afk_transport_rx_peek(&Ctx->AfkDptx, &Entry) == NTASI_AFK_RUNTIME_DATA_READY) {
        DISPEXT_AFKV2_FRAME Frame;
        Ctx->DptxRxCount++;
        if (Entry.channel == 0u && Entry.type == 0u &&
            DispExtAfkV2DecodeFrame(Entry.payload, Entry.size, &Frame)) {
            if (Ctx->FirstDptxHdr == 0u) {
                Ctx->FirstDptxHdr =
                    ((uint64_t)Frame.Iface << 48) |
                    ((uint64_t)Frame.Type << 40) |
                    ((uint64_t)Frame.Category << 32) |
                    (uint32_t)Frame.PayloadSize;
            }
            if (Frame.Category == DISPEXT_AFKV2_CAT_REPORT &&
                Frame.Type == DISPEXT_AFKV2_TYPE_ANNOUNCE &&
                Frame.Iface != 0u) {
                /* Open every announced DPTX port interface on firmware 27.x */
                DispExtAfkV2SendOpen(&Ctx->AfkDptx, &Ctx->DptxSeq, Frame.Iface);
                if (!Ctx->DptxAnnounced) {
                    Ctx->DptxAnnounced = TRUE;
                    Ctx->DptxWireV2 = TRUE;
                    Ctx->DptxChannel = Frame.Iface;
                    if (Frame.PayloadSize >= 8u) {
                        uint64_t Tag = 0;
                        RtlCopyMemory(&Tag, Frame.Payload, sizeof(Tag));
                        Ctx->Status.FbIova[1] = Tag;
                    }
                }
            } else if (Frame.Category == DISPEXT_AFKV2_CAT_COMMAND &&
                       Frame.Type == DISPEXT_AFKV2_TYPE_STD_SVC &&
                       Frame.PayloadSize >= DISPEXT_AFKV2_CMD_SIZE) {
                uint8_t Oob = Frame.Payload[0] & 1u;
                uint8_t CmdId = Frame.Payload[1];
                if (!Oob && Frame.PayloadSize > DISPEXT_AFKV2_CMD_SIZE) {
                    DispExtHandleDptxApCall(
                        Ctx, Frame.Iface, Frame.Seq, TRUE, Frame.Token, CmdId,
                        Frame.Payload + DISPEXT_AFKV2_CMD_SIZE,
                        Frame.PayloadSize - DISPEXT_AFKV2_CMD_SIZE);
                } else if (Oob && Frame.PayloadSize >= DISPEXT_AFKV2_CMD_SIZE + DISPEXT_AFKV2_OOB_SIZE) {
                    /* Reject unsupported OOB peer callback with kIOReturnUnsupported so firmware never hangs. */
                    uint8_t RejPay[DISPEXT_AFKV2_CMD_SIZE + DISPEXT_AFKV2_OOB_SIZE];
                    uint8_t RejBuf[DISPEXT_AFKV2_HDR_SIZE + sizeof(RejPay)];
                    size_t RejLen;
                    RtlZeroMemory(RejPay, sizeof(RejPay));
                    RejPay[0] = 1u;
                    RejPay[1] = CmdId;
                    DispExtPut32(RejPay + 4u, 0xE00002C7u);
                    RtlCopyMemory(RejPay + 8u, Frame.Payload + 8u, 16u);
                    RejLen = DispExtAfkV2EncodeFrame(
                        RejBuf, sizeof(RejBuf), (uint8_t)(Ctx->DptxSeq++), Frame.Iface,
                        Frame.Token, Frame.Type, DISPEXT_AFKV2_CAT_RESPONSE, 0u,
                        RejPay, sizeof(RejPay));
                    if (RejLen > 0) {
                        (void)asi_dcp_afk_transport_tx(&Ctx->AfkDptx, 0u, 0u, RejBuf, (uint32_t)RejLen);
                    }
                }
            } else if (Frame.Category == DISPEXT_AFKV2_CAT_RESPONSE &&
                       Frame.Type == DISPEXT_AFKV2_TYPE_STD_SVC &&
                       Frame.PayloadSize >= DISPEXT_AFKV2_CMD_SIZE) {
                uint8_t Oob = Frame.Payload[0] & 1u;
                uint32_t Ret = DispExtGet32(Frame.Payload + 4u);
                uint32_t RxSz = 0;
                if (Oob && Frame.PayloadSize >= DISPEXT_AFKV2_CMD_SIZE + DISPEXT_AFKV2_OOB_SIZE) {
                    RxSz = DispExtGet32(Frame.Payload + 24u);
                }
                Ctx->DptxReplyRetcode = Ret;
                Ctx->DptxReplyLen = (RxSz < sizeof(Ctx->DptxReplyData)) ? RxSz : (uint32_t)sizeof(Ctx->DptxReplyData);
                KeMemoryBarrier();
                if (Ctx->DptxReplyLen > 0 && Ctx->DptxRxBuf.CpuVa != NULL) {
                    RtlCopyMemory(Ctx->DptxReplyData, Ctx->DptxRxBuf.CpuVa, Ctx->DptxReplyLen);
                }
                Ctx->DptxReplyReceived = TRUE;
            }
        } else if (Entry.size >= NTASI_EPIC_HDR_SIZE + NTASI_EPIC_SUB_HDR_SIZE) {
            const struct ntasi_epic_sub_hdr *Sub =
                (const struct ntasi_epic_sub_hdr *)(Entry.payload + NTASI_EPIC_HDR_SIZE);
            const uint8_t *Body = Entry.payload + NTASI_EPIC_HDR_SIZE + NTASI_EPIC_SUB_HDR_SIZE;
            size_t BodyLen = Entry.size - (NTASI_EPIC_HDR_SIZE + NTASI_EPIC_SUB_HDR_SIZE);

            if (Entry.type == NTASI_EPIC_TYPE_NOTIFY &&
                Sub->category == NTASI_EPIC_CAT_REPORT &&
                Sub->type == ASI_DCP_EPIC_SUBTYPE_ANNOUNCE) {
                struct asi_dcp_service_announcement Ann;
                if (asi_dcp_service_announcement_parse(Entry.payload, Entry.size, &Ann) == ASI_DCP_SERVICE_OK) {
                    uint64_t Tag = 0;
                    RtlCopyMemory(&Tag, Ann.name, sizeof(Tag));
                    Ctx->Status.FbIova[1] = Tag;
                    if (!Ctx->DptxAnnounced && Ann.unit == 0) {
                        Ctx->DptxAnnounced = TRUE;
                        Ctx->DptxWireV2 = FALSE;
                        Ctx->DptxChannel = Entry.channel;
                    }
                }
            } else if (Entry.type == NTASI_EPIC_TYPE_NOTIFY &&
                       Sub->category == NTASI_EPIC_CAT_NOTIFY &&
                       Sub->type == ASI_DCPDPTX_EPIC_SUBTYPE_STD_SERVICE) {
                DispExtHandleDptxApCall(Ctx, Entry.channel, Sub->seq, FALSE, 0ULL, 0u, Body, BodyLen);
            } else if (Entry.type == NTASI_EPIC_TYPE_REPLY &&
                       Sub->category == NTASI_EPIC_CAT_REPLY &&
                       BodyLen >= NTASI_EPIC_CMD_SIZE) {
                struct ntasi_epic_cmd Cmd;
                RtlCopyMemory(&Cmd, Body, sizeof(Cmd));
                Ctx->DptxReplyRetcode = Cmd.retcode;
                Ctx->DptxReplyLen = (Cmd.rxlen < sizeof(Ctx->DptxReplyData)) ? Cmd.rxlen : (uint32_t)sizeof(Ctx->DptxReplyData);
                KeMemoryBarrier();
                if (Ctx->DptxReplyLen > 0 && Ctx->DptxRxBuf.CpuVa != NULL) {
                    RtlCopyMemory(Ctx->DptxReplyData, Ctx->DptxRxBuf.CpuVa, Ctx->DptxReplyLen);
                }
                Ctx->DptxReplyReceived = TRUE;
            }
        }
        (void)asi_dcp_afk_transport_rx_ack(&Ctx->AfkDptx);
    }
}

static VOID DispExtDrainIbootRx(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    struct ntasi_afk_runtime_entry Entry;

    while (asi_dcp_afk_transport_rx_peek(&Ctx->AfkIboot, &Entry) == NTASI_AFK_RUNTIME_DATA_READY) {
        DISPEXT_AFKV2_FRAME Frame;
        if (Entry.channel == 0u && Entry.type == 0u &&
            DispExtAfkV2DecodeFrame(Entry.payload, Entry.size, &Frame)) {
            if (Frame.Category == DISPEXT_AFKV2_CAT_REPORT &&
                Frame.Type == DISPEXT_AFKV2_TYPE_ANNOUNCE &&
                Frame.Iface != 0u) {
                DispExtAfkV2SendOpen(&Ctx->AfkIboot, &Ctx->IbootSeq, Frame.Iface);
                if (!Ctx->IbootAnnounced) {
                    Ctx->IbootAnnounced = TRUE;
                    Ctx->IbootWireV2 = TRUE;
                    Ctx->IbootChannel = Frame.Iface;
                }
            } else if (Frame.Category == DISPEXT_AFKV2_CAT_RESPONSE &&
                       Frame.Type == DISPEXT_AFKV2_TYPE_STD_SVC &&
                       Frame.PayloadSize >= DISPEXT_AFKV2_CMD_SIZE) {
                uint8_t Oob = Frame.Payload[0] & 1u;
                uint32_t Ret = DispExtGet32(Frame.Payload + 4u);
                uint32_t RxSz = 0;
                if (Oob && Frame.PayloadSize >= DISPEXT_AFKV2_CMD_SIZE + DISPEXT_AFKV2_OOB_SIZE) {
                    RxSz = DispExtGet32(Frame.Payload + 24u);
                }
                Ctx->IbootReplyRetcode = Ret;
                Ctx->IbootReplyLen = RxSz;
                Ctx->IbootReplyReceived = TRUE;
            }
            (void)asi_dcp_afk_transport_rx_ack(&Ctx->AfkIboot);
        } else {
            /* Legacy AFKv1 EPIC frame: leave queued for asi_dcp_iboot_runtime */
            break;
        }
    }
}

static int DispExtPumpOnce(void *Opaque)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Opaque;
    struct ntasi_asc_message Msg;
    int rc;

    RtlZeroMemory(&Msg, sizeof(Msg));
    rc = asi_dcp_rtkit_transport_service(&Ctx->Rtkit, &Msg);
    if (rc == NTASI_RTKIT_RUNTIME_APP_MESSAGE) {
        if (Msg.endpoint == DISPEXT_EP_SYSTEM) {
            (void)asi_dcp_afk_transport_handle(&Ctx->AfkSystem, Msg.payload);
            DispExtDrainSystemRx(Ctx);
        } else if (Msg.endpoint == DISPEXT_EP_IBOOT) {
            (void)asi_dcp_afk_transport_handle(&Ctx->AfkIboot, Msg.payload);
            DispExtDrainIbootRx(Ctx);
        } else if (Msg.endpoint == DISPEXT_EP_DPTX_CTRL) {
            (void)asi_dcp_afk_transport_handle(&Ctx->AfkDptxCtrl, Msg.payload);
            DispExtDrainDptxCtrlRx(Ctx);
        } else if (Msg.endpoint == DISPEXT_EP_DPTX) {
            (void)asi_dcp_afk_transport_handle(&Ctx->AfkDptx, Msg.payload);
            DispExtDrainDptxRx(Ctx);
        }
        /* Silently drop 0x2d / other app messages */
        return 0;
    }
    return (rc >= 0) ? 0 : rc;
}

static int DispExtIbootCmd(
    _Inout_ PDISPEXT_CONTEXT Ctx,
    _In_ uint32_t ExpectedOp,
    _In_reads_bytes_(ReqLen) const uint8_t *Req,
    _In_ size_t ReqLen,
    _Out_writes_bytes_opt_(RespCap) uint8_t *Resp,
    _In_ size_t RespCap,
    _Out_opt_ size_t *OutRespLen,
    _In_ BOOLEAN NoResponse)
{
    uint8_t Oob[DISPEXT_AFKV2_CMD_SIZE + DISPEXT_AFKV2_OOB_SIZE];
    uint8_t FrameBuf[DISPEXT_AFKV2_HDR_SIZE + sizeof(Oob)];
    size_t FrameLen;
    uint8_t CmdId;
    ULONG Polls;

    if (!Ctx->IbootWireV2) {
        if (NoResponse) {
            return asi_dcp_iboot_runtime_command_no_response(&Ctx->Iboot, ExpectedOp, Req, ReqLen);
        }
        return asi_dcp_iboot_runtime_command(&Ctx->Iboot, ExpectedOp, Req, ReqLen, Resp, RespCap, OutRespLen);
    }

    if (!Ctx->IbootAnnounced || Ctx->IbootTxBuf.CpuVa == NULL || Ctx->IbootRxBuf.CpuVa == NULL ||
        Req == NULL || ReqLen == 0 || ReqLen > DISPEXT_OOL_BUF_SIZE) {
        return ASI_DCP_IBOOT_RUNTIME_ERR_STATE;
    }
    if (!NoResponse && (Resp == NULL || OutRespLen == NULL)) {
        return ASI_DCP_IBOOT_RUNTIME_ERR_ARGUMENT;
    }
    if (OutRespLen != NULL) {
        *OutRespLen = 0;
    }

    RtlCopyMemory(Ctx->IbootTxBuf.CpuVa, Req, ReqLen);
    RtlZeroMemory(Ctx->IbootRxBuf.CpuVa, DISPEXT_OOL_BUF_SIZE);
    KeMemoryBarrier();

    Ctx->IbootReplyReceived = FALSE;
    Ctx->IbootReplyRetcode = 0xFFFFFFFFu;
    Ctx->IbootReplyLen = 0;

    CmdId = (uint8_t)((++Ctx->IbootCmdId) & 0xFFu);
    RtlZeroMemory(Oob, sizeof(Oob));
    {
        uint64_t RxIova = NoResponse ? 0ULL : Ctx->IbootRxBuf.Iova;
        uint32_t RxCap  = NoResponse ? 0u   : DISPEXT_OOL_BUF_SIZE;
        Oob[0] = 1u;
        Oob[1] = CmdId;
        DispExtPut32(Oob + 4u, RxCap);
        DispExtPut64(Oob + 8u, RxIova);
        DispExtPut64(Oob + 16u, Ctx->IbootTxBuf.Iova);
        DispExtPut32(Oob + 24u, RxCap);
        DispExtPut32(Oob + 28u, (uint32_t)ReqLen);
    }

    FrameLen = DispExtAfkV2EncodeFrame(
        FrameBuf, sizeof(FrameBuf), (uint8_t)(Ctx->IbootSeq++), (uint16_t)Ctx->IbootChannel,
        0ULL, DISPEXT_AFKV2_TYPE_STD_SVC, DISPEXT_AFKV2_CAT_COMMAND, 0u,
        Oob, sizeof(Oob));
    if (FrameLen == 0 ||
        asi_dcp_afk_transport_tx(&Ctx->AfkIboot, 0u, 0u, FrameBuf, (uint32_t)FrameLen) != NTASI_AFK_OK) {
        return ASI_DCP_IBOOT_RUNTIME_ERR_TRANSPORT;
    }

    {
        ULONGLONG DeadlineMs = DispExtNowMs() + 2500ULL;
        for (Polls = 0; Polls < 400u && !Ctx->IbootReplyReceived; Polls++) {
            DispExtPumpOnce(Ctx);
            DispExtDrainSystemRx(Ctx);
            DispExtDrainIbootRx(Ctx);
            DispExtDrainDptxCtrlRx(Ctx);
            DispExtDrainDptxRx(Ctx);
            if (Ctx->IbootReplyReceived || InterlockedCompareExchange(&Ctx->Stopping, 0, 0) != 0) {
                break;
            }
            if (Polls < 200u) {
                KeStallExecutionProcessor(10u);
            } else if (DispExtNowMs() >= DeadlineMs) {
                break;
            } else {
                DispExtSleepMs(1u);
            }
        }
    }

    if (!Ctx->IbootReplyReceived) {
        return ASI_DCP_IBOOT_RUNTIME_ERR_TIMEOUT;
    }
    if (Ctx->IbootReplyRetcode != 0u) {
        return ASI_DCP_IBOOT_RUNTIME_ERR_FIRMWARE;
    }
    if (NoResponse) {
        return ASI_DCP_IBOOT_RUNTIME_OK;
    }
    if (Ctx->IbootReplyLen < ASI_DCP_IB_RXHDR_SIZE ||
        Ctx->IbootReplyLen > DISPEXT_OOL_BUF_SIZE ||
        Ctx->IbootReplyLen > RespCap) {
        return ASI_DCP_IBOOT_RUNTIME_ERR_RANGE;
    }
    KeMemoryBarrier();
    RtlCopyMemory(Resp, Ctx->IbootRxBuf.CpuVa, Ctx->IbootReplyLen);
    *OutRespLen = Ctx->IbootReplyLen;
    return ASI_DCP_IBOOT_RUNTIME_OK;
}

static NTSTATUS DispExtDptxSvcCall(
    _Inout_ PDISPEXT_CONTEXT Ctx,
    _In_ uint16_t Group,
    _In_ uint32_t Command,
    _In_reads_bytes_opt_(DataLen) const void *Data,
    _In_ size_t DataLen,
    _In_ size_t DataPad,
    _In_ size_t OutLen,
    _In_ size_t OutPad)
{
    size_t TotalTx = 0;
    size_t BufLen;
    struct ntasi_epic_cmd_msg CmdMsg;
    ULONG Polls;

    if (!Ctx->DptxAnnounced || Ctx->DptxTxBuf.CpuVa == NULL || Ctx->DptxRxBuf.CpuVa == NULL) {
        return STATUS_INVALID_DEVICE_STATE;
    }

    BufLen = asi_dcpdptx_svc_call_buf_len(DataLen, DataPad, OutLen, OutPad);
    if (BufLen > DISPEXT_OOL_BUF_SIZE) {
        return STATUS_BUFFER_OVERFLOW;
    }

    RtlZeroMemory(Ctx->DptxTxBuf.CpuVa, BufLen);
    RtlZeroMemory(Ctx->DptxRxBuf.CpuVa, BufLen);

    if (asi_dcpdptx_svc_call_pack(Group, Command, Data, DataLen, DataPad,
                                  Ctx->DptxTxBuf.CpuVa, DISPEXT_OOL_BUF_SIZE, &TotalTx) != ASI_DCPDPTX_OK) {
        return STATUS_INVALID_PARAMETER;
    }
    KeMemoryBarrier();

    Ctx->DptxReplyReceived = FALSE;
    Ctx->DptxReplyRetcode = 0xFFFFFFFFu;
    Ctx->DptxReplyLen = 0;

    if (Ctx->DptxWireV2) {
        uint8_t Oob[DISPEXT_AFKV2_CMD_SIZE + DISPEXT_AFKV2_OOB_SIZE];
        uint8_t FrameBuf[DISPEXT_AFKV2_HDR_SIZE + sizeof(Oob)];
        size_t FrameLen;
        uint8_t CmdId = (uint8_t)((++Ctx->DptxCmdId) & 0xFFu);

        RtlZeroMemory(Oob, sizeof(Oob));
        Oob[0] = 1u;
        Oob[1] = CmdId;
        DispExtPut32(Oob + 4u, (uint32_t)BufLen);
        DispExtPut64(Oob + 8u, Ctx->DptxRxBuf.Iova);
        DispExtPut64(Oob + 16u, Ctx->DptxTxBuf.Iova);
        DispExtPut32(Oob + 24u, (uint32_t)BufLen);
        DispExtPut32(Oob + 28u, (uint32_t)BufLen);

        FrameLen = DispExtAfkV2EncodeFrame(
            FrameBuf, sizeof(FrameBuf), (uint8_t)(Ctx->DptxSeq++), (uint16_t)Ctx->DptxChannel,
            0ULL, DISPEXT_AFKV2_TYPE_STD_SVC, DISPEXT_AFKV2_CAT_COMMAND, 0u,
            Oob, sizeof(Oob));
        if (FrameLen == 0 ||
            asi_dcp_afk_transport_tx(&Ctx->AfkDptx, 0u, 0u, FrameBuf, (uint32_t)FrameLen) != NTASI_AFK_OK) {
            return STATUS_IO_DEVICE_ERROR;
        }
    } else {
        RtlZeroMemory(&CmdMsg, sizeof(CmdMsg));
        CmdMsg.hdr.version = 2u;
        CmdMsg.hdr.seq = Ctx->DptxSeq++;
        CmdMsg.sub.length = NTASI_EPIC_CMD_SIZE;
        CmdMsg.sub.version = 4u;
        CmdMsg.sub.category = NTASI_EPIC_CAT_COMMAND;
        CmdMsg.sub.type = ASI_DCPDPTX_EPIC_SUBTYPE_STD_SERVICE;
        CmdMsg.cmd.rxbuf = Ctx->DptxRxBuf.Iova;
        CmdMsg.cmd.txbuf = Ctx->DptxTxBuf.Iova;
        CmdMsg.cmd.rxlen = (uint32_t)BufLen;
        CmdMsg.cmd.txlen = (uint32_t)BufLen;

        if (asi_dcp_afk_transport_tx(
                &Ctx->AfkDptx, Ctx->DptxChannel, NTASI_EPIC_TYPE_COMMAND,
                &CmdMsg, sizeof(CmdMsg)) != NTASI_AFK_OK) {
            return STATUS_IO_DEVICE_ERROR;
        }
    }

    {
        ULONGLONG DeadlineMs = DispExtNowMs() + 2500ULL;
        for (Polls = 0; Polls < 400u && !Ctx->DptxReplyReceived; Polls++) {
            DispExtPumpOnce(Ctx);
            DispExtDrainSystemRx(Ctx);
            DispExtDrainIbootRx(Ctx);
            DispExtDrainDptxCtrlRx(Ctx);
            DispExtDrainDptxRx(Ctx);
            if (Ctx->DptxReplyReceived || InterlockedCompareExchange(&Ctx->Stopping, 0, 0) != 0) {
                break;
            }
            if (Polls < 200u) {
                KeStallExecutionProcessor(10u);
            } else if (DispExtNowMs() >= DeadlineMs) {
                break;
            } else {
                DispExtSleepMs(1u);
            }
        }
    }

    if (!Ctx->DptxReplyReceived) {
        return STATUS_IO_TIMEOUT;
    }
    return (Ctx->DptxReplyRetcode == 0u) ? STATUS_SUCCESS : STATUS_UNSUCCESSFUL;
}

/* -------------------------------------------------------------------------
 * Scanout drawing + iBoot swap helpers
 * ------------------------------------------------------------------------- */

static VOID DispExtDrawTestPattern(
    _Out_writes_bytes_(Stride * Height) uint8_t *Buf,
    _In_ uint32_t Width,
    _In_ uint32_t Height,
    _In_ uint32_t Stride,
    _In_ uint32_t Variant)
{
    /* Classic 8-bar SMPTE BGRA (0xAARRGGBB in LE memory: B, G, R, A) */
    static const uint32_t Bars[8] = {
        0xFFEBEBEBu, /* White   */
        0xFFEBEB10u, /* Yellow  */
        0xFF10EBEBu, /* Cyan    */
        0xFF10EB10u, /* Green   */
        0xFFEB10EBu, /* Magenta */
        0xFFEB1010u, /* Red     */
        0xFF1010EBu, /* Blue    */
        0xFF101010u, /* Black   */
    };
    uint32_t y, x;
    uint32_t BarHeight = (Height * 3u) / 4u;

    for (y = 0; y < Height; y++) {
        uint32_t *Row = (uint32_t *)(Buf + (size_t)y * Stride);
        for (x = 0; x < Width; x++) {
            uint32_t Px;
            if (y < BarHeight) {
                uint32_t idx = ((x * 8u) / Width + Variant) & 7u;
                Px = Bars[idx];
            } else {
                uint8_t r = (uint8_t)((x * 255u) / (Width ? Width : 1u));
                uint8_t g = (uint8_t)(((y - BarHeight) * 255u) / ((Height - BarHeight) ? (Height - BarHeight) : 1u));
                uint8_t b = (uint8_t)(255u - r);
                Px = 0xFF000000u | ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
            }
            Row[x] = Px;
        }
    }
    DispExtDrainWriteCombine();
}

static NTSTATUS DispExtSwapBuffer(_Inout_ PDISPEXT_CONTEXT Ctx, _In_ uint32_t FbIndex)
{
    uint8_t Req[256];
    uint8_t Resp[128];
    size_t ReqLen = 0, RespLen = 0;
    uint8_t Layer[ASI_DCP_LAYER_SIZE];
    uint8_t Src[ASI_DCP_RECT_SIZE];
    uint8_t Dst[ASI_DCP_RECT_SIZE];
    uint32_t SwapId = 0;
    uint32_t PrevFront = Ctx->FrontFb;
    int rc;

    if (FbIndex >= DISPEXT_FB_COUNT || !Ctx->Fb[FbIndex].Mapped) {
        return STATUS_INVALID_PARAMETER;
    }

    uint32_t Fmt = Ctx->LayerFmt ? Ctx->LayerFmt : ASI_DCP_FMT_BGRA;
    uint32_t Cs  = Ctx->LayerFmt ? Ctx->LayerColorspace : 2u;
    uint32_t Eotf = Ctx->LayerEotf ? Ctx->LayerEotf : ASI_DCP_EOTF_GAMMA_SDR;

    if (Ctx->UseSetSurface || Ctx->IbootWireV2) {
        ReqLen = asi_dcp_ib_set_surface_pack(
            Ctx->Fb[FbIndex].Iova,
            Ctx->Status.ActiveStride,
            ASI_DCP_ADDR_PLANAR,
            Ctx->Status.ActiveWidth,
            Ctx->Status.ActiveHeight,
            Fmt,
            Cs,
            Eotf,
            ASI_DCP_XFRM_NONE,
            Req);
        rc = DispExtIbootCmd(
            Ctx, ASI_DCP_IB_OP_SET_SURFACE, Req, ReqLen, NULL, 0u, NULL, TRUE);
        if (rc != ASI_DCP_IBOOT_RUNTIME_OK) {
            Ctx->Status.LastError = rc;
            return STATUS_IO_DEVICE_ERROR;
        }
        if (PrevFront < DISPEXT_FB_COUNT && PrevFront != FbIndex) {
            Ctx->FbSupersededUs[PrevFront] = DispExtNowUs();
        }
        Ctx->FbSupersededUs[FbIndex] = 0ULL;
        Ctx->FrontFb = FbIndex;
        Ctx->Status.SwapCount++;
        return STATUS_SUCCESS;
    }

    /* 1. SWAP_BEGIN */
    ReqLen = asi_dcp_ib_swap_begin_pack(Req);
    rc = DispExtIbootCmd(
        Ctx, ASI_DCP_IB_OP_SWAP_BEGIN, Req, ReqLen, Resp, sizeof(Resp), &RespLen, FALSE);
    if (rc != ASI_DCP_IBOOT_RUNTIME_OK) {
        Ctx->Status.LastError = rc;
        return STATUS_IO_DEVICE_ERROR;
    }
    if (RespLen >= ASI_DCP_IB_RXHDR_SIZE + ASI_DCP_SWAP_START_RESP_SIZE) {
        (void)asi_dcp_ib_swap_begin_parse(
            Resp + ASI_DCP_IB_RXHDR_SIZE, RespLen - ASI_DCP_IB_RXHDR_SIZE, &SwapId);
    }

    /* 2. SWAP_SET_LAYER (Firmware 27.2 uses v13.3+ 216-byte layout) */
    asi_dcp_layer_pack(
        Ctx->Fb[FbIndex].Iova,
        Ctx->Status.ActiveStride,
        ASI_DCP_ADDR_PLANAR,
        Ctx->Status.ActiveWidth,
        Ctx->Status.ActiveHeight,
        Fmt,
        Cs,
        Eotf,
        ASI_DCP_XFRM_NONE,
        Layer);
    asi_dcp_rect_pack(Ctx->Status.ActiveWidth, Ctx->Status.ActiveHeight, 0u, 0u, Src);
    asi_dcp_rect_pack(Ctx->Status.ActiveWidth, Ctx->Status.ActiveHeight, 0u, 0u, Dst);

    rc = asi_dcp_ib_swap_set_layer_pack(TRUE, 0u, Layer, Src, Dst, Req, sizeof(Req), &ReqLen);
    if (rc != ASI_DCP_OK) {
        Ctx->Status.LastError = rc;
        return STATUS_INVALID_PARAMETER;
    }
    RespLen = 0;
    rc = DispExtIbootCmd(
        Ctx, ASI_DCP_IB_OP_SWAP_SET_LAYER, Req, ReqLen, Resp, sizeof(Resp), &RespLen, FALSE);
    if (rc != ASI_DCP_IBOOT_RUNTIME_OK) {
        Ctx->Status.LastError = rc;
        return STATUS_IO_DEVICE_ERROR;
    }

    /* 3. SWAP_END */
    ReqLen = asi_dcp_ib_swap_end_pack(Req);
    RespLen = 0;
    rc = DispExtIbootCmd(
        Ctx, ASI_DCP_IB_OP_SWAP_END, Req, ReqLen, Resp, sizeof(Resp), &RespLen, FALSE);
    if (rc != ASI_DCP_IBOOT_RUNTIME_OK) {
        Ctx->Status.LastError = rc;
        return STATUS_IO_DEVICE_ERROR;
    }

    if (PrevFront < DISPEXT_FB_COUNT && PrevFront != FbIndex) {
        Ctx->FbSupersededUs[PrevFront] = DispExtNowUs();
    }
    Ctx->FbSupersededUs[FbIndex] = 0ULL;
    Ctx->FrontFb = FbIndex;
    Ctx->Status.SwapCount++;
    return STATUS_SUCCESS;
}

/* -------------------------------------------------------------------------
 * Full dcpext1 bringup pipeline (runs on worker thread)
 * ------------------------------------------------------------------------- */

/* -------------------------------------------------------------------------
 * Multi-SoC hardware discovery (PnP _CRS -> live Aura EL2 ADT -> T8142 fallback)
 * ------------------------------------------------------------------------- */

#define DISPEXT_ADT_MAX_SLOTS   4u
#define DISPEXT_ADT_MAX_RANGES  16u

typedef struct _DISPEXT_ADT_RANGE {
    uint64_t BusAddr;
    uint64_t ParentAddr;
    uint64_t Size;
} DISPEXT_ADT_RANGE;

typedef struct _DISPEXT_ADT_SLOT {
    BOOLEAN  HasCoproc;
    uint64_t CoprocBus;
    uint64_t CoprocSize;
    BOOLEAN  HasDcpDart;
    uint64_t DcpDartBus;
    uint64_t DcpDartSize;
    BOOLEAN  DcpDartIsT6000;
    BOOLEAN  DcpDartIsT8020;
    BOOLEAN  HasDcpSid;
    uint32_t DcpDartSid;
    BOOLEAN  HasDispDart;
    uint64_t DispDartBus;
    uint64_t DispDartSize;
    BOOLEAN  DispDartIsT6000;
    BOOLEAN  DispDartIsT8020;
    BOOLEAN  HasDispSid;
    uint32_t DispDartSid;
} DISPEXT_ADT_SLOT;

typedef struct _DISPEXT_ADT_SCAN {
    uint32_t          RangeCount;
    DISPEXT_ADT_RANGE Ranges[DISPEXT_ADT_MAX_RANGES];
    DISPEXT_ADT_SLOT  Slots[DISPEXT_ADT_MAX_SLOTS];
} DISPEXT_ADT_SCAN;

static BOOLEAN DispExtMatchIndexedNode(
    const char *Name,
    uint32_t NameLen,
    const char *Prefix,
    uint32_t *OutIndex)
{
    size_t pLen = strlen(Prefix);
    uint32_t actualLen = 0;

    while (actualLen < NameLen && Name[actualLen] != '\0') {
        actualLen++;
    }
    if (actualLen < pLen) {
        return FALSE;
    }
    if (memcmp(Name, Prefix, pLen) != 0) {
        return FALSE;
    }
    if (actualLen == pLen) {
        /* Unindexed node (e.g. /arm-io/dcpext, /arm-io/dart-dcpext on M1/M2/M3) -> slot 0 */
        *OutIndex = 0u;
        return TRUE;
    }
    if (actualLen == pLen + 1u && Name[pLen] >= '0' && Name[pLen] < (char)('0' + DISPEXT_ADT_MAX_SLOTS)) {
        *OutIndex = (uint32_t)(Name[pLen] - '0');
        return TRUE;
    }
    return FALSE;
}

static uint64_t DispExtTranslateArmIoBus(const DISPEXT_ADT_SCAN *Scan, uint64_t BusAddr)
{
    uint32_t i;
    for (i = 0; i < Scan->RangeCount; i++) {
        uint64_t start = Scan->Ranges[i].BusAddr;
        uint64_t size  = Scan->Ranges[i].Size;
        if (BusAddr >= start && (BusAddr - start) < size) {
            return Scan->Ranges[i].ParentAddr + (BusAddr - start);
        }
    }
    return BusAddr;
}

static int DispExtAdtScanCallback(
    const char *const *Path,
    const uint32_t *PathLen,
    uint32_t Depth,
    const char *PropName,
    const uint8_t *PropVal,
    uint32_t PropSize,
    uint32_t PropRawSize,
    void *UserCtx)
{
    DISPEXT_ADT_SCAN *Scan = (DISPEXT_ADT_SCAN *)UserCtx;
    uint32_t slot = 0;
    (void)PropRawSize;

    if (Depth == 1u && AppleAdtStrEq(Path[1], PathLen[1], "arm-io")) {
        if (AppleAdtStrEq(PropName, 32u, "ranges") && PropSize >= 24u) {
            uint32_t n = PropSize / 24u;
            uint32_t i;
            if (n > DISPEXT_ADT_MAX_RANGES) n = DISPEXT_ADT_MAX_RANGES;
            Scan->RangeCount = n;
            for (i = 0; i < n; i++) {
                const uint8_t *e = PropVal + (size_t)i * 24u;
                Scan->Ranges[i].BusAddr    = AppleAdtRd64(e + 0u);
                Scan->Ranges[i].ParentAddr = AppleAdtRd64(e + 8u);
                Scan->Ranges[i].Size       = AppleAdtRd64(e + 16u);
            }
        }
        return 1;
    }

    if (Depth < 2u || !AppleAdtStrEq(Path[1], PathLen[1], "arm-io")) {
        return 1;
    }

    if (Depth == 2u) {
        if (DispExtMatchIndexedNode(Path[2], PathLen[2], "dcpext", &slot)) {
            if (AppleAdtStrEq(PropName, 32u, "reg") && PropSize >= 16u) {
                Scan->Slots[slot].CoprocBus  = AppleAdtRd64(PropVal + 0u);
                Scan->Slots[slot].CoprocSize = AppleAdtRd64(PropVal + 8u);
                Scan->Slots[slot].HasCoproc  = TRUE;
            }
        } else if (DispExtMatchIndexedNode(Path[2], PathLen[2], "dart-dcpext", &slot)) {
            if (AppleAdtStrEq(PropName, 32u, "reg") && PropSize >= 16u) {
                Scan->Slots[slot].DcpDartBus  = AppleAdtRd64(PropVal + 0u);
                Scan->Slots[slot].DcpDartSize = AppleAdtRd64(PropVal + 8u);
                Scan->Slots[slot].HasDcpDart  = TRUE;
            } else if (AppleAdtStrEq(PropName, 32u, "compatible")) {
                if (AppleAdtCompatListContains(PropVal, PropSize, "dart,t8020")) {
                    Scan->Slots[slot].DcpDartIsT8020 = TRUE;
                } else if (AppleAdtCompatListContains(PropVal, PropSize, "dart,t6000")) {
                    Scan->Slots[slot].DcpDartIsT6000 = TRUE;
                }
            }
        } else if (DispExtMatchIndexedNode(Path[2], PathLen[2], "dart-dispext", &slot)) {
            if (AppleAdtStrEq(PropName, 32u, "reg") && PropSize >= 16u) {
                Scan->Slots[slot].DispDartBus  = AppleAdtRd64(PropVal + 0u);
                Scan->Slots[slot].DispDartSize = AppleAdtRd64(PropVal + 8u);
                Scan->Slots[slot].HasDispDart  = TRUE;
            } else if (AppleAdtStrEq(PropName, 32u, "compatible")) {
                if (AppleAdtCompatListContains(PropVal, PropSize, "dart,t8020")) {
                    Scan->Slots[slot].DispDartIsT8020 = TRUE;
                } else if (AppleAdtCompatListContains(PropVal, PropSize, "dart,t6000")) {
                    Scan->Slots[slot].DispDartIsT6000 = TRUE;
                }
            }
        }
        return 1;
    }

    if (Depth == 3u) {
        uint32_t childSlot = 0;
        if (DispExtMatchIndexedNode(Path[2], PathLen[2], "dart-dcpext", &slot)) {
            if (DispExtMatchIndexedNode(Path[3], PathLen[3], "mapper-dcpext", &childSlot) &&
                AppleAdtStrEq(PropName, 32u, "reg") && PropSize >= 4u) {
                Scan->Slots[slot].DcpDartSid = AppleAdtRd32(PropVal);
                Scan->Slots[slot].HasDcpSid  = TRUE;
            }
        } else if (DispExtMatchIndexedNode(Path[2], PathLen[2], "dart-dispext", &slot)) {
            if (DispExtMatchIndexedNode(Path[3], PathLen[3], "mapper-dispext", &childSlot) &&
                AppleAdtStrEq(PropName, 32u, "reg") && PropSize >= 4u) {
                Scan->Slots[slot].DispDartSid = AppleAdtRd32(PropVal);
                Scan->Slots[slot].HasDispSid  = TRUE;
            }
        }
    }
    return 1;
}

static VOID DispExtPublishHwTelemetry(_In_ PDISPEXT_CONTEXT Ctx)
{
    WDFKEY Key = NULL;
    NTSTATUS St;
    DECLARE_CONST_UNICODE_STRING(vHwSource,   L"HwSource");
    DECLARE_CONST_UNICODE_STRING(vChipId,     L"ChipId");
    DECLARE_CONST_UNICODE_STRING(vPortIndex,  L"PortIndex");
    DECLARE_CONST_UNICODE_STRING(vCoprocPaLo, L"CoprocPaLo");
    DECLARE_CONST_UNICODE_STRING(vCoprocPaHi, L"CoprocPaHi");
    DECLARE_CONST_UNICODE_STRING(vDcpDartSid, L"DcpDartSid");
    DECLARE_CONST_UNICODE_STRING(vDispDartSid, L"DispDartSid");

    St = WdfDeviceOpenRegistryKey(
        Ctx->Device, PLUGPLAY_REGKEY_DEVICE, KEY_SET_VALUE, WDF_NO_OBJECT_ATTRIBUTES, &Key);
    if (!NT_SUCCESS(St) || Key == NULL) {
        return;
    }
    (VOID)WdfRegistryAssignULong(Key, &vHwSource, Ctx->HwSource);
    (VOID)WdfRegistryAssignULong(Key, &vChipId, Ctx->ChipId);
    (VOID)WdfRegistryAssignULong(Key, &vPortIndex, Ctx->PortIndex);
    (VOID)WdfRegistryAssignULong(Key, &vCoprocPaLo, (ULONG)(Ctx->CoprocPa & 0xFFFFFFFFULL));
    (VOID)WdfRegistryAssignULong(Key, &vCoprocPaHi, (ULONG)(Ctx->CoprocPa >> 32));
    (VOID)WdfRegistryAssignULong(Key, &vDcpDartSid, Ctx->DcpDartSid);
    (VOID)WdfRegistryAssignULong(Key, &vDispDartSid, Ctx->DispDartSid);
    WdfRegistryClose(Key);
}

static NTSTATUS DispExtResolveHardware(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    DISPEXT_ADT_SCAN *Scan = NULL;
    uint32_t ChipId = 0;
    BOOLEAN AdtOk = FALSE;
    uint32_t SlotIdx = (Ctx->PortIndex < DISPEXT_ADT_MAX_SLOTS) ? Ctx->PortIndex : 0u;
    DISPEXT_ADT_SLOT Chosen;

    RtlZeroMemory(&Chosen, sizeof(Chosen));
    Ctx->MboxOffset = DISPEXT_DEFAULT_MBOX_OFF;

    /* Probe live Aura EL2 ADT (36-bit M1/M2 or 42-bit M1 Pro/Max - M6) */
    {
        PHYSICAL_ADDRESS AdtPa;
        const uint8_t *AdtProbe = NULL;
#if defined(_M_ARM64)
        uint64_t Mmfr0 = (uint64_t)_ReadStatusReg(ARM64_SYSREG(3, 0, 0, 7, 0));
        AdtPa.QuadPart = (LONGLONG)AppleAdtAuraEl2PaFromMmfr0(Mmfr0);
#else
        AdtPa.QuadPart = (LONGLONG)APPLE_ADT_AURA_EL2_PA;
#endif
        AdtProbe = (const uint8_t *)MmMapIoSpaceEx(AdtPa, APPLE_ADT_PROBE_BYTES, PAGE_READONLY);
        if (AdtProbe != NULL) {
            ChipId = AppleAdtDetectChipId(AdtProbe, APPLE_ADT_PROBE_BYTES);
            MmUnmapIoSpace((PVOID)AdtProbe, APPLE_ADT_PROBE_BYTES);
        }
        if (ChipId != 0u) {
            uint32_t FullSize = AppleAdtMapBytesForChip(ChipId);
            const uint8_t *AdtFull = (const uint8_t *)MmMapIoSpaceEx(AdtPa, FullSize, PAGE_READONLY);
            Ctx->ChipId = ChipId;
            if (AdtFull != NULL) {
                Scan = (DISPEXT_ADT_SCAN *)ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*Scan), DISPEXT_TAG);
                if (Scan != NULL) {
                    RtlZeroMemory(Scan, sizeof(*Scan));
                    if (AppleAdtWalkProps(AdtFull, FullSize, DispExtAdtScanCallback, Scan)) {
                        const DISPEXT_ADT_SLOT *s = &Scan->Slots[SlotIdx];
                        if (!(s->HasCoproc && s->HasDcpDart && s->HasDispDart) && SlotIdx != 0u) {
                            /* Single-dcpext SoCs (M1/M2/M3) route any USB-C port through slot 0 */
                            s = &Scan->Slots[0];
                        }
                        if (s->HasCoproc && s->HasDcpDart && s->HasDispDart) {
                            Chosen = *s;
                            AdtOk = TRUE;
                        }
                    }
                }
                MmUnmapIoSpace((PVOID)AdtFull, FullSize);
            }
        }
    }

    /* Tier 1: PnP _CRS memory descriptors (Coproc, DcpDart, DispDart) */
    if (Ctx->PnpMemCount >= 3u && Ctx->PnpMemLen[0] >= (DISPEXT_DEFAULT_MBOX_OFF + 0x4000u)) {
        Ctx->CoprocPa        = (uint64_t)Ctx->PnpMemPa[0].QuadPart;
        Ctx->CoprocSize      = (Ctx->PnpMemLen[0] >= 0x10000u) ? 0x10000u : Ctx->PnpMemLen[0];
        Ctx->DcpDartPa       = (uint64_t)Ctx->PnpMemPa[1].QuadPart;
        Ctx->DcpDartSize     = Ctx->PnpMemLen[1];
        Ctx->DispDartPa      = (uint64_t)Ctx->PnpMemPa[2].QuadPart;
        Ctx->DispDartSize    = Ctx->PnpMemLen[2];
        Ctx->DcpDartIsT6000  = AdtOk ? Chosen.DcpDartIsT6000 : FALSE;
        Ctx->DispDartIsT6000 = AdtOk ? Chosen.DispDartIsT6000 : FALSE;
        Ctx->DcpDartIsT8020  = AdtOk ? Chosen.DcpDartIsT8020 : FALSE;
        Ctx->DispDartIsT8020 = AdtOk ? Chosen.DispDartIsT8020 : FALSE;
        Ctx->DcpDartSid      = (AdtOk && Chosen.HasDcpSid) ? Chosen.DcpDartSid : T8142_DART_DCPEXT0_SID;
        Ctx->DispDartSid     = (AdtOk && Chosen.HasDispSid) ? Chosen.DispDartSid : T8142_DART_DISPEXT0_SID;
        Ctx->HwSource        = DISPEXT_HW_SOURCE_PNP;
    } else if (AdtOk && Scan != NULL && Chosen.CoprocSize >= (DISPEXT_DEFAULT_MBOX_OFF + 0x4000u)) {
        /* Tier 2: Dynamic live ADT discovery across all Apple Silicon M1-M6 SoCs */
        uint64_t copSz  = (Chosen.CoprocSize >= 0x10000u) ? 0x10000u : Chosen.CoprocSize;
        uint64_t dcpSz  = (Chosen.DcpDartSize >= 0x4000u && Chosen.DcpDartSize <= 0x40000u)
                              ? Chosen.DcpDartSize : 0x4000u;
        uint64_t dispSz = (Chosen.DispDartSize >= 0x4000u && Chosen.DispDartSize <= 0x40000u)
                              ? Chosen.DispDartSize : 0x4000u;

        Ctx->CoprocPa        = DispExtTranslateArmIoBus(Scan, Chosen.CoprocBus);
        Ctx->CoprocSize      = (SIZE_T)copSz;
        Ctx->DcpDartPa       = DispExtTranslateArmIoBus(Scan, Chosen.DcpDartBus);
        Ctx->DcpDartSize     = (SIZE_T)dcpSz;
        Ctx->DispDartPa      = DispExtTranslateArmIoBus(Scan, Chosen.DispDartBus);
        Ctx->DispDartSize    = (SIZE_T)dispSz;
        Ctx->DcpDartIsT6000  = Chosen.DcpDartIsT6000;
        Ctx->DispDartIsT6000 = Chosen.DispDartIsT6000;
        Ctx->DcpDartIsT8020  = Chosen.DcpDartIsT8020;
        Ctx->DispDartIsT8020 = Chosen.DispDartIsT8020;
        Ctx->DcpDartSid      = Chosen.HasDcpSid ? Chosen.DcpDartSid
                                                : (Chosen.DcpDartIsT6000 ? 0u : T8142_DART_DCPEXT0_SID);
        Ctx->DispDartSid     = Chosen.HasDispSid ? Chosen.DispDartSid : 0u;
        Ctx->HwSource        = DISPEXT_HW_SOURCE_ADT;
    } else if (ChipId == 0u || ChipId == 0x8142u) {
        /* Tier 3: T8142 fallback when ADT is unavailable */
        BOOLEAN IsPort0 = (Ctx->PortIndex == 0u);
        Ctx->CoprocPa        = IsPort0 ? T8142_DCPEXT0_COPROC_PA : T8142_DCPEXT1_COPROC_PA;
        Ctx->CoprocSize      = IsPort0 ? T8142_DCPEXT0_COPROC_SIZE : T8142_DCPEXT1_COPROC_SIZE;
        Ctx->DcpDartPa       = IsPort0 ? T8142_DART_DCPEXT0_PA : T8142_DART_DCPEXT1_PA;
        Ctx->DcpDartSize     = IsPort0 ? T8142_DART_DCPEXT0_SIZE : T8142_DART_DCPEXT1_SIZE;
        Ctx->DispDartPa      = IsPort0 ? T8142_DART_DISPEXT0_PA : T8142_DART_DISPEXT1_PA;
        Ctx->DispDartSize    = IsPort0 ? T8142_DART_DISPEXT0_SIZE : T8142_DART_DISPEXT1_SIZE;
        Ctx->DcpDartIsT6000  = FALSE;
        Ctx->DispDartIsT6000 = FALSE;
        Ctx->DcpDartIsT8020  = FALSE;
        Ctx->DispDartIsT8020 = FALSE;
        Ctx->DcpDartSid      = IsPort0 ? T8142_DART_DCPEXT0_SID : T8142_DART_DCPEXT1_SID;
        Ctx->DispDartSid     = IsPort0 ? T8142_DART_DISPEXT0_SID : T8142_DART_DISPEXT1_SID;
        Ctx->HwSource        = DISPEXT_HW_SOURCE_FALLBACK;
    } else {
        if (Scan != NULL) {
            ExFreePoolWithTag(Scan, DISPEXT_TAG);
        }
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    if (Scan != NULL) {
        ExFreePoolWithTag(Scan, DISPEXT_TAG);
    }

    /* dart,t8020 (36-bit M1 / T8103) uses shift-14 PTEs, DISABLE_SP, and < 4 GiB IOVA;
     * fail closed until T8020 handoff support is wired into AppleDisplayDartPlatform. */
    if (Ctx->DcpDartIsT8020 || Ctx->DispDartIsT8020) {
        DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_WARNING_LEVEL,
                   "AppleDisplayExt: chip=0x%04x uses dart,t8020 (36-bit M1) which is not yet supported; failing closed\n",
                   Ctx->ChipId);
        return STATUS_NOT_SUPPORTED;
    }

    DbgPrintEx(DPFLTR_IHVDRIVER_ID, DPFLTR_INFO_LEVEL,
               "AppleDisplayExt: hw src=%u chip=0x%04x port=%u coproc=0x%llx+0x%Ix "
               "dcpDart=0x%llx(sid=%u,t6k=%u) dispDart=0x%llx(sid=%u,t6k=%u)\n",
               Ctx->HwSource, Ctx->ChipId, Ctx->PortIndex,
               (unsigned long long)Ctx->CoprocPa, Ctx->CoprocSize,
               (unsigned long long)Ctx->DcpDartPa, Ctx->DcpDartSid, Ctx->DcpDartIsT6000 ? 1u : 0u,
               (unsigned long long)Ctx->DispDartPa, Ctx->DispDartSid, Ctx->DispDartIsT6000 ? 1u : 0u);
    DispExtPublishHwTelemetry(Ctx);
    return STATUS_SUCCESS;
}

static VOID DispExtTeardownLink(_Inout_ PDISPEXT_CONTEXT Ctx);

static NTSTATUS DispExtBringupPipeline(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    NTSTATUS Status;
    int rc;
    ULONG Polls;
    uint8_t Req[128];
    uint8_t Resp[4096];
    size_t ReqLen, RespLen;
    uint8_t ConnCmd[ASI_DCPDPTX_CONNECTION_CMD_SIZE];
    uint8_t HpdCmd[ASI_DCPDPTX_HOTPLUG_CMD_SIZE];
    bool Hpd = false;
    uint32_t TimingCnt = 0, ColorCnt = 0;
    uint32_t BestIdx = 0;
    uint32_t BestScore = 0;
    uint32_t i;

    /* Step 1: Select active USB-C port, resolve MMIO via PnP/ADT, and map registers */
    if (Ctx->CoprocBase == NULL) {
        PHYSICAL_ADDRESS Pa;
        APPLE_TYPEC_STATUS_RESPONSE TcSt;
        uint32_t SelectedPort = 0xFFFFFFFFu;

        RtlZeroMemory(&TcSt, sizeof(TcSt));
        if (NT_SUCCESS(DispExtCallTypeCIoctl(
                IOCTL_APPLE_TYPEC_GET_STATUS, NULL, 0, &TcSt, sizeof(TcSt)))) {
            for (i = 0; i < APPLE_TYPEC_MAX_PORTS; i++) {
                if (TcSt.Ports[i].Present == 1u && TcSt.Ports[i].DpConn != 0u) {
                    SelectedPort = i;
                    break;
                }
            }
            if (SelectedPort == 0xFFFFFFFFu) {
                for (i = 0; i < APPLE_TYPEC_MAX_PORTS; i++) {
                    if (TcSt.Ports[i].Present == 1u) {
                        SelectedPort = i;
                        break;
                    }
                }
            }
        }
        if (SelectedPort != 0xFFFFFFFFu) {
            Ctx->PortIndex = SelectedPort;
            Ctx->Status.PortIndex = SelectedPort;
        }

        Ctx->Status.LastStep = STEP_MAP_MMIO;
        Status = DispExtResolveHardware(Ctx);
        if (!NT_SUCCESS(Status)) {
            Ctx->Status.LastError = (int32_t)Status;
            return Status;
        }

        Pa.QuadPart = (LONGLONG)Ctx->CoprocPa;
        Ctx->CoprocBase = (PUCHAR)MmMapIoSpaceEx(Pa, Ctx->CoprocSize, PAGE_READWRITE | PAGE_NOCACHE);

        Pa.QuadPart = (LONGLONG)Ctx->DcpDartPa;
        Ctx->DcpDartBase = (PUCHAR)MmMapIoSpaceEx(Pa, Ctx->DcpDartSize, PAGE_READWRITE | PAGE_NOCACHE);

        Pa.QuadPart = (LONGLONG)Ctx->DispDartPa;
        Ctx->DispDartBase = (PUCHAR)MmMapIoSpaceEx(Pa, Ctx->DispDartSize, PAGE_READWRITE | PAGE_NOCACHE);

        if (!Ctx->CoprocBase || !Ctx->DcpDartBase || !Ctx->DispDartBase) {
            if (Ctx->CoprocBase != NULL) {
                MmUnmapIoSpace(Ctx->CoprocBase, Ctx->CoprocSize);
                Ctx->CoprocBase = NULL;
            }
            if (Ctx->DcpDartBase != NULL) {
                MmUnmapIoSpace(Ctx->DcpDartBase, Ctx->DcpDartSize);
                Ctx->DcpDartBase = NULL;
            }
            if (Ctx->DispDartBase != NULL) {
                MmUnmapIoSpace(Ctx->DispDartBase, Ctx->DispDartSize);
                Ctx->DispDartBase = NULL;
            }
            Ctx->Status.LastError = (int32_t)STATUS_INSUFFICIENT_RESOURCES;
            return STATUS_INSUFFICIENT_RESOURCES;
        }
    }

    /* Step 2: Attach DARTs (non-destructive handoff, supporting T8110 and T6000) */
    if (!Ctx->DcpDart.Attached || !Ctx->DispDart.Attached ||
        (Ctx->DcpDartIsT6000 && Ctx->DcpDart.Runtime.window_count == 0u) ||
        (Ctx->DispDartIsT6000 && Ctx->DispDart.Runtime.window_count == 0u)) {
        BOOLEAN RunDcpProbe = !Ctx->DcpDart.Attached ||
                              (Ctx->DcpDartIsT6000 && Ctx->DcpDart.Runtime.window_count == 0u);
        Ctx->Status.LastStep = STEP_ATTACH_DARTS;

        if (!Ctx->DcpDart.Attached) {
            Status = Ctx->DcpDartIsT6000
                ? AppleDisplayDartPlatformAttachT6000Mmio(&Ctx->DcpDart, Ctx->DcpDartBase, Ctx->DcpDartSize, Ctx->DcpDartSid)
                : AppleDisplayDartPlatformAttach(&Ctx->DcpDart, Ctx->DcpDartBase, Ctx->DcpDartSize, Ctx->DcpDartSid);
            if (!NT_SUCCESS(Status)) {
                Ctx->Status.LastError = (int32_t)Status;
                return Status;
            }
        }
        if (!Ctx->DispDart.Attached) {
            Status = Ctx->DispDartIsT6000
                ? AppleDisplayDartPlatformAttachT6000Mmio(&Ctx->DispDart, Ctx->DispDartBase, Ctx->DispDartSize, Ctx->DispDartSid)
                : AppleDisplayDartPlatformAttach(&Ctx->DispDart, Ctx->DispDartBase, Ctx->DispDartSize, Ctx->DispDartSid);
            if (!NT_SUCCESS(Status)) {
                Ctx->Status.LastError = (int32_t)Status;
                return Status;
            }
        }
        /*
         * AppleDisplayDartPlatformAttachT6000Mmio() maps RootVa without initializing
         * Platform->Runtime; select a mutually free L1 IOVA window across both T6000
         * DART roots and initialize handoff (matching AppleDisplayDcpPlatform.c).
         */
        if ((Ctx->DcpDartIsT6000 && Ctx->DcpDart.Runtime.window_count == 0u) ||
            (Ctx->DispDartIsT6000 && Ctx->DispDart.Runtime.window_count == 0u)) {
            uint64_t ChosenIovaBase = 0u;
            uint32_t Slot;
            const uint64_t *DcpRoot  = (const uint64_t *)Ctx->DcpDart.RootVa;
            const uint64_t *DispRoot = (const uint64_t *)Ctx->DispDart.RootVa;

            if (DcpRoot == NULL || DispRoot == NULL) {
                Ctx->Status.LastError = (int32_t)STATUS_DEVICE_CONFIGURATION_ERROR;
                return STATUS_DEVICE_CONFIGURATION_ERROR;
            }
            for (Slot = 8u; Slot <= 118u; Slot++) {
                uint32_t Run;
                BOOLEAN FreeRun = TRUE;
                for (Run = 0u; Run < NTASI_DART_HANDOFF_MAX_WINDOWS; Run++) {
                    if (DcpRoot[Slot + Run] != 0u || DispRoot[Slot + Run] != 0u) {
                        FreeRun = FALSE;
                        break;
                    }
                }
                if (FreeRun) {
                    ChosenIovaBase = (uint64_t)Slot * NTASI_DART_HANDOFF_WINDOW_SIZE;
                    break;
                }
            }
            if (ChosenIovaBase == 0u) {
                Ctx->Status.LastError = (int32_t)STATUS_DEVICE_CONFIGURATION_ERROR;
                return STATUS_DEVICE_CONFIGURATION_ERROR;
            }
            if (Ctx->DcpDartIsT6000 && Ctx->DcpDart.Runtime.window_count == 0u) {
                Status = AppleDisplayDartPlatformInitHandoff(
                    &Ctx->DcpDart, ChosenIovaBase, APPLE_DISPLAY_DART_IOVA_LENGTH);
                if (!NT_SUCCESS(Status)) {
                    Ctx->Status.LastError = (int32_t)Status;
                    return Status;
                }
            }
            if (Ctx->DispDartIsT6000 && Ctx->DispDart.Runtime.window_count == 0u) {
                Status = AppleDisplayDartPlatformInitHandoff(
                    &Ctx->DispDart, ChosenIovaBase, APPLE_DISPLAY_DART_IOVA_LENGTH);
                if (!NT_SUCCESS(Status)) {
                    Ctx->Status.LastError = (int32_t)Status;
                    return Status;
                }
            }
        }
        if (RunDcpProbe) {
            /* Verify DART handoff map works on dart-dcpext before booting RTKit */
            DISPEXT_DMA_BUF Probe;
            uint8_t *Va = NULL;
            uint64_t *Phys = NULL;
            size_t Pages = 0, Rounded = 0;
            uint64_t TestIova = 0;
            int MapRc;
            RtlZeroMemory(&Probe, sizeof(Probe));
            if (DispExtAllocContigPages(16384u, MmNonCached, &Va, &Phys, &Pages, &Rounded) != 0) {
                Ctx->Status.LastError = -901;
                return STATUS_INSUFFICIENT_RESOURCES;
            }
            MapRc = ntasi_dart_handoff_map_pages(&Ctx->DcpDart.Runtime, Phys, Pages, &TestIova);
            Ctx->Status.FbIova[1] = TestIova;
            if (MapRc != 0) {
                Ctx->Status.LastError = -900 - MapRc;
                Ctx->Status.ActiveStride = (uint32_t)MapRc;
                Ctx->Status.FbIova[0] = Phys[0];
                DispExtFreeContigPages(Va, Phys, Pages);
                return STATUS_UNSUCCESSFUL;
            }
            (void)ntasi_dart_handoff_unmap(&Ctx->DcpDart.Runtime, TestIova, Rounded);
            DispExtFreeContigPages(Va, Phys, Pages);
        }
    }

    /* Step 3: Wake RTKit (NTASI_RTKIT_BOOT_MODE_WAKE) */
    if (Ctx->Status.State < APPLE_DISPEXT_STATE_RTKIT_UP) {
        struct ntasi_asc_ops AscOps;
        struct asi_dcp_rtkit_transport_ops RtkitOps;
        struct asi_dcp_afk_transport_ops AfkOps;
        struct asi_dcp_iboot_runtime_ops IbootOps;

        Ctx->Status.LastStep = STEP_RTKIT_BOOT;
        RtlZeroMemory(&AscOps, sizeof(AscOps));
        AscOps.cpu_read32 = DispExtAscCpuRead32;
        AscOps.cpu_write32 = DispExtAscCpuWrite32;
        AscOps.mailbox_read32 = DispExtAscMboxRead32;
        AscOps.mailbox_read64 = DispExtAscMboxRead64;
        AscOps.mailbox_write64 = DispExtAscMboxWrite64;
        AscOps.mailbox_write_pair = DispExtAscMboxWritePair;
        AscOps.service = DispExtAscService;

        rc = ntasi_asc_init_variant(&Ctx->Asc, &AscOps, &ntasi_asc_hw_v4, Ctx, 200000u);
        if (rc != 0) {
            Ctx->Status.LastError = rc;
            return STATUS_UNSUCCESSFUL;
        }

        RtlZeroMemory(&RtkitOps, sizeof(RtkitOps));
        RtkitOps.allocate_pages = DispExtRtkitAllocPages;
        RtkitOps.release_pages = DispExtRtkitReleasePages;
        RtkitOps.crashed = DispExtRtkitCrashed;

        rc = asi_dcp_rtkit_transport_init(&Ctx->Rtkit, &Ctx->DcpDart.Runtime, &Ctx->Asc, &RtkitOps, Ctx, 200000u);
        if (rc != 0) {
            Ctx->Status.LastError = rc;
            return STATUS_UNSUCCESSFUL;
        }
        Ctx->Rtkit.rtkit.boot_mode =
            ((DispExtAscCpuRead32(Ctx, NTASI_ASC_CPU_CONTROL) & NTASI_ASC_CPU_CONTROL_START) != 0u)
                ? NTASI_RTKIT_BOOT_MODE_WAKE
                : NTASI_RTKIT_BOOT_MODE_COLD;
        Ctx->Rtkit.rtkit.compat_flags = NTASI_RTKIT_COMPAT_LINUX_DCP_T8142;

        rc = asi_dcp_rtkit_transport_boot(&Ctx->Rtkit);
        if (rc != 0) {
            /* Encode rtkit boot_step (high 16 bits) + cpu_control (low 16 bits) in ActiveStride for debug */
            Ctx->Status.ActiveStride = ((uint32_t)Ctx->Rtkit.rtkit.boot_step << 16) |
                                       (Ctx->Rtkit.rtkit.cpu_control_before_start & 0xFFFFu);
            Ctx->Status.FbIova[0] = ((uint64_t)Ctx->Rtkit.rtkit.cpu_status_before_start << 32) |
                                    Ctx->Rtkit.rtkit.last_rx_endpoint;
            Ctx->Status.FbIova[1] = Ctx->Rtkit.rtkit.last_rx_payload;
            Ctx->Status.LastError = rc;
            return STATUS_UNSUCCESSFUL;
        }
        Ctx->Status.RtkitEndpointsMask =
            ((uint64_t)Ctx->Rtkit.rtkit.advertised_endpoints[1] << 32) |
            (uint64_t)Ctx->Rtkit.rtkit.advertised_endpoints[0];
        Ctx->Status.State = APPLE_DISPEXT_STATE_RTKIT_UP;

        /* Step 4: Start AFK on EP 0x20 (System), 0x23 (iBoot), 0x24 (DPTX Ctrl), 0x2a (DPTX) */
        Ctx->Status.LastStep = STEP_START_AFK;
        RtlZeroMemory(&AfkOps, sizeof(AfkOps));
        AfkOps.allocate_pages = DispExtAfkAllocPages;
        AfkOps.release_pages = DispExtAfkReleasePages;
        AfkOps.send = DispExtAfkSend;
        AfkOps.read_barrier = DispExtMemoryBarrier;
        AfkOps.write_barrier = DispExtMemoryBarrier;

        (void)asi_dcp_afk_transport_init(&Ctx->AfkSystem, &Ctx->DcpDart.Runtime, DISPEXT_EP_SYSTEM, &AfkOps, Ctx);
        (void)asi_dcp_afk_transport_init(&Ctx->AfkIboot, &Ctx->DcpDart.Runtime, DISPEXT_EP_IBOOT, &AfkOps, Ctx);
        (void)asi_dcp_afk_transport_init(&Ctx->AfkDptxCtrl, &Ctx->DcpDart.Runtime, DISPEXT_EP_DPTX_CTRL, &AfkOps, Ctx);
        (void)asi_dcp_afk_transport_init(&Ctx->AfkDptx, &Ctx->DcpDart.Runtime, DISPEXT_EP_DPTX, &AfkOps, Ctx);

        /* Start 0x2d remote allocator first if advertised (prevents DART faults on T8142) */
        if ((Ctx->Status.RtkitEndpointsMask & (UINT64_C(1) << DISPEXT_EP_REMOTE_ALLOC)) != 0u) {
            (void)ntasi_rtkit_runtime_start_endpoint(&Ctx->Rtkit.rtkit, DISPEXT_EP_REMOTE_ALLOC);
        }
        (void)ntasi_rtkit_runtime_start_endpoint(&Ctx->Rtkit.rtkit, DISPEXT_EP_SYSTEM);
        (void)ntasi_rtkit_runtime_start_endpoint(&Ctx->Rtkit.rtkit, DISPEXT_EP_IBOOT);
        (void)ntasi_rtkit_runtime_start_endpoint(&Ctx->Rtkit.rtkit, DISPEXT_EP_DPTX_CTRL);
        (void)ntasi_rtkit_runtime_start_endpoint(&Ctx->Rtkit.rtkit, DISPEXT_EP_DPTX);

        (void)asi_dcp_afk_transport_start(&Ctx->AfkSystem);
        (void)asi_dcp_afk_transport_start(&Ctx->AfkIboot);
        (void)asi_dcp_afk_transport_start(&Ctx->AfkDptxCtrl);
        (void)asi_dcp_afk_transport_start(&Ctx->AfkDptx);

        /* Wait for all 4 AFK endpoints (0x20, 0x23, 0x24, 0x2a) to reach STARTED */
        for (Polls = 0; Polls < 3000u; Polls++) {
            DispExtPumpOnce(Ctx);
            if (Ctx->AfkSystem.afk.state == NTASI_AFK_STATE_STARTED &&
                Ctx->AfkIboot.afk.state == NTASI_AFK_STATE_STARTED &&
                Ctx->AfkDptxCtrl.afk.state == NTASI_AFK_STATE_STARTED &&
                Ctx->AfkDptx.afk.state == NTASI_AFK_STATE_STARTED) {
                break;
            }
            DispExtSleepMs(1u);
        }
        if (Ctx->AfkSystem.afk.state != NTASI_AFK_STATE_STARTED ||
            Ctx->AfkIboot.afk.state != NTASI_AFK_STATE_STARTED ||
            Ctx->AfkDptxCtrl.afk.state != NTASI_AFK_STATE_STARTED ||
            Ctx->AfkDptx.afk.state != NTASI_AFK_STATE_STARTED) {
            Ctx->Status.ActiveStride =
                ((uint32_t)(Ctx->AfkSystem.afk.state & 0xFFu) << 24) |
                ((uint32_t)(Ctx->AfkIboot.afk.state & 0xFFu) << 16) |
                ((uint32_t)(Ctx->AfkDptxCtrl.afk.state & 0xFFu) << 8) |
                (uint32_t)(Ctx->AfkDptx.afk.state & 0xFFu);
            Ctx->Status.LastError = -152;
            return STATUS_IO_TIMEOUT;
        }

        /* Allocate OOL TX/RX buffers for EP 0x2a (DPTX) and EP 0x23 (iBoot AFKV2) */
        Status = DispExtAllocAndMapDmaBuf(&Ctx->DcpDart.Runtime, DISPEXT_OOL_BUF_SIZE, MmNonCached, &Ctx->DptxTxBuf);
        if (!NT_SUCCESS(Status)) {
            Ctx->Status.LastError = (int32_t)Status;
            return Status;
        }
        Status = DispExtAllocAndMapDmaBuf(&Ctx->DcpDart.Runtime, DISPEXT_OOL_BUF_SIZE, MmNonCached, &Ctx->DptxRxBuf);
        if (!NT_SUCCESS(Status)) {
            Ctx->Status.LastError = (int32_t)Status;
            return Status;
        }
        Status = DispExtAllocAndMapDmaBuf(&Ctx->DcpDart.Runtime, DISPEXT_OOL_BUF_SIZE, MmNonCached, &Ctx->IbootTxBuf);
        if (!NT_SUCCESS(Status)) {
            Ctx->Status.LastError = (int32_t)Status;
            return Status;
        }
        Status = DispExtAllocAndMapDmaBuf(&Ctx->DcpDart.Runtime, DISPEXT_OOL_BUF_SIZE, MmNonCached, &Ctx->IbootRxBuf);
        if (!NT_SUCCESS(Status)) {
            Ctx->Status.LastError = (int32_t)Status;
            return Status;
        }

        /* Init iBoot runtime */
        RtlZeroMemory(&IbootOps, sizeof(IbootOps));
        IbootOps.allocate_pages = DispExtIbootAllocPages;
        IbootOps.release_pages = DispExtIbootReleasePages;
        IbootOps.pump = DispExtPumpOnce;
        IbootOps.read_barrier = DispExtMemoryBarrier;
        IbootOps.write_barrier = DispExtMemoryBarrier;

        rc = asi_dcp_iboot_runtime_init(&Ctx->Iboot, &Ctx->AfkIboot, &Ctx->DcpDart.Runtime, &IbootOps, Ctx, 200000u);
        if (rc != 0) {
            Ctx->Status.LastError = rc;
            return STATUS_UNSUCCESSFUL;
        }

        /* Step 5: Discover dcpdptx-port-epic:0 (0x2a) and disp0/dispext-service (0x23) */
        Ctx->Status.LastStep = STEP_DISCOVER_SERVICES;
        for (Polls = 0; Polls < 2000u && !Ctx->DptxAnnounced; Polls++) {
            DispExtPumpOnce(Ctx);
            DispExtDrainSystemRx(Ctx);
            DispExtDrainIbootRx(Ctx);
            DispExtDrainDptxCtrlRx(Ctx);
            DispExtDrainDptxRx(Ctx);
            if (!Ctx->DptxAnnounced) {
                DispExtSleepMs(1u);
            }
        }
        Ctx->Status.ActiveStride =
            ((Ctx->SysRxCount & 0xFFu) << 24) |
            ((Ctx->CtrlRxCount & 0xFFu) << 16) |
            ((Ctx->DptxRxCount & 0xFFu) << 8) |
            (Ctx->DptxAnnounced ? 0x80u : 0u) |
            (Ctx->DptxChannel & 0x7Fu);
        if (!Ctx->DptxAnnounced) {
            Ctx->Status.FbIova[0] = Ctx->FirstDptxHdr ? Ctx->FirstDptxHdr : Ctx->FirstCtrlHdr;
            Ctx->Status.LastError = -201;
            return STATUS_IO_TIMEOUT;
        }
        /* Brief settle so all 0x23/0x24/0x2a OPEN handshakes complete */
        for (Polls = 0; Polls < 200u; Polls++) {
            DispExtPumpOnce(Ctx);
            DispExtDrainSystemRx(Ctx);
            DispExtDrainIbootRx(Ctx);
            DispExtDrainDptxCtrlRx(Ctx);
            DispExtDrainDptxRx(Ctx);
            DispExtSleepMs(1u);
        }
        Ctx->Status.State = APPLE_DISPEXT_STATE_DPTX_READY;
    }

    /* Step 6: Verify DP cable is connected, then DPTX validate_connection + connect */
    {
        APPLE_TYPEC_DP_STATE_REQUEST SReq;
        APPLE_TYPEC_DP_STATE_RESPONSE SResp;
        RtlZeroMemory(&SReq, sizeof(SReq));
        RtlZeroMemory(&SResp, sizeof(SResp));
        SReq.PortIndex = Ctx->PortIndex;
        if (NT_SUCCESS(DispExtCallTypeCIoctl(
                IOCTL_APPLE_TYPEC_DP_GET_STATE, &SReq, sizeof(SReq), &SResp, sizeof(SResp))) &&
            SResp.DpConn == 0u) {
            Ctx->Status.DpConnected = 0u;
            return STATUS_DEVICE_NOT_CONNECTED;
        }
        /* Ensure ATCPHY AUX + DPXBAR are active before asserting HPD to dcpext0 */
        {
            APPLE_TYPEC_DP_RATE_REQUEST RReq;
            RtlZeroMemory(&RReq, sizeof(RReq));
            RReq.PortIndex = Ctx->PortIndex;
            RReq.LinkRateMbps = (SResp.LinkRateMbps != 0u) ? SResp.LinkRateMbps : 5400u;
            RReq.BringXbarUp = 1u;
            (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_SET_RATE, &RReq, sizeof(RReq), NULL, 0);
            Ctx->LinkRateMbps = RReq.LinkRateMbps;
            Ctx->Status.LinkRateMbps = RReq.LinkRateMbps;
            Ctx->Status.ActiveLanes = (SResp.MaxLanes != 0u) ? SResp.MaxLanes : 2u;
        }
    }
    Ctx->Status.LastStep = STEP_DPTX_CONNECT;
    asi_dcpdptx_connection_cmd_pack(0x100u, asi_dcpdptx_target(0u, (uint8_t)Ctx->PortIndex, 0u, true), ConnCmd);
    (VOID)DispExtDptxSvcCall(Ctx, 0u, 12u, ConnCmd, sizeof(ConnCmd), 40u, sizeof(ConnCmd), 40u);
    Status = DispExtDptxSvcCall(Ctx, 0u, 11u, ConnCmd, sizeof(ConnCmd), 24u, sizeof(ConnCmd), 24u);
    if (NT_SUCCESS(Status)) {
        Ctx->Status.DpConnected = 1u;
    }

    /* Step 7: DPTX request_display */
    Ctx->Status.LastStep = STEP_DPTX_REQUEST_DISP;
    (VOID)DispExtDptxSvcCall(Ctx, 0u, 6u, NULL, 0u, 16u, 0u, 16u);

    /* Step 8: DPTX set_hpd(true) + brief pump for initial DP link training callbacks (Step 10 keeps pumping) */
    Ctx->Status.LastStep = STEP_DPTX_SET_HPD;
    asi_dcpdptx_hotplug_cmd_pack(true, HpdCmd);
    (VOID)DispExtDptxSvcCall(Ctx, 8u, 8u, HpdCmd, sizeof(HpdCmd), 12u, sizeof(HpdCmd), 12u);
    for (Polls = 0; Polls < 12u; Polls++) {
        DispExtPumpOnce(Ctx);
        DispExtDrainSystemRx(Ctx);
        DispExtDrainIbootRx(Ctx);
        DispExtDrainDptxCtrlRx(Ctx);
        DispExtDrainDptxRx(Ctx);
        DispExtSleepMs(1u);
    }

    /* Step 9: Discover 0x23 iBoot (AFKV2 or legacy v1) + SET_POWER(true) */
    Ctx->Status.LastStep = STEP_IBOOT_SET_POWER;
    if (!Ctx->IbootAnnounced) {
        for (Polls = 0; Polls < 500u && !Ctx->IbootAnnounced; Polls++) {
            DispExtPumpOnce(Ctx);
            DispExtDrainIbootRx(Ctx);
            DispExtDrainDptxRx(Ctx);
            if (!Ctx->IbootAnnounced) {
                DispExtSleepMs(1u);
            }
        }
    }
    if (!Ctx->IbootWireV2 && !Ctx->Iboot.service_ready) {
        rc = asi_dcp_iboot_runtime_discover(&Ctx->Iboot);
        if (rc != ASI_DCP_IBOOT_RUNTIME_OK) {
            Ctx->Status.LastError = rc;
            return STATUS_IO_TIMEOUT;
        }
    }
    ReqLen = asi_dcp_ib_set_power_pack(true, Req);
    rc = DispExtIbootCmd(Ctx, ASI_DCP_IB_OP_SET_POWER, Req, ReqLen, NULL, 0u, NULL, TRUE);
    if (rc == ASI_DCP_IBOOT_RUNTIME_OK) {
        Ctx->Status.PowerOn = 1u;
    } else {
        Ctx->Status.FbIova[1] = ((uint64_t)(uint32_t)rc << 32) | (uint64_t)Ctx->IbootReplyRetcode;
    }

    /* Step 10: Wait for HPD + modes (pumping EP 0x2a callbacks while DP link trains!) */
    Ctx->Status.LastStep = STEP_IBOOT_WAIT_HPD;
    for (Polls = 0; Polls < 160u; Polls++) {
        ULONG Sub;
        if (InterlockedCompareExchange(&Ctx->Stopping, 0, 0) != 0) {
            return STATUS_CANCELLED;
        }
        for (Sub = 0; Sub < 4u; Sub++) {
            DispExtPumpOnce(Ctx);
            DispExtDrainIbootRx(Ctx);
            DispExtDrainDptxRx(Ctx);
            DispExtSleepMs(1u);
        }

        ReqLen = asi_dcp_ib_get_hpd_pack(Req);
        RespLen = 0;
        rc = DispExtIbootCmd(
            Ctx, ASI_DCP_IB_OP_GET_HPD, Req, ReqLen, Resp, sizeof(Resp), &RespLen, FALSE);
        if (rc == ASI_DCP_IBOOT_RUNTIME_OK && RespLen >= ASI_DCP_IB_RXHDR_SIZE + ASI_DCP_GET_HPD_RESP_SIZE) {
            if (asi_dcp_ib_get_hpd_parse(
                    Resp + ASI_DCP_IB_RXHDR_SIZE, RespLen - ASI_DCP_IB_RXHDR_SIZE,
                    &Hpd, &TimingCnt, &ColorCnt) == ASI_DCP_OK) {
                Ctx->Status.Hpd = Hpd ? 1u : 0u;
                Ctx->Status.TimingModeCount = TimingCnt;
                Ctx->Status.ColorModeCount = ColorCnt;
                if (Hpd && TimingCnt > 0u) {
                    break;
                }
            }
        }
    }

    if (!Hpd || TimingCnt == 0u) {
        Ctx->Status.LastError = -202;
        DispExtTeardownLink(Ctx);
        return STATUS_DEVICE_NOT_CONNECTED;
    }
    Ctx->Status.State = APPLE_DISPEXT_STATE_HPD_HIGH;

    /* Step 11: Query timing & color modes */
    Ctx->Status.LastStep = STEP_IBOOT_GET_MODES;
    ReqLen = asi_dcp_ib_get_timing_modes_pack(Req);
    RespLen = 0;
    rc = DispExtIbootCmd(
        Ctx, ASI_DCP_IB_OP_GET_TIMING_MODES, Req, ReqLen, Resp, sizeof(Resp), &RespLen, FALSE);
    if (rc != ASI_DCP_IBOOT_RUNTIME_OK || RespLen <= ASI_DCP_IB_RXHDR_SIZE) {
        Ctx->Status.LastError = rc;
        return STATUS_IO_DEVICE_ERROR;
    }
    {
        const uint8_t *Body = Resp + ASI_DCP_IB_RXHDR_SIZE;
        size_t BodyLen = RespLen - ASI_DCP_IB_RXHDR_SIZE;
        uint32_t Count = 0;
        (void)asi_dcp_ib_timing_modes_count_parse(Body, BodyLen, &Count);
        if (Count > APPLE_DISPEXT_MAX_MODES) Count = APPLE_DISPEXT_MAX_MODES;
        Ctx->TimingModeCount = Count;
        Ctx->Status.TimingModeCount = Count;

        for (i = 0; i < Count; i++) {
            uint32_t Valid = 0, W = 0, H = 0, Fps = 0;
            if (asi_dcp_timing_mode_at_parse(Body, BodyLen, i, &Valid, &W, &H, &Fps) == ASI_DCP_OK) {
                uint32_t FpsInt = Fps >> 16;
                uint32_t Score = 0;
                Ctx->Status.Modes[i].Valid = Valid;
                Ctx->Status.Modes[i].Width = W;
                Ctx->Status.Modes[i].Height = H;
                Ctx->Status.Modes[i].FpsFrac = (uint16_t)(Fps & 0xFFFFu);
                Ctx->Status.Modes[i].FpsInt = (uint16_t)FpsInt;
                /* Preserve exact 24-byte record including firmware-owned padding */
                RtlCopyMemory(Ctx->RawTimingModes[i], Body + 4u + (size_t)i * ASI_DCP_TIMING_MODE_SIZE, ASI_DCP_TIMING_MODE_SIZE);

                uint32_t CandStride = ((W * 4u) + 63u) & ~63u;
                if (Valid && W > 0u && H > 0u && ((uint64_t)CandStride * (uint64_t)H) <= DISPEXT_FB_SIZE) {
                    if (W == 1920u && H == 1080u && FpsInt == 60u) {
                        Score = 10000000u;
                    } else if (W == 1920u && H == 1080u) {
                        Score = 5000000u + FpsInt;
                    } else {
                        Score = W * H + FpsInt;
                    }
                    if (Score > BestScore) {
                        BestScore = Score;
                        BestIdx = i;
                    }
                }
            }
        }
    }

    ReqLen = asi_dcp_ib_get_color_modes_pack(Req);
    RespLen = 0;
    rc = DispExtIbootCmd(
        Ctx, ASI_DCP_IB_OP_GET_COLOR_MODES, Req, ReqLen, Resp, sizeof(Resp), &RespLen, FALSE);
    if (rc != ASI_DCP_IBOOT_RUNTIME_OK || RespLen <= ASI_DCP_IB_RXHDR_SIZE) {
        Ctx->Status.LastError = rc;
        return STATUS_IO_DEVICE_ERROR;
    }
    {
        const uint8_t *Body = Resp + ASI_DCP_IB_RXHDR_SIZE;
        size_t BodyLen = RespLen - ASI_DCP_IB_RXHDR_SIZE;
        uint32_t Count = 0;
        uint32_t BestColor = 0;
        uint32_t BestColorScore = 0;
        (void)asi_dcp_ib_color_modes_count_parse(Body, BodyLen, &Count);
        if (Count > 16u) Count = 16u;
        Ctx->ColorModeCount = Count;
        Ctx->Status.ColorModeCount = Count;

        for (i = 0; i < Count; i++) {
            uint32_t Valid = 0, Col = 0, Eotf = 0, Enc = 0, Bpp = 0;
            if (asi_dcp_color_mode_at_parse(Body, BodyLen, i, &Valid, &Col, &Eotf, &Enc, &Bpp) == ASI_DCP_OK) {
                uint32_t CScore = 0;
                RtlCopyMemory(Ctx->RawColorModes[i], Body + 4u + (size_t)i * ASI_DCP_COLOR_MODE_SIZE, ASI_DCP_COLOR_MODE_SIZE);
                if (Valid) {
                    /*
                     * Prefer 8-bit SDR RGB (Enc=1, BT601_709, Bpp=32) for native
                     * DisplayPort sinks (matching aura display_choose_color_mode),
                     * falling back to SDR YCbCr 4:4:4 (Enc=3, Bpp=32).
                     */
                    if (Enc == ASI_DCP_ENC_RGB) {
                        if (Col == ASI_DCP_CLR_BT601_709 && Eotf == ASI_DCP_EOTF_GAMMA_SDR && Bpp == 32u) {
                            CScore = 120u;
                        } else if (Bpp == 32u) {
                            CScore = 90u;
                        } else if (Bpp == 24u) {
                            CScore = 60u;
                        } else {
                            CScore = 20u;
                        }
                    } else if (Enc == ASI_DCP_ENC_YCBCR_444 && Col == ASI_DCP_CLR_BT601_709 &&
                               Eotf == ASI_DCP_EOTF_GAMMA_SDR && Bpp == 32u) {
                        CScore = 100u;
                    }
                    if (CScore > BestColorScore) {
                        BestColorScore = CScore;
                        BestColor = i;
                    }
                }
            }
        }
        Ctx->ActiveColorIdx = BestColor;
    }

    /* Step 12: SET_MODE */
    Ctx->Status.LastStep = STEP_IBOOT_SET_MODE;
    Ctx->ActiveTimingIdx = BestIdx;
    ReqLen = asi_dcp_ib_set_mode_pack(
        Ctx->RawTimingModes[Ctx->ActiveTimingIdx],
        Ctx->RawColorModes[Ctx->ActiveColorIdx],
        Req);
    rc = DispExtIbootCmd(Ctx, ASI_DCP_IB_OP_SET_MODE, Req, ReqLen, NULL, 0u, NULL, TRUE);
    if (rc != ASI_DCP_IBOOT_RUNTIME_OK) {
        Ctx->Status.LastError = rc;
        return STATUS_IO_DEVICE_ERROR;
    }

    /* Pump EP 0x2a callbacks triggered by SET_MODE so link/xbar settles before initial swap */
    for (Polls = 0; Polls < 10u; Polls++) {
        DispExtPumpOnce(Ctx);
        DispExtDrainSystemRx(Ctx);
        DispExtDrainIbootRx(Ctx);
        DispExtDrainDptxCtrlRx(Ctx);
        DispExtDrainDptxRx(Ctx);
        DispExtSleepMs(2u);
    }

    Ctx->Status.ActiveWidth  = Ctx->Status.Modes[BestIdx].Width;
    Ctx->Status.ActiveHeight = Ctx->Status.Modes[BestIdx].Height;
    Ctx->Status.ActiveFps    = Ctx->Status.Modes[BestIdx].FpsInt +
                               ((Ctx->Status.Modes[BestIdx].FpsFrac >= 32768u) ? 1u : 0u);
    /* Align stride to 64 bytes */
    Ctx->Status.ActiveStride = ((Ctx->Status.ActiveWidth * 4u) + 63u) & ~63u;

    /* Step 13: Allocate triple-buffered scanout in dart-dispext SID 0 */
    Ctx->Status.LastStep = STEP_ALLOC_FB;
    for (i = 0; i < DISPEXT_FB_COUNT; i++) {
        if (!Ctx->Fb[i].Mapped && Ctx->Fb[i].CpuVa != NULL) {
            /* Pages kept across sleep (DispExtParkForSleep): map them into the DART
             * attached on this boot instead of allocating again. */
            if (ntasi_dart_handoff_map_pages(&Ctx->DispDart.Runtime, Ctx->Fb[i].PhysPages,
                                             Ctx->Fb[i].PageCount, &Ctx->Fb[i].Iova) != 0) {
                Ctx->Status.LastError = (int32_t)STATUS_UNSUCCESSFUL;
                return STATUS_UNSUCCESSFUL;
            }
            Ctx->Fb[i].MappedLength = Ctx->Fb[i].Size;
            Ctx->Fb[i].Mapped = TRUE;
        } else if (!Ctx->Fb[i].Mapped) {
            Status = DispExtAllocAndMapDmaBuf(&Ctx->DispDart.Runtime, DISPEXT_FB_SIZE, MmWriteCombined, &Ctx->Fb[i]);
            if (!NT_SUCCESS(Status)) {
                Ctx->Status.LastError = (int32_t)Status;
                return Status;
            }
        }
        Ctx->FbSupersededUs[i] = 0ULL;
        if (i < ARRAYSIZE(Ctx->Status.FbIova)) {
            Ctx->Status.FbIova[i] = Ctx->Fb[i].Iova;
        }
    }

    /* Step 14: Draw initial SMPTE test pattern and swap! */
    Ctx->Status.LastStep = STEP_INITIAL_SWAP;
    DispExtDrawTestPattern(
        Ctx->Fb[0].CpuVa, Ctx->Status.ActiveWidth, Ctx->Status.ActiveHeight, Ctx->Status.ActiveStride, 0u);
    Status = DispExtSwapBuffer(Ctx, 0u);
    if (!NT_SUCCESS(Status)) {
        return Status;
    }

    Ctx->Status.LastStep = STEP_STREAMING;
    Ctx->Status.State = APPLE_DISPEXT_STATE_STREAMING;
    Ctx->Status.LastError = 0;
    return STATUS_SUCCESS;
}

static VOID DispExtTeardownLink(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    uint8_t ConnCmd[ASI_DCPDPTX_CONNECTION_CMD_SIZE];
    uint8_t HpdCmd[ASI_DCPDPTX_HOTPLUG_CMD_SIZE];
    uint8_t PwrReq[ASI_DCP_IB_SET_POWER_MSG_SIZE];
    APPLE_TYPEC_DP_RATE_REQUEST RateReq;
    uint32_t Polls;

    if (Ctx->Status.State < APPLE_DISPEXT_STATE_DPTX_READY) {
        return;
    }

    /* Power down iBoot display pipeline cleanly before dropping HPD */
    if (Ctx->IbootWireV2 || Ctx->Iboot.service_ready) {
        size_t PwrLen = asi_dcp_ib_set_power_pack(false, PwrReq);
        (VOID)DispExtIbootCmd(Ctx, ASI_DCP_IB_OP_SET_POWER, PwrReq, PwrLen, NULL, 0u, NULL, TRUE);
    }

    /* Drop HPD and inform dcpext0 that the DP sink detached */
    asi_dcpdptx_hotplug_cmd_pack(false, HpdCmd);
    (VOID)DispExtDptxSvcCall(Ctx, 8u, 8u, HpdCmd, sizeof(HpdCmd), 12u, sizeof(HpdCmd), 12u);

    asi_dcpdptx_connection_cmd_pack(0x100u, asi_dcpdptx_target(0u, (uint8_t)Ctx->PortIndex, 0u, false), ConnCmd);
    (VOID)DispExtDptxSvcCall(Ctx, 0u, 11u, ConnCmd, sizeof(ConnCmd), 24u, sizeof(ConnCmd), 24u);

    for (Polls = 0; Polls < 10u; Polls++) {
        DispExtPumpOnce(Ctx);
        DispExtDrainSystemRx(Ctx);
        DispExtDrainIbootRx(Ctx);
        DispExtDrainDptxCtrlRx(Ctx);
        DispExtDrainDptxRx(Ctx);
        DispExtSleepMs(2u);
    }

    /* Release DPXBAR + DP link in AppleTypeC so replug starts clean */
    RtlZeroMemory(&RateReq, sizeof(RateReq));
    RateReq.PortIndex = Ctx->PortIndex;
    RateReq.LinkRateMbps = 0u;
    RateReq.BringXbarUp = 1u;
    (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_SET_RATE, &RateReq, sizeof(RateReq), NULL, 0);

    Ctx->Status.DpConnected = 0u;
    Ctx->Status.Hpd = 0u;
    Ctx->Status.PowerOn = 0u;
    Ctx->Status.LinkRateMbps = 0u;
    Ctx->Status.ActiveLanes = 0u;
    Ctx->Status.TimingModeCount = 0u;
    Ctx->Status.ColorModeCount = 0u;
    Ctx->TimingModeCount = 0u;
    Ctx->ColorModeCount = 0u;
    Ctx->Status.State = APPLE_DISPEXT_STATE_DPTX_READY;
}

/* {6fe69556-704a-47a0-8f24-c28d936fda47} GUID_CONSOLE_DISPLAY_STATE */
static const GUID kDispExtGuidConsoleDisplayState = {
    0x6fe69556u, 0x704au, 0x47a0u,
    { 0x8fu, 0x24u, 0xc2u, 0x8du, 0x93u, 0x6fu, 0xdau, 0x47u }
};

static NTSTATUS DispExtDisplayStateCallback(
    _In_ LPCGUID SettingGuid,
    _In_reads_bytes_(ValueLength) PVOID Value,
    _In_ ULONG ValueLength,
    _Inout_opt_ PVOID Context)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)Context;
    LONG Off;
    LONG Prev;

    if (Ctx == NULL || SettingGuid == NULL || Value == NULL || ValueLength < sizeof(ULONG))
        return STATUS_SUCCESS;
    if (!RtlEqualMemory(SettingGuid, &kDispExtGuidConsoleDisplayState, sizeof(GUID)))
        return STATUS_SUCCESS;

    Off = (*(const ULONG *)Value == 0u) ? 1 : 0;
    Prev = InterlockedExchange(&Ctx->DisplayOff, Off);
    if (Off == 0 && Prev != 0 && InterlockedCompareExchange(&Ctx->Stopping, 0, 0) == 0) {
        KeSetEvent(&Ctx->DisplayWakeEvent, IO_NO_INCREMENT, FALSE);
    }
    return STATUS_SUCCESS;
}

static VOID DispExtWorkerThreadRoutine(_In_ PVOID StartContext)
{
    PDISPEXT_CONTEXT Ctx = (PDISPEXT_CONTEXT)StartContext;
    uint32_t HotplugTick = 0;

    /* Short initial delay so AppleTypeC is up first */
    DispExtSleepMs(250u);

    KeWaitForSingleObject(&Ctx->Lock, Executive, KernelMode, FALSE, NULL);
    (VOID)DispExtBringupPipeline(Ctx);
    KeReleaseMutex(&Ctx->Lock, FALSE);

    while (!InterlockedCompareExchange(&Ctx->Stopping, 0, 0)) {
        LARGE_INTEGER Timeout;
        PLARGE_INTEGER TimeoutPtr;
        NTSTATUS WaitSt;
        PVOID Events[3] = { &Ctx->StopEvent, &Ctx->ReconnectEvent, &Ctx->DisplayWakeEvent };
        BOOLEAN DispOff = (InterlockedCompareExchange(&Ctx->DisplayOff, 0, 0) != 0);

        if (DispOff) {
            /* Zero timer wakeups during Modern Standby; wake on DisplayOn, Reconnect, or Stop. */
            TimeoutPtr = NULL;
        } else {
            Timeout.QuadPart = -(10LL * 10000LL); /* 10 ms poll */
            TimeoutPtr = &Timeout;
        }
        WaitSt = KeWaitForMultipleObjects(3, Events, WaitAny, Executive, KernelMode, FALSE, TimeoutPtr, NULL);
        if (WaitSt == STATUS_WAIT_0) {
            break;
        }
        if (WaitSt == STATUS_WAIT_2) {
            HotplugTick = 5u; /* immediate hotplug re-check on DisplayOn */
            continue;
        }

        KeWaitForSingleObject(&Ctx->Lock, Executive, KernelMode, FALSE, NULL);
        if (WaitSt == STATUS_WAIT_1) {
            KeClearEvent(&Ctx->ReconnectEvent);
            if (Ctx->Status.State == APPLE_DISPEXT_STATE_STREAMING) {
                DispExtTeardownLink(Ctx);
                DispExtSleepMs(100u);
            }
            (VOID)DispExtBringupPipeline(Ctx);
        } else if (Ctx->Status.State >= APPLE_DISPEXT_STATE_RTKIT_UP) {
            DispExtPumpOnce(Ctx);
            DispExtDrainIbootRx(Ctx);
            DispExtDrainDptxRx(Ctx);

            /* Hotplug poll: 50 ms (5 x 10 ms) while streaming or waiting for replug */
            HotplugTick++;
            if (Ctx->Status.State >= APPLE_DISPEXT_STATE_DPTX_READY && HotplugTick >= 5u) {
                APPLE_TYPEC_DP_STATE_REQUEST StateReq;
                APPLE_TYPEC_DP_STATE_RESPONSE StateResp;
                HotplugTick = 0;
                RtlZeroMemory(&StateReq, sizeof(StateReq));
                RtlZeroMemory(&StateResp, sizeof(StateResp));
                StateReq.PortIndex = Ctx->PortIndex;
                if (NT_SUCCESS(DispExtCallTypeCIoctl(
                        IOCTL_APPLE_TYPEC_DP_GET_STATE,
                        &StateReq, sizeof(StateReq),
                        &StateResp, sizeof(StateResp)))) {
                    if (Ctx->Status.State == APPLE_DISPEXT_STATE_STREAMING && StateResp.DpConn == 0u) {
                        DispExtTeardownLink(Ctx);
                    } else if (Ctx->Status.State == APPLE_DISPEXT_STATE_DPTX_READY && StateResp.DpConn != 0u) {
                        DispExtSleepMs(5u);
                        if (!NT_SUCCESS(DispExtBringupPipeline(Ctx))) {
                            DispExtSleepMs(100u);
                        }
                    }
                }
            }
        }
        KeReleaseMutex(&Ctx->Lock, FALSE);
    }

    PsTerminateSystemThread(STATUS_SUCCESS);
}

/* -------------------------------------------------------------------------
 * IOCTL Dispatch
 * ------------------------------------------------------------------------- */

static VOID DispExtEvtIoDeviceControl(
    _In_ WDFQUEUE Queue,
    _In_ WDFREQUEST Request,
    _In_ size_t OutputBufferLength,
    _In_ size_t InputBufferLength,
    _In_ ULONG IoControlCode)
{
    WDFDEVICE Device = WdfIoQueueGetDevice(Queue);
    PDISPEXT_CONTEXT Ctx = DispExtGetContext(Device);
    NTSTATUS Status = STATUS_SUCCESS;
    size_t BytesReturned = 0;

    if (IoControlCode != IOCTL_APPLE_DISPEXT_GET_STATUS &&
        InterlockedCompareExchange(&Ctx->Stopping, 0, 0) != 0) {
        WdfRequestCompleteWithInformation(Request, STATUS_DEVICE_POWERED_OFF, 0);
        return;
    }

    switch (IoControlCode) {
    case IOCTL_APPLE_DISPEXT_GET_STATUS: {
        APPLE_DISPEXT_STATUS *OutStatus = NULL;
        if (OutputBufferLength < sizeof(APPLE_DISPEXT_STATUS)) {
            Status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        Status = WdfRequestRetrieveOutputBuffer(Request, sizeof(APPLE_DISPEXT_STATUS), (PVOID *)&OutStatus, NULL);
        if (!NT_SUCCESS(Status)) break;

        /* Lock-free snapshot so telemetry never blocks on bringup */
        RtlCopyMemory(OutStatus, &Ctx->Status, sizeof(APPLE_DISPEXT_STATUS));
        BytesReturned = sizeof(APPLE_DISPEXT_STATUS);
        break;
    }

    case IOCTL_APPLE_DISPEXT_TEST_PATTERN: {
        uint32_t Variant = 0;
        uint32_t *InVar = NULL;
        if (InputBufferLength >= sizeof(uint32_t) &&
            NT_SUCCESS(WdfRequestRetrieveInputBuffer(Request, sizeof(uint32_t), (PVOID *)&InVar, NULL))) {
            Variant = *InVar;
        }
        {
            LARGE_INTEGER LockTmo;
            LockTmo.QuadPart = -(5000LL * 10000LL);
            if (KeWaitForSingleObject(&Ctx->Lock, Executive, KernelMode, FALSE, &LockTmo) != STATUS_SUCCESS) {
                Status = STATUS_DEVICE_BUSY;
                break;
            }
        }
        if (Ctx->Status.State != APPLE_DISPEXT_STATE_STREAMING) {
            Status = STATUS_DEVICE_NOT_READY;
        } else {
            uint32_t Back = (Ctx->FrontFb + 1u) % DISPEXT_FB_COUNT;
            DispExtDrawTestPattern(
                Ctx->Fb[Back].CpuVa, Ctx->Status.ActiveWidth, Ctx->Status.ActiveHeight,
                Ctx->Status.ActiveStride, Variant);
            Status = DispExtSwapBuffer(Ctx, Back);
        }
        KeReleaseMutex(&Ctx->Lock, FALSE);
        break;
    }

    case IOCTL_APPLE_DISPEXT_PRESENT_FRAME: {
        APPLE_DISPEXT_PRESENT_REQ *ReqHdr = NULL;
        uint8_t *PixelBuf = NULL;
        size_t PixelLen = 0;

        if (InputBufferLength < sizeof(APPLE_DISPEXT_PRESENT_REQ)) {
            Status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        Status = WdfRequestRetrieveInputBuffer(Request, sizeof(APPLE_DISPEXT_PRESENT_REQ), (PVOID *)&ReqHdr, NULL);
        if (!NT_SUCCESS(Status)) break;

        if ((ReqHdr->Flags & APPLE_DISPEXT_PRESENT_FLAG_BLANK) != 0u) {
            {
            LARGE_INTEGER LockTmo;
            LockTmo.QuadPart = -(5000LL * 10000LL);
            if (KeWaitForSingleObject(&Ctx->Lock, Executive, KernelMode, FALSE, &LockTmo) != STATUS_SUCCESS) {
                Status = STATUS_DEVICE_BUSY;
                break;
            }
        }
            if (Ctx->Status.State != APPLE_DISPEXT_STATE_STREAMING) {
                Status = STATUS_DEVICE_NOT_READY;
            } else {
                uint32_t Back = 0u;
                Status = DispExtWaitBackBufferRetiredLocked(Ctx, &Back);
                if (Status == STATUS_DEVICE_BUSY) {
                    break; /* Lock already released on busy timeout */
                }
                if (NT_SUCCESS(Status)) {
                    uint32_t y, x;
                    uint32_t W = Ctx->Status.ActiveWidth;
                    uint32_t H = Ctx->Status.ActiveHeight;
                    uint32_t Stride = Ctx->Status.ActiveStride;
                    if (!Ctx->Fb[Back].Mapped || Ctx->Fb[Back].CpuVa == NULL ||
                        W == 0u || H == 0u || (uint64_t)W * 4u > (uint64_t)Stride ||
                        (uint64_t)H * (uint64_t)Stride > (uint64_t)Ctx->Fb[Back].Size) {
                        Status = STATUS_DEVICE_NOT_READY;
                    } else {
                        for (y = 0; y < H; y++) {
                            uint32_t *Row = (uint32_t *)(Ctx->Fb[Back].CpuVa + (size_t)y * Stride);
                            for (x = 0; x < W; x++) Row[x] = 0xFF000000u;
                        }
                        DispExtDrainWriteCombine();
                        Status = DispExtSwapBuffer(Ctx, Back);
                    }
                }
            }
            KeReleaseMutex(&Ctx->Lock, FALSE);
            break;
        }

        Status = WdfRequestRetrieveOutputBuffer(Request, 4u, (PVOID *)&PixelBuf, &PixelLen);
        if (!NT_SUCCESS(Status)) break;

        {
            LARGE_INTEGER LockTmo;
            LockTmo.QuadPart = -(5000LL * 10000LL);
            if (KeWaitForSingleObject(&Ctx->Lock, Executive, KernelMode, FALSE, &LockTmo) != STATUS_SUCCESS) {
                Status = STATUS_DEVICE_BUSY;
                break;
            }
        }
        if (Ctx->Status.State != APPLE_DISPEXT_STATE_STREAMING) {
            Status = STATUS_DEVICE_NOT_READY;
        } else if (ReqHdr->Width == 0u || ReqHdr->Height == 0u ||
                   Ctx->Status.ActiveWidth == 0u || Ctx->Status.ActiveHeight == 0u) {
            Status = STATUS_INVALID_PARAMETER;
        } else {
            uint32_t Back = 0u;
            Status = DispExtWaitBackBufferRetiredLocked(Ctx, &Back);
            if (Status == STATUS_DEVICE_BUSY) {
                break; /* Lock already released on busy timeout */
            }
            if (NT_SUCCESS(Status)) {
                uint32_t ActiveW = Ctx->Status.ActiveWidth;
                uint32_t ActiveH = Ctx->Status.ActiveHeight;
                uint32_t CopyW = (ReqHdr->Width < ActiveW) ? ReqHdr->Width : ActiveW;
                uint32_t CopyH = (ReqHdr->Height < ActiveH) ? ReqHdr->Height : ActiveH;
                uint64_t SrcPitch64 = ReqHdr->Pitch ? (uint64_t)ReqHdr->Pitch : ((uint64_t)ReqHdr->Width * 4ull);
                uint32_t DstStride = Ctx->Status.ActiveStride;
                uint64_t RowBytes64 = (uint64_t)CopyW * 4ull;
                uint64_t ActiveRowBytes64 = (uint64_t)ActiveW * 4ull;
                uint64_t NeededSrc = (uint64_t)(CopyH - 1u) * SrcPitch64 + RowBytes64;
                uint64_t NeededDst = (uint64_t)ActiveH * (uint64_t)DstStride;
                uint8_t *Dst = Ctx->Fb[Back].CpuVa;
                uint32_t y;

                if (Dst == NULL || !Ctx->Fb[Back].Mapped ||
                    SrcPitch64 < RowBytes64 || ActiveRowBytes64 > (uint64_t)DstStride ||
                    NeededDst > (uint64_t)Ctx->Fb[Back].Size ||
                    NeededSrc > (uint64_t)PixelLen) {
                    Status = STATUS_INVALID_BUFFER_SIZE;
                } else {
                    size_t SrcPitch = (size_t)SrcPitch64;
                    size_t RowBytes = (size_t)RowBytes64;
                    if (CopyW == ActiveW && CopyH == ActiveH &&
                        SrcPitch == (size_t)DstStride && RowBytes == (size_t)DstStride) {
                        RtlCopyMemory(Dst, PixelBuf, (size_t)NeededDst);
                    } else {
                        for (y = 0; y < CopyH; y++) {
                            uint8_t *DstRow = Dst + (size_t)y * DstStride;
                            RtlCopyMemory(DstRow, PixelBuf + (size_t)y * SrcPitch, RowBytes);
                            if (CopyW < ActiveW) {
                                RtlZeroMemory(DstRow + RowBytes, (size_t)(ActiveW - CopyW) * 4u);
                            }
                        }
                        for (y = CopyH; y < ActiveH; y++) {
                            RtlZeroMemory(Dst + (size_t)y * DstStride, (size_t)ActiveW * 4u);
                        }
                    }
                    DispExtDrainWriteCombine();
                    Status = DispExtSwapBuffer(Ctx, Back);
                }
            }
        }
        KeReleaseMutex(&Ctx->Lock, FALSE);
        break;
    }

    case IOCTL_APPLE_DISPEXT_SET_MODE: {
        APPLE_DISPEXT_SET_MODE_REQ *ModeReq = NULL;
        if (InputBufferLength < sizeof(APPLE_DISPEXT_SET_MODE_REQ)) {
            Status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        Status = WdfRequestRetrieveInputBuffer(Request, sizeof(APPLE_DISPEXT_SET_MODE_REQ), (PVOID *)&ModeReq, NULL);
        if (!NT_SUCCESS(Status)) break;

        {
            LARGE_INTEGER LockTmo;
            LockTmo.QuadPart = -(5000LL * 10000LL);
            if (KeWaitForSingleObject(&Ctx->Lock, Executive, KernelMode, FALSE, &LockTmo) != STATUS_SUCCESS) {
                Status = STATUS_DEVICE_BUSY;
                break;
            }
        }
        if (Ctx->Status.State != APPLE_DISPEXT_STATE_STREAMING) {
            Status = STATUS_DEVICE_NOT_READY;
        } else {
            uint32_t i, BestIdx = 0xFFFFFFFFu, BestDiff = 0xFFFFFFFFu;
            for (i = 0; i < Ctx->TimingModeCount && i < APPLE_DISPEXT_MAX_MODES; i++) {
                uint32_t mw = Ctx->Status.Modes[i].Width;
                uint32_t mh = Ctx->Status.Modes[i].Height;
                uint32_t mf = Ctx->Status.Modes[i].FpsInt +
                              ((Ctx->Status.Modes[i].FpsFrac >= 32768u) ? 1u : 0u);
                uint32_t stride = ((mw * 4u) + 63u) & ~63u;
                if (!Ctx->Status.Modes[i].Valid) continue;
                if (mw != ModeReq->Width || mh != ModeReq->Height) continue;
                if ((uint64_t)stride * (uint64_t)mh > DISPEXT_FB_SIZE) continue;
                uint32_t diff = (mf >= ModeReq->FpsInt) ? (mf - ModeReq->FpsInt) : (ModeReq->FpsInt - mf);
                if (diff < BestDiff) {
                    BestDiff = diff;
                    BestIdx = i;
                }
            }
            if (BestIdx == 0xFFFFFFFFu) {
                Status = STATUS_NOT_SUPPORTED;
            } else if (BestIdx != Ctx->ActiveTimingIdx) {
                uint8_t Req[128];
                size_t ReqLen = asi_dcp_ib_set_mode_pack(
                    Ctx->RawTimingModes[BestIdx],
                    Ctx->RawColorModes[Ctx->ActiveColorIdx],
                    Req);
                int rc = DispExtIbootCmd(Ctx, ASI_DCP_IB_OP_SET_MODE, Req, ReqLen, NULL, 0u, NULL, TRUE);
                if (rc != ASI_DCP_IBOOT_RUNTIME_OK) {
                    Ctx->Status.LastError = rc;
                    Status = STATUS_IO_DEVICE_ERROR;
                } else {
                    ULONG Polls;
                    APPLE_TYPEC_DP_STATE_REQUEST SReq;
                    APPLE_TYPEC_DP_STATE_RESPONSE SResp;
                    Ctx->ActiveTimingIdx     = BestIdx;
                    Ctx->Status.ActiveWidth  = Ctx->Status.Modes[BestIdx].Width;
                    Ctx->Status.ActiveHeight = Ctx->Status.Modes[BestIdx].Height;
                    Ctx->Status.ActiveFps    = Ctx->Status.Modes[BestIdx].FpsInt +
                                               ((Ctx->Status.Modes[BestIdx].FpsFrac >= 32768u) ? 1u : 0u);
                    Ctx->Status.ActiveStride = ((Ctx->Status.ActiveWidth * 4u) + 63u) & ~63u;
                    /* Pump EP 0x2a callbacks triggered by SET_MODE so link/xbar settles before swap */
                    for (Polls = 0; Polls < 15u; Polls++) {
                        DispExtPumpOnce(Ctx);
                        DispExtDrainIbootRx(Ctx);
                        DispExtDrainDptxRx(Ctx);
                        DispExtSleepMs(2u);
                    }
                    RtlZeroMemory(&SReq, sizeof(SReq));
                    RtlZeroMemory(&SResp, sizeof(SResp));
                    SReq.PortIndex = Ctx->PortIndex;
                    if (NT_SUCCESS(DispExtCallTypeCIoctl(
                            IOCTL_APPLE_TYPEC_DP_GET_STATE, &SReq, sizeof(SReq), &SResp, sizeof(SResp))) &&
                        SResp.DpConn != 0u && (SResp.LinkRateMbps == 0u || SResp.XbarLinkUp == 0u)) {
                        APPLE_TYPEC_DP_RATE_REQUEST RReq;
                        RtlZeroMemory(&RReq, sizeof(RReq));
                        RReq.PortIndex = Ctx->PortIndex;
                        RReq.LinkRateMbps = Ctx->LinkRateMbps ? Ctx->LinkRateMbps : 5400u;
                        RReq.BringXbarUp = 1u;
                        (VOID)DispExtCallTypeCIoctl(IOCTL_APPLE_TYPEC_DP_SET_RATE, &RReq, sizeof(RReq), NULL, 0);
                    }
                    Status = DispExtSwapBuffer(Ctx, Ctx->FrontFb);
                }
            }
        }
        KeReleaseMutex(&Ctx->Lock, FALSE);
        break;
    }

    case IOCTL_APPLE_DISPEXT_RECONNECT:
        KeSetEvent(&Ctx->ReconnectEvent, IO_NO_INCREMENT, FALSE);
        Status = STATUS_SUCCESS;
        break;

    case IOCTL_APPLE_DISPEXT_GET_COLOR_INFO: {
        APPLE_DISPEXT_COLOR_INFO *OutInfo = NULL;
        uint32_t i;
        if (OutputBufferLength < sizeof(APPLE_DISPEXT_COLOR_INFO)) {
            Status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        Status = WdfRequestRetrieveOutputBuffer(Request, sizeof(APPLE_DISPEXT_COLOR_INFO), (PVOID *)&OutInfo, NULL);
        if (!NT_SUCCESS(Status)) break;
        RtlZeroMemory(OutInfo, sizeof(*OutInfo));
        OutInfo->ActiveColorIdx  = Ctx->ActiveColorIdx;
        OutInfo->ColorModeCount  = Ctx->ColorModeCount;
        OutInfo->LayerFmt        = Ctx->LayerFmt ? Ctx->LayerFmt : ASI_DCP_FMT_BGRA;
        OutInfo->LayerColorspace = Ctx->LayerFmt ? Ctx->LayerColorspace : 2u;
        OutInfo->LayerEotf       = Ctx->LayerEotf ? Ctx->LayerEotf : ASI_DCP_EOTF_GAMMA_SDR;
        OutInfo->UseSetSurface   = Ctx->UseSetSurface;
        for (i = 0; i < Ctx->ColorModeCount && i < 16u; i++) {
            const uint8_t *m = Ctx->RawColorModes[i];
            OutInfo->Modes[i].Valid       = *(const uint32_t *)(m + 0);
            OutInfo->Modes[i].Colorimetry = *(const uint32_t *)(m + 4);
            OutInfo->Modes[i].Eotf        = *(const uint32_t *)(m + 8);
            OutInfo->Modes[i].Encoding    = *(const uint32_t *)(m + 12);
            OutInfo->Modes[i].Bpp         = *(const uint32_t *)(m + 16);
            OutInfo->Modes[i].Pad         = *(const uint32_t *)(m + 20);
        }
        BytesReturned = sizeof(APPLE_DISPEXT_COLOR_INFO);
        break;
    }

    case IOCTL_APPLE_DISPEXT_SET_COLOR_CFG: {
        APPLE_DISPEXT_COLOR_CFG *Cfg = NULL;
        if (InputBufferLength < sizeof(APPLE_DISPEXT_COLOR_CFG)) {
            Status = STATUS_BUFFER_TOO_SMALL;
            break;
        }
        Status = WdfRequestRetrieveInputBuffer(Request, sizeof(APPLE_DISPEXT_COLOR_CFG), (PVOID *)&Cfg, NULL);
        if (!NT_SUCCESS(Status)) break;

        {
            LARGE_INTEGER LockTmo;
            LockTmo.QuadPart = -(5000LL * 10000LL);
            if (KeWaitForSingleObject(&Ctx->Lock, Executive, KernelMode, FALSE, &LockTmo) != STATUS_SUCCESS) {
                Status = STATUS_DEVICE_BUSY;
                break;
            }
        }
        if (Ctx->Status.State != APPLE_DISPEXT_STATE_STREAMING) {
            Status = STATUS_DEVICE_NOT_READY;
        } else {
            if (Cfg->LayerFmt != 0u)        Ctx->LayerFmt = Cfg->LayerFmt;
            if (Cfg->LayerColorspace != 0xFFFFFFFFu) {
                if (!Ctx->LayerFmt) Ctx->LayerFmt = ASI_DCP_FMT_BGRA;
                Ctx->LayerColorspace = Cfg->LayerColorspace;
            }
            if (Cfg->LayerEotf != 0u)       Ctx->LayerEotf = Cfg->LayerEotf;
            Ctx->UseSetSurface = Cfg->UseSetSurface;

            if (Cfg->ColorIdx != 0xFFFFFFFFu && Cfg->ColorIdx < Ctx->ColorModeCount) {
                uint8_t Req[128];
                size_t ReqLen = asi_dcp_ib_set_mode_pack(
                    Ctx->RawTimingModes[Ctx->ActiveTimingIdx],
                    Ctx->RawColorModes[Cfg->ColorIdx],
                    Req);
                int rc = DispExtIbootCmd(Ctx, ASI_DCP_IB_OP_SET_MODE, Req, ReqLen, NULL, 0u, NULL, TRUE);
                if (rc != ASI_DCP_IBOOT_RUNTIME_OK) {
                    Ctx->Status.LastError = rc;
                    Status = STATUS_IO_DEVICE_ERROR;
                } else {
                    Ctx->ActiveColorIdx = Cfg->ColorIdx;
                }
            }
            if (NT_SUCCESS(Status)) {
                Status = DispExtSwapBuffer(Ctx, Ctx->FrontFb);
            }
        }
        KeReleaseMutex(&Ctx->Lock, FALSE);
        break;
    }

    default:
        Status = STATUS_INVALID_DEVICE_REQUEST;
        break;
    }

    WdfRequestCompleteWithInformation(Request, Status, BytesReturned);
}

/* -------------------------------------------------------------------------
 * WDF Driver / Device Lifecycle
 * ------------------------------------------------------------------------- */

/*
 * Sleep and hibernation. Failure model, written before the change:
 *
 * X1: the worker thread is not tied to the power state. It keeps pumping
 *     the dcpext mailbox through D3, and it resumes before D0Entry on the
 *     way back. After S4 the dcpext ASC was reset by iBoot, so those
 *     accesses hit a coprocessor that is not running.
 * X2: the DART attach is a handoff. It reads the L1 table that iBoot/aura
 *     installed. After a cold boot that table is new: the RootVa mapping
 *     and the cached runtime describe the old one, and every IOVA we
 *     mapped (OOL buffers, RTKit/AFK pages, framebuffers) is gone.
 * X3: RTKit, AFK and iBoot runtimes in the context describe a session the
 *     firmware no longer has. Bringup skips RTKit when
 *     State >= RTKIT_UP, so a stale State never boots it again.
 * X4: a PnP restart (WdfDeviceSetFailed) is not usable here. The IddCx
 *     swap thread holds a handle to \Device\AppleDisplayExt, so the old
 *     device object stays until that handle closes, and the new instance
 *     fails to create its name.
 * X5: framebuffers still mapped as `Mapped` are skipped by step 13, so the
 *     new DART would have no mapping for the scanout IOVAs.
 * X6: freeing buffers the old firmware may still write to would corrupt
 *     memory after plain sleep, where the coprocessor may stay up. Session
 *     buffers are therefore leaked, not freed: at most four OOL buffers and
 *     the RTKit/AFK pages per sleep.
 *
 * The change: D0Exit to D3 stops the worker (X1). Under the lock it drops
 * the MMIO and DART mappings and zeroes the session part of the context,
 * so bringup runs from INIT exactly as on first start (X2, X3). It keeps
 * the framebuffer pages but clears `Mapped`, so step 13 maps them into the
 * new DART (X5). D0Entry starts the worker again. The device object and
 * any open handles stay valid (X4).
 */
static NTSTATUS DispExtStartWorker(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    HANDLE ThreadHandle = NULL;
    NTSTATUS Status;

    InterlockedExchange(&Ctx->Stopping, 0);
    KeClearEvent(&Ctx->StopEvent);
    KeClearEvent(&Ctx->ReconnectEvent);

    Status = PsCreateSystemThread(
        &ThreadHandle,
        THREAD_ALL_ACCESS,
        NULL,
        NULL,
        NULL,
        DispExtWorkerThreadRoutine,
        Ctx);
    if (!NT_SUCCESS(Status)) {
        return Status;
    }
    ObReferenceObjectByHandle(ThreadHandle, THREAD_ALL_ACCESS, *PsThreadType, KernelMode, (PVOID *)&Ctx->WorkerThread, NULL);
    ZwClose(ThreadHandle);
    return STATUS_SUCCESS;
}

static VOID DispExtStopWorker(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    InterlockedExchange(&Ctx->Stopping, 1);
    KeSetEvent(&Ctx->StopEvent, IO_NO_INCREMENT, FALSE);
    if (Ctx->WorkerThread != NULL) {
        KeWaitForSingleObject(Ctx->WorkerThread, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(Ctx->WorkerThread);
        Ctx->WorkerThread = NULL;
    }
}

static VOID DispExtUnmapHardware(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    /* Do not sleep dcpext RTKit on unload (keeps live session intact), but unmap all CPU MMIO windows
     * including the 16 KiB DART RootVa mappings from AppleDisplayDartPlatformAttach*. */
    if (Ctx->DcpDart.RootVa != NULL) {
        MmUnmapIoSpace(Ctx->DcpDart.RootVa, NTASI_DART_PAGE_SIZE);
    }
    RtlZeroMemory(&Ctx->DcpDart, sizeof(Ctx->DcpDart));
    if (Ctx->DispDart.RootVa != NULL) {
        MmUnmapIoSpace(Ctx->DispDart.RootVa, NTASI_DART_PAGE_SIZE);
    }
    RtlZeroMemory(&Ctx->DispDart, sizeof(Ctx->DispDart));
    if (Ctx->CoprocBase != NULL) {
        MmUnmapIoSpace(Ctx->CoprocBase, Ctx->CoprocSize);
        Ctx->CoprocBase = NULL;
        Ctx->CoprocSize = 0;
    }
    if (Ctx->DcpDartBase != NULL) {
        MmUnmapIoSpace(Ctx->DcpDartBase, Ctx->DcpDartSize);
        Ctx->DcpDartBase = NULL;
        Ctx->DcpDartSize = 0;
    }
    if (Ctx->DispDartBase != NULL) {
        MmUnmapIoSpace(Ctx->DispDartBase, Ctx->DispDartSize);
        Ctx->DispDartBase = NULL;
        Ctx->DispDartSize = 0;
    }
}

static BOOLEAN DispExtDartMatchesHardware(_In_ const APPLE_DISPLAY_DART_PLATFORM *Dart)
{
    uint32_t Tcr;
    uint32_t Ttbr;
    uint32_t ExpectedTtbr;
    uint64_t RootPa;

    if (Dart == NULL || !Dart->Attached || Dart->Registers == NULL ||
        Dart->RootPhysical.QuadPart == 0)
        return FALSE;

    RootPa = (uint64_t)Dart->RootPhysical.QuadPart;
    if (Dart->IsT6000) {
        ULONG TcrOff = 0x100u + Dart->Sid * 4u;
        ULONG TtbrOff = 0x200u + Dart->Sid * 16u;
        if (TtbrOff + sizeof(ULONG) > Dart->RegisterLength)
            return FALSE;
        Tcr = READ_REGISTER_ULONG((volatile ULONG *)(Dart->Registers + TcrOff));
        if ((Tcr & 0x80u) == 0u)
            return FALSE;
        Ttbr = READ_REGISTER_ULONG((volatile ULONG *)(Dart->Registers + TtbrOff));
        ExpectedTtbr = (uint32_t)(RootPa >> 12) | 0x80000000u;
        return Ttbr == ExpectedTtbr;
    } else {
        ULONG TcrOff = 0x1000u + Dart->Sid * 4u;
        ULONG TtbrOff = 0x1400u + Dart->Sid * 4u;
        if (TtbrOff + sizeof(ULONG) > Dart->RegisterLength)
            return FALSE;
        Tcr = READ_REGISTER_ULONG((volatile ULONG *)(Dart->Registers + TcrOff));
        if ((Tcr & 0x1u) == 0u)
            return FALSE;
        Ttbr = READ_REGISTER_ULONG((volatile ULONG *)(Dart->Registers + TtbrOff));
        ExpectedTtbr = ((uint32_t)(RootPa >> 12) & 0x3ffffffcu) | 0x1u;
        return Ttbr == ExpectedTtbr;
    }
}

/*
 * Check whether dcpext hardware lost power across D3 (S4 / hybrid sleep) vs
 * stayed live across warm Modern Standby (S0ix).
 * Returns TRUE when cold-reset (safe to free old session pages and rebuild).
 */
static BOOLEAN DispExtHardwareIsColdResetLocked(_In_ const DISPEXT_CONTEXT *Ctx)
{
    uint32_t AscCtl;

    if (Ctx->ParkedForHibernate)
        return TRUE;
    if (Ctx->CoprocBase == NULL || !Ctx->DcpDart.Attached || !Ctx->DispDart.Attached)
        return TRUE;
    AscCtl = READ_REGISTER_ULONG((volatile ULONG *)(Ctx->CoprocBase + NTASI_ASC_CPU_CONTROL));
    if ((AscCtl & NTASI_ASC_CPU_CONTROL_START) == 0u)
        return TRUE;
    if (!DispExtDartMatchesHardware(&Ctx->DcpDart) ||
        !DispExtDartMatchesHardware(&Ctx->DispDart))
        return TRUE;
    return FALSE;
}

static VOID DispExtFreeAfkPagesCold(_Inout_ struct asi_dcp_afk_transport *T)
{
    if (T != NULL && T->allocation_active && T->allocation.cpu_address != NULL) {
        DispExtFreeContigPages(
            T->allocation.cpu_address,
            (uint64_t *)T->allocation.cookie,
            T->allocation.page_count);
        RtlZeroMemory(&T->allocation, sizeof(T->allocation));
        T->allocation_active = 0u;
    }
}

/*
 * Tear down session state ONLY after cold S4 power loss (firmware is dead, so
 * freeing RTKit/AFK/iBoot host backing pages cannot cause DMA UAF, and we do
 * NOT touch the fresh DART L1 table). Preserves PortIndex, LinkRate*, Active/
 * MaxLanes, Drive*, DownSpread, Layer*, UseSetSurface, and OOL/Fb backing pages
 * for clean reuse on bringup.
 */
static VOID DispExtResetColdSessionLocked(_Inout_ PDISPEXT_CONTEXT Ctx)
{
    uint32_t i;

    if (Ctx->Iboot.tx.allocation_active && Ctx->Iboot.tx.allocation.cpu_address != NULL) {
        DispExtFreeContigPages(
            Ctx->Iboot.tx.allocation.cpu_address,
            (uint64_t *)Ctx->Iboot.tx.allocation.cookie,
            Ctx->Iboot.tx.allocation.page_count);
    }
    if (Ctx->Iboot.rx.allocation_active && Ctx->Iboot.rx.allocation.cpu_address != NULL) {
        DispExtFreeContigPages(
            Ctx->Iboot.rx.allocation.cpu_address,
            (uint64_t *)Ctx->Iboot.rx.allocation.cookie,
            Ctx->Iboot.rx.allocation.page_count);
    }
    DispExtFreeAfkPagesCold(&Ctx->AfkDptx);
    DispExtFreeAfkPagesCold(&Ctx->AfkDptxCtrl);
    DispExtFreeAfkPagesCold(&Ctx->AfkIboot);
    DispExtFreeAfkPagesCold(&Ctx->AfkSystem);

    for (i = 0; i < ASI_DCP_RTKIT_BUFFER_COUNT; i++) {
        if (Ctx->Rtkit.buffers[i].allocation_active &&
            Ctx->Rtkit.buffers[i].allocation.cpu_address != NULL) {
            DispExtFreeContigPages(
                Ctx->Rtkit.buffers[i].allocation.cpu_address,
                (uint64_t *)Ctx->Rtkit.buffers[i].allocation.cookie,
                Ctx->Rtkit.buffers[i].allocation.page_count);
        }
    }
    if (Ctx->Rtkit.application.allocation_active &&
        Ctx->Rtkit.application.allocation.cpu_address != NULL) {
        DispExtFreeContigPages(
            Ctx->Rtkit.application.allocation.cpu_address,
            (uint64_t *)Ctx->Rtkit.application.allocation.cookie,
            Ctx->Rtkit.application.allocation.page_count);
    }

    DispExtUnmapHardware(Ctx);

    RtlZeroMemory(&Ctx->Asc, sizeof(Ctx->Asc));
    RtlZeroMemory(&Ctx->Rtkit, sizeof(Ctx->Rtkit));
    RtlZeroMemory(&Ctx->AfkSystem, sizeof(Ctx->AfkSystem));
    RtlZeroMemory(&Ctx->AfkIboot, sizeof(Ctx->AfkIboot));
    RtlZeroMemory(&Ctx->AfkDptxCtrl, sizeof(Ctx->AfkDptxCtrl));
    RtlZeroMemory(&Ctx->AfkDptx, sizeof(Ctx->AfkDptx));
    RtlZeroMemory(&Ctx->Iboot, sizeof(Ctx->Iboot));

    Ctx->SysRxCount = 0u;
    Ctx->CtrlRxCount = 0u;
    Ctx->DptxRxCount = 0u;
    Ctx->FirstDptxHdr = 0u;
    Ctx->FirstCtrlHdr = 0u;

    Ctx->IbootAnnounced = FALSE;
    Ctx->IbootWireV2 = FALSE;
    Ctx->IbootChannel = 0u;
    Ctx->IbootSeq = 0u;
    Ctx->IbootCmdId = 0u;
    Ctx->IbootReplyReceived = FALSE;
    Ctx->IbootReplyRetcode = 0u;
    Ctx->IbootReplyLen = 0u;

    Ctx->DptxAnnounced = FALSE;
    Ctx->DptxWireV2 = FALSE;
    Ctx->DptxChannel = 0u;
    Ctx->DptxSeq = 0u;
    Ctx->CtrlSeq = 0u;
    Ctx->DptxCmdId = 0u;
    Ctx->DptxReplyReceived = FALSE;
    Ctx->DptxReplyRetcode = 0u;
    Ctx->DptxReplyLen = 0u;
    RtlZeroMemory(Ctx->DptxReplyData, sizeof(Ctx->DptxReplyData));

    /* Keep OOL backing pages (CpuVa/PhysPages) and clear only DART mapping state. */
    Ctx->IbootTxBuf.Mapped = FALSE;
    Ctx->IbootTxBuf.Iova = 0u;
    Ctx->IbootTxBuf.MappedLength = 0u;
    Ctx->IbootRxBuf.Mapped = FALSE;
    Ctx->IbootRxBuf.Iova = 0u;
    Ctx->IbootRxBuf.MappedLength = 0u;
    Ctx->DptxTxBuf.Mapped = FALSE;
    Ctx->DptxTxBuf.Iova = 0u;
    Ctx->DptxTxBuf.MappedLength = 0u;
    Ctx->DptxRxBuf.Mapped = FALSE;
    Ctx->DptxRxBuf.Iova = 0u;
    Ctx->DptxRxBuf.MappedLength = 0u;

    RtlZeroMemory(Ctx->RawTimingModes, sizeof(Ctx->RawTimingModes));
    Ctx->TimingModeCount = 0u;
    RtlZeroMemory(Ctx->RawColorModes, sizeof(Ctx->RawColorModes));
    Ctx->ColorModeCount = 0u;
    Ctx->ActiveTimingIdx = 0u;
    Ctx->ActiveColorIdx = 0u;

    for (i = 0; i < DISPEXT_FB_COUNT; i++) {
        Ctx->Fb[i].Mapped = FALSE;
        Ctx->Fb[i].Iova = 0u;
        Ctx->Fb[i].MappedLength = 0u;
        Ctx->FbSupersededUs[i] = 0ULL;
    }
    Ctx->FrontFb = 0u;
    Ctx->Status.State = APPLE_DISPEXT_STATE_INIT;
}

static NTSTATUS DispExtEvtDeviceD0Exit(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE TargetState)
{
    PDISPEXT_CONTEXT Ctx = DispExtGetContext(Device);

    /* D3Final is followed by ReleaseHardware, which stops the worker itself. */
    if (TargetState == WdfPowerDeviceD3 && Ctx->WorkerThread != NULL) {
        DispExtStopWorker(Ctx);
        Ctx->ParkedForHibernate =
            (WdfDeviceGetSystemPowerAction(Device) == PowerActionHibernate);
        Ctx->ParkedForSleep = TRUE;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS DispExtEvtDeviceD0Entry(
    _In_ WDFDEVICE Device,
    _In_ WDF_POWER_DEVICE_STATE PreviousState)
{
    PDISPEXT_CONTEXT Ctx = DispExtGetContext(Device);

    UNREFERENCED_PARAMETER(PreviousState);
    if (!Ctx->ParkedForSleep) {
        return STATUS_SUCCESS;  /* first start: PrepareHardware started the worker */
    }
    KeWaitForSingleObject(&Ctx->Lock, Executive, KernelMode, FALSE, NULL);
    if (DispExtHardwareIsColdResetLocked(Ctx)) {
        DispExtResetColdSessionLocked(Ctx);
    }
    Ctx->ParkedForSleep = FALSE;
    Ctx->ParkedForHibernate = FALSE;
    KeReleaseMutex(&Ctx->Lock, FALSE);
    return DispExtStartWorker(Ctx);
}

static NTSTATUS DispExtEvtDevicePrepareHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesRaw,
    _In_ WDFCMRESLIST ResourcesTranslated)
{
    PDISPEXT_CONTEXT Ctx = DispExtGetContext(Device);
    ULONG ResCount;
    ULONG i;

    UNREFERENCED_PARAMETER(ResourcesRaw);

    Ctx->PnpMemCount = 0u;
    ResCount = (ResourcesTranslated != NULL) ? WdfCmResourceListGetCount(ResourcesTranslated) : 0u;
    for (i = 0; i < ResCount && Ctx->PnpMemCount < ARRAYSIZE(Ctx->PnpMemPa); i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR Desc = WdfCmResourceListGetDescriptor(ResourcesTranslated, i);
        if (Desc != NULL && Desc->Type == CmResourceTypeMemory && Desc->u.Memory.Length != 0u) {
            Ctx->PnpMemPa[Ctx->PnpMemCount]  = Desc->u.Memory.Start;
            Ctx->PnpMemLen[Ctx->PnpMemCount] = Desc->u.Memory.Length;
            Ctx->PnpMemCount++;
        }
    }

    if (Ctx->DisplayStateHandle == NULL) {
        if (!NT_SUCCESS(PoRegisterPowerSettingCallback(
                WdfDeviceWdmGetDeviceObject(Device),
                &kDispExtGuidConsoleDisplayState,
                DispExtDisplayStateCallback,
                Ctx,
                &Ctx->DisplayStateHandle))) {
            Ctx->DisplayStateHandle = NULL;
        }
    }

    return DispExtStartWorker(Ctx);
}

static NTSTATUS DispExtEvtDeviceReleaseHardware(
    _In_ WDFDEVICE Device,
    _In_ WDFCMRESLIST ResourcesTranslated)
{
    PDISPEXT_CONTEXT Ctx = DispExtGetContext(Device);
    UNREFERENCED_PARAMETER(ResourcesTranslated);

    if (Ctx->DisplayStateHandle != NULL) {
        PoUnregisterPowerSettingCallback(Ctx->DisplayStateHandle);
        Ctx->DisplayStateHandle = NULL;
    }
    DispExtStopWorker(Ctx);
    DispExtUnmapHardware(Ctx);
    Ctx->ParkedForSleep = FALSE;
    Ctx->Status.State = APPLE_DISPEXT_STATE_INIT;
    return STATUS_SUCCESS;
}

static NTSTATUS DispExtEvtDeviceAdd(
    _In_ WDFDRIVER Driver,
    _Inout_ PWDFDEVICE_INIT DeviceInit)
{
    WDF_OBJECT_ATTRIBUTES Attr;
    WDF_PNPPOWER_EVENT_CALLBACKS PnpCallbacks;
    WDF_IO_QUEUE_CONFIG QueueConfig;
    WDFDEVICE Device;
    PDISPEXT_CONTEXT Ctx;
    DECLARE_CONST_UNICODE_STRING(NtName, APPLE_DISPEXT_NT_DEVICE_NAME);
    DECLARE_CONST_UNICODE_STRING(DosName, APPLE_DISPEXT_DOS_DEVICE_NAME);
    NTSTATUS Status;

    UNREFERENCED_PARAMETER(Driver);

    Status = WdfDeviceInitAssignName(DeviceInit, &NtName);
    if (!NT_SUCCESS(Status)) {
        return Status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&PnpCallbacks);
    PnpCallbacks.EvtDevicePrepareHardware = DispExtEvtDevicePrepareHardware;
    PnpCallbacks.EvtDeviceReleaseHardware = DispExtEvtDeviceReleaseHardware;
    PnpCallbacks.EvtDeviceD0Entry = DispExtEvtDeviceD0Entry;
    PnpCallbacks.EvtDeviceD0Exit = DispExtEvtDeviceD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(DeviceInit, &PnpCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&Attr, DISPEXT_CONTEXT);
    Status = WdfDeviceCreate(&DeviceInit, &Attr, &Device);
    if (!NT_SUCCESS(Status)) {
        return Status;
    }

    Status = WdfDeviceCreateSymbolicLink(Device, &DosName);
    if (!NT_SUCCESS(Status)) {
        return Status;
    }

    Ctx = DispExtGetContext(Device);
    RtlZeroMemory(Ctx, sizeof(*Ctx));
    Ctx->Device = Device;
    KeInitializeMutex(&Ctx->Lock, 0u);
    KeInitializeEvent(&Ctx->StopEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&Ctx->ReconnectEvent, NotificationEvent, FALSE);
    KeInitializeEvent(&Ctx->DisplayWakeEvent, SynchronizationEvent, FALSE);

    Ctx->PortIndex = 0u;
    Ctx->LinkRateEnum = ASI_DCPDPTX_LINK_RATE_HBR2;
    Ctx->LinkRateMbps = 5400u;
    Ctx->MaxLanes = 2u;
    Ctx->ActiveLanes = 2u;
    Ctx->Status.Version = 1u;
    Ctx->Status.PortIndex = 0u;
    Ctx->Status.LinkRateMbps = 5400u;
    Ctx->Status.ActiveLanes = 2u;

    WDF_IO_QUEUE_CONFIG_INIT_DEFAULT_QUEUE(&QueueConfig, WdfIoQueueDispatchParallel);
    /* Non-power-managed so IddCx / clients never hang D0Exit (bugcheck 0x9F). */
    QueueConfig.PowerManaged = WdfFalse;
    QueueConfig.EvtIoDeviceControl = DispExtEvtIoDeviceControl;
    Status = WdfIoQueueCreate(Device, &QueueConfig, WDF_NO_OBJECT_ATTRIBUTES, NULL);
    return Status;
}

NTSTATUS DriverEntry(
    _In_ PDRIVER_OBJECT DriverObject,
    _In_ PUNICODE_STRING RegistryPath)
{
    WDF_DRIVER_CONFIG Config;
    WDF_DRIVER_CONFIG_INIT(&Config, DispExtEvtDeviceAdd);
    return WdfDriverCreate(DriverObject, RegistryPath, WDF_NO_OBJECT_ATTRIBUTES, &Config, WDF_NO_HANDLE);
}
