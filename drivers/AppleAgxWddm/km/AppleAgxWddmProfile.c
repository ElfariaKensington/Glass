/* SPDX-License-Identifier: MIT */
#include "AppleAgxWddm.h"
#include "agxw_agx3_boot.h"

/* No INF installs this value. It selects an inert diagnostic profile only;
 * trusted J813 resource/identity and firmware ownership are separate work. */
NTSTATUS AgxwSelectHardwareProfile(PAGXW_ADAPTER Adapter)
{
    HANDLE key = NULL;
    UNICODE_STRING name;
    NTSTATUS status;
    ULONG bytes = 0, id = AGXW_PROFILE_G14;
    UCHAR buffer[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + sizeof(ULONG)];
    const struct agxw_hardware_profile *profile;
    if (Adapter == NULL || Adapter->PhysicalDeviceObject == NULL)
        return STATUS_INVALID_PARAMETER;

    status = IoOpenDeviceRegistryKey(Adapter->PhysicalDeviceObject,
                                     PLUGPLAY_REGKEY_DRIVER, KEY_READ, &key);
    if (!NT_SUCCESS(status))
        return status;
    RtlInitUnicodeString(&name, L"AgxwDiagnosticHardwareProfile");
    RtlZeroMemory(buffer, sizeof(buffer));
    status = ZwQueryValueKey(key, &name, KeyValuePartialInformation, buffer,
                             sizeof(buffer), &bytes);
    ZwClose(key);
    if (status == STATUS_OBJECT_NAME_NOT_FOUND)
    {
        /* A PnP restart keeps the profile the live identity selected. */
        if (Adapter->HardwareProfile != NULL)
            return STATUS_SUCCESS;
        id = AGXW_PROFILE_G14;
    }
    else if (!NT_SUCCESS(status))
    {
        return status;
    }
    else
    {
        const KEY_VALUE_PARTIAL_INFORMATION *value = (const void *)buffer;
        if (bytes < FIELD_OFFSET(KEY_VALUE_PARTIAL_INFORMATION, Data) + sizeof(id) ||
            bytes > sizeof(buffer) || value->Type != REG_DWORD ||
            value->DataLength != sizeof(id))
            return STATUS_INVALID_PARAMETER;
        RtlCopyMemory(&id, value->Data, sizeof(id));
    }
    profile = agxw_profile_lookup(id);
    if (profile == NULL)
        return STATUS_INVALID_PARAMETER;
    if (id == AGXW_PROFILE_J813 && Adapter->StartMode != AGXW_START_MODE_CAPS_PROBE &&
        Adapter->StartMode != AGXW_START_MODE_G17_BOOT_PROBE &&
        Adapter->StartMode != AGXW_START_MODE_G17_RENDER &&
        !(Adapter->StartMode == AGXW_START_MODE_FULL &&
          Adapter->J813UnifiedResourcesReady && !Adapter->IsJ516cUnified &&
          !Adapter->IsJ313Unified))
        return STATUS_NOT_SUPPORTED;
    if (id == AGXW_PROFILE_J516C &&
        !(Adapter->StartMode == AGXW_START_MODE_FULL &&
          Adapter->J813UnifiedResourcesReady && Adapter->IsJ516cUnified &&
          Adapter->J813UnifiedResources.gpu[0].start == AGXW_G15C_SGX_BASE))
        return STATUS_NOT_SUPPORTED;
    if (id == AGXW_PROFILE_J514S &&
        !(Adapter->StartMode == AGXW_START_MODE_FULL &&
          Adapter->J813UnifiedResourcesReady && Adapter->IsJ516cUnified &&
          Adapter->J813UnifiedResources.gpu[0].start == AGXW_G15S_SGX_BASE))
        return STATUS_NOT_SUPPORTED;
    if (id == AGXW_PROFILE_J313 &&
        !(Adapter->StartMode == AGXW_START_MODE_FULL &&
          Adapter->J813UnifiedResourcesReady && Adapter->IsJ313Unified))
        return STATUS_NOT_SUPPORTED;
    if (id == AGXW_PROFILE_T6000_G13 &&
        Adapter->StartMode != AGXW_START_MODE_FULL)
        return STATUS_NOT_SUPPORTED;
    /* The G17 startup is meaningless on any other profile; unified PDOs must
     * match their exact hardware profile (AURA8171 -> J813, AURA6031 -> J516C,
     * AURA6030 -> J514S, AURA8101 -> J313). */
    if (id != AGXW_PROFILE_J813 &&
        (Adapter->StartMode == AGXW_START_MODE_G17_BOOT_PROBE ||
         Adapter->StartMode == AGXW_START_MODE_G17_RENDER ||
         (Adapter->J813UnifiedResourcesReady && !Adapter->IsJ516cUnified &&
          !Adapter->IsJ313Unified)))
        return STATUS_NOT_SUPPORTED;
    if (Adapter->J813UnifiedResourcesReady && Adapter->IsJ516cUnified) {
        uint32_t expectedId = (Adapter->J813UnifiedResources.gpu[0].start == AGXW_G15S_SGX_BASE)
            ? AGXW_PROFILE_J514S : AGXW_PROFILE_J516C;
        if (id != expectedId)
            return STATUS_NOT_SUPPORTED;
    }
    if (id != AGXW_PROFILE_J313 &&
        Adapter->J813UnifiedResourcesReady && Adapter->IsJ313Unified)
        return STATUS_NOT_SUPPORTED;
    if (Adapter->HardwareProfile != NULL && Adapter->HardwareProfile != profile)
        return STATUS_INVALID_DEVICE_STATE;
    /* Same-profile G14 PnP restart retains the existing lifecycle contract.
     * A live or retained adapter can never acquire a new profile. */
    if ((Adapter->Started || Adapter->FirmwareBooted || Adapter->HardwarePrepared ||
         Adapter->VmTable.live_count || Adapter->UserUat.live_count) &&
        Adapter->HardwareProfile != profile)
        return STATUS_INVALID_DEVICE_STATE;
    Adapter->HardwareProfile = profile;
    if (agxw_profile_is_unified(profile))
    {
        /* The requested profile must not impersonate measured GET_PARAMS. */
        Adapter->Identity.chip_id = 0;
        Adapter->Identity.gpu_generation = 0;
        Adapter->Identity.gpu_variant = 0;
        Adapter->Identity.gpu_revision = 0;
        Adapter->Identity.features = 0;
    }
    return STATUS_SUCCESS;
}

NTSTATUS AgxwAdoptMeasuredGpuProfile(PAGXW_ADAPTER Adapter,
                                     uint32_t GpuGeneration)
{
    const struct agxw_hardware_profile *profile;

    if (Adapter == NULL)
        return STATUS_INVALID_PARAMETER;
    /* An explicit J813/J516C diagnostic profile is not overridden by the
     * fused identity; it exists to exercise those profiles on other parts. */
    if (Adapter->HardwareProfile != NULL &&
        Adapter->HardwareProfile->id != AGXW_PROFILE_G14)
        return STATUS_SUCCESS;
    if (GpuGeneration == 13u)
        profile = agxw_profile_lookup(AGXW_PROFILE_T6000_G13);
    else if (GpuGeneration == 14u)
        profile = agxw_profile_lookup(AGXW_PROFILE_G14);
    else
        return STATUS_NOT_SUPPORTED;
    if (profile == NULL)
        return STATUS_NOT_SUPPORTED;
    if ((Adapter->Started || Adapter->FirmwareBooted ||
         Adapter->HardwarePrepared || Adapter->VmTable.live_count ||
         Adapter->UserUat.live_count) &&
        Adapter->HardwareProfile != profile)
        return STATUS_INVALID_DEVICE_STATE;
    Adapter->HardwareProfile = profile;
    return STATUS_SUCCESS;
}

const struct agxw_hardware_profile *AgxwHardwareProfile(PAGXW_ADAPTER Adapter)
{
    return Adapter && Adapter->HardwareProfile ? Adapter->HardwareProfile
                                               : agxw_profile_lookup(AGXW_PROFILE_G14);
}

VOID AgxwProfileMmuCaps(PAGXW_ADAPTER Adapter, DXGK_GPUMMUCAPS *Caps)
{
    const struct agxw_hardware_profile *profile = AgxwHardwareProfile(Adapter);
    Caps->VirtualAddressBitCount = profile->uat.l0_bit;
    Caps->PageTableLevelCount = 3;
    if (agxw_profile_is_unified(profile))
    {
        Caps->NoExecuteMemorySupported = 0;
        Caps->CacheCoherentMemorySupported = 0;
        Caps->PageTableUpdateRequireAddressSpaceIdle = 0;
    }
}

NTSTATUS AgxwProfileLevelDesc(PAGXW_ADAPTER Adapter, UINT Level,
                              DXGK_PAGE_TABLE_LEVEL_DESC *Desc)
{
    const struct agxw_hardware_profile *profile = AgxwHardwareProfile(Adapter);
    if (Desc == NULL || Level >= 3)
        return STATUS_INVALID_PARAMETER;
    RtlZeroMemory(Desc, sizeof(*Desc));
    Desc->PageTableIndexBitCount = Level == 0   ? 13
                                   : Level == 1 ? 11
                                                : profile->uat.l0_bit - 36;
    Desc->PageTableSizeInBytes = 0x4000;
    Desc->PageTableAlignmentInBytes = 0x4000;
    Desc->PageTableSegmentId = AGXW_SEGMENT_APERTURE;
    Desc->PagingProcessPageTableSegmentId = AGXW_SEGMENT_APERTURE;
    return STATUS_SUCCESS;
}

#define AGXW_GPU_VERSION_NAME_LENGTH 32u
struct agxw_gpu_version_wire
{
    WCHAR BiosVersion[AGXW_GPU_VERSION_NAME_LENGTH];
    WCHAR GpuArchitecture[AGXW_GPU_VERSION_NAME_LENGTH];
};

_Static_assert(sizeof(struct agxw_gpu_version_wire) == 128u,
               "GPU version wire ABI drift");

NTSTATUS AgxwQueryGpuVersion(PAGXW_ADAPTER Adapter,
                             const DXGKARG_QUERYADAPTERINFO *Query)
{
    struct agxw_gpu_version_wire *version;
    static const WCHAR g14_bios[] = L"Aura/Mu";
    static const WCHAR g14_arch[] = L"Apple M2 Pro G14S";
    static const WCHAR j813_bios[] = L"Aura/Mu";
    static const WCHAR j813_arch[] = L"Apple M5 G17G";
    static const WCHAR j516c_bios[] = L"Aura/Mu";
    static const WCHAR j516c_arch[] = L"Apple M3 Max G15C";
    static const WCHAR j514s_arch[] = L"Apple M3 Pro G15S";
    static const WCHAR t6000_bios[] = L"Aura/Mu";
    static const WCHAR t6000_arch[] = L"Apple M1 Pro G13S";
    static const WCHAR j313_bios[] = L"Aura/Mu";
    static const WCHAR j313_arch[] = L"Apple M1 G13G";

    if (Query->OutputDataSize < sizeof(*version))
    {
        return STATUS_BUFFER_TOO_SMALL;
    }
    version = (struct agxw_gpu_version_wire *)Query->pOutputData;
    RtlZeroMemory(version, Query->OutputDataSize);
    if (AgxwHardwareProfile(Adapter)->id == AGXW_PROFILE_J313)
    {
        RtlCopyMemory(version->BiosVersion, j313_bios, sizeof(j313_bios));
        RtlCopyMemory(version->GpuArchitecture, j313_arch, sizeof(j313_arch));
    }
    else if (AgxwHardwareProfile(Adapter)->id == AGXW_PROFILE_J516C)
    {
        RtlCopyMemory(version->BiosVersion, j516c_bios, sizeof(j516c_bios));
        RtlCopyMemory(version->GpuArchitecture, j516c_arch, sizeof(j516c_arch));
    }
    else if (AgxwHardwareProfile(Adapter)->id == AGXW_PROFILE_J514S)
    {
        RtlCopyMemory(version->BiosVersion, j516c_bios, sizeof(j516c_bios));
        RtlCopyMemory(version->GpuArchitecture, j514s_arch, sizeof(j514s_arch));
    }
    else if (AgxwHardwareProfile(Adapter)->id == AGXW_PROFILE_J813)
    {
        RtlCopyMemory(version->BiosVersion, j813_bios, sizeof(j813_bios));
        RtlCopyMemory(version->GpuArchitecture, j813_arch, sizeof(j813_arch));
    }
    else if (AgxwHardwareProfile(Adapter)->id == AGXW_PROFILE_T6000_G13)
    {
        RtlCopyMemory(version->BiosVersion, t6000_bios, sizeof(t6000_bios));
        RtlCopyMemory(version->GpuArchitecture, t6000_arch, sizeof(t6000_arch));
    }
    else
    {
        RtlCopyMemory(version->BiosVersion, g14_bios, sizeof(g14_bios));
        RtlCopyMemory(version->GpuArchitecture, g14_arch, sizeof(g14_arch));
    }
    return STATUS_SUCCESS;
}
