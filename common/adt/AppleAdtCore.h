/* SPDX-License-Identifier: MIT */
/*
 * AppleAdtCore.h - Shared, zero-allocation Apple Device Tree (ADT) reader.
 *
 * Parses the live iBoot ADT mapped by Aura EL2 (ADT_EL2_42_BIT = 0x5300000000)
 * to discover the running Apple Silicon SoC chip ID, coprocessor firmware
 * segment-ranges (__TEXT, __DATA), DAPF windows, sensor calibration blobs,
 * and factory wireless addresses without hardcoding per-board parsers.
 */
#ifndef APPLE_ADT_CORE_H_
#define APPLE_ADT_CORE_H_

#include <stdint.h>
#include <stddef.h>

#define APPLE_ADT_AURA_EL2_PA_36BIT  0xF30000000ULL
#define APPLE_ADT_AURA_EL2_PA_42BIT  0x5300000000ULL
#define APPLE_ADT_AURA_EL2_PA        APPLE_ADT_AURA_EL2_PA_42BIT
#define APPLE_ADT_PROBE_BYTES        0x40000u /* 256 KiB safe probe prefix (fits 384 KiB M1 ADT) */

/*
 * Select the live Aura EL2 ADT physical alias from ID_AA64MMFR0_EL1.PARange
 * (bits [3:0]): 36-bit PA SoCs (PARange <= 1: T8103 M1, T8112 M2) use
 * ADT_EL2_36_BIT (0xF30000000); 40/42/48-bit SoCs (M1 Pro/Max+, M2 Pro/Max+,
 * M3/M4/M5/M6) use ADT_EL2_42_BIT (0x5300000000).
 */
static __inline uint64_t
AppleAdtAuraEl2PaFromMmfr0(uint64_t mmfr0)
{
    return ((mmfr0 & 0xFu) <= 1u) ? APPLE_ADT_AURA_EL2_PA_36BIT
                                  : APPLE_ADT_AURA_EL2_PA_42BIT;
}
#define APPLE_ADT_MAP_BYTES_M1       0x60000u /* 384 KiB (M1 / T8103) */
#define APPLE_ADT_MAP_BYTES_DEFAULT  0x7C000u /* 496 KiB (compact SoCs) */
#define APPLE_ADT_MAP_BYTES_LARGE    0x98000u /* 608 KiB (Max/Pro SoCs) */
#define APPLE_ADT_MAP_BYTES_T6050    0xB8000u /* 736 KiB (T6050 / M5 Pro ADT) */
#define APPLE_ADT_MAX_DAPF_RANGES    16u
#define APPLE_ADT_MAX_DEPTH          16u

typedef struct _APPLE_ADT_SEG {
    uint64_t Phys;
    uint64_t Iova;
    uint64_t Remap;
    uint32_t Size;
    uint32_t Flags;
} APPLE_ADT_SEG;

typedef struct _APPLE_ADT_DAPF_RANGE {
    uint64_t Start;
    uint64_t End;
    uint32_t R20;
    uint32_t R0;
    uint32_t R4;
    uint32_t Reserved;
} APPLE_ADT_DAPF_RANGE;

typedef struct _APPLE_ADT_INFO {
    uint32_t Valid;
    uint64_t AdtPhys;

    uint32_t AneFound;
    APPLE_ADT_SEG AneText;
    APPLE_ADT_SEG AneData;
    uint32_t AneType;

    uint32_t IspFound;
    APPLE_ADT_SEG IspText;
    APPLE_ADT_SEG IspData;
    uint32_t IspPlatformId;

    uint32_t AveFound;
    APPLE_ADT_SEG AveText;
    APPLE_ADT_SEG AveData;

    uint32_t AneDapfCount;
    APPLE_ADT_DAPF_RANGE AneDapf[APPLE_ADT_MAX_DAPF_RANGES];

    uint32_t IspDapfCount;
    APPLE_ADT_DAPF_RANGE IspDapf[APPLE_ADT_MAX_DAPF_RANGES];

    uint32_t BtMacValid;
    uint8_t BtMac[6];
    uint8_t WifiMacValid;
    uint8_t Pad0;
    uint8_t WifiMac[6];
    uint8_t Pad1[2];

    char TargetType[16];
} APPLE_ADT_INFO;

static __inline uint32_t
AppleAdtRd32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static __inline uint64_t
AppleAdtRd64(const uint8_t *p)
{
    return (uint64_t)AppleAdtRd32(p) | ((uint64_t)AppleAdtRd32(p + 4) << 32);
}

static __inline int
AppleAdtStrEq(const char *a, size_t maxA, const char *b)
{
    size_t i = 0;
    for (; i < maxA && b[i] != '\0'; ++i) {
        if (a[i] != b[i])
            return 0;
    }
    if (b[i] != '\0')
        return 0;
    return (i == maxA) || (a[i] == '\0');
}

/*
 * Check whether an ADT string-list property (NUL-delimited tokens, optionally
 * without a trailing NUL on the final token) contains an exact token equal to
 * needle.
 */
static __inline int
AppleAdtCompatListContains(const uint8_t *value, uint32_t size, const char *needle)
{
    uint32_t start = 0u;
    if (!value || size == 0u || !needle || needle[0] == '\0')
        return 0;
    for (uint32_t end = 0u; ; ++end) {
        if (end == size || value[end] == 0u) {
            if (end > start &&
                AppleAdtStrEq((const char *)value + start, end - start, needle))
                return 1;
            if (end == size)
                break;
            start = end + 1u;
        }
    }
    return 0;
}

static __inline int
AppleAdtMatchIndexedNode(const char *nodeName, uint32_t nodeLen,
                         const char *prefix, uint32_t maxIndex, uint32_t *outIdx)
{
    uint32_t pLen = 0u;
    uint32_t idx = 0u;
    if (!nodeName || !prefix || !outIdx)
        return 0;
    while (prefix[pLen] != '\0') {
        if (pLen >= nodeLen || nodeName[pLen] != prefix[pLen])
            return 0;
        ++pLen;
    }
    if (pLen >= nodeLen || nodeName[pLen] < '0' || nodeName[pLen] > '9')
        return 0;
    for (uint32_t i = pLen; i < nodeLen && nodeName[i] != '\0'; ++i) {
        if (nodeName[i] < '0' || nodeName[i] > '9')
            return 0;
        idx = idx * 10u + (uint32_t)(nodeName[i] - '0');
        if (idx >= maxIndex)
            return 0;
    }
    *outIdx = idx;
    return 1;
}

static __inline uint32_t
AppleAdtMapBytesForChip(uint32_t chipId)
{
    switch (chipId) {
    case 0x8103u:
        return APPLE_ADT_MAP_BYTES_M1;
    case 0x6030u:
    case 0x6031u:
    case 0x6034u:
    case 0x6041u:
        return APPLE_ADT_MAP_BYTES_LARGE;
    case 0x6050u:
        return APPLE_ADT_MAP_BYTES_T6050;
    default:
        return APPLE_ADT_MAP_BYTES_DEFAULT;
    }
}

static __inline void
AppleAdtParseSegRanges(const uint8_t *val, uint32_t len,
                       uint32_t *outFound, APPLE_ADT_SEG *outText, APPLE_ADT_SEG *outData)
{
    if (len < 64u || (len % 32u) != 0u)
        return;
    /* Record 0 = __TEXT, Record 1 = __DATA */
    outText->Phys  = AppleAdtRd64(val + 0);
    outText->Iova  = AppleAdtRd64(val + 8);
    outText->Remap = AppleAdtRd64(val + 16);
    outText->Size  = AppleAdtRd32(val + 24);
    outText->Flags = AppleAdtRd32(val + 28);

    outData->Phys  = AppleAdtRd64(val + 32);
    outData->Iova  = AppleAdtRd64(val + 40);
    outData->Remap = AppleAdtRd64(val + 48);
    outData->Size  = AppleAdtRd32(val + 56);
    outData->Flags = AppleAdtRd32(val + 60);

    if (outText->Phys != 0ULL && outText->Size != 0u &&
        outData->Phys != 0ULL && outData->Size != 0u) {
        *outFound = 1u;
    }
}

static __inline void
AppleAdtParseDapf(const uint8_t *val, uint32_t len,
                  uint32_t *outCount, APPLE_ADT_DAPF_RANGE *outRanges)
{
    /* Each ADT dapf-instance-0 record is 52 bytes (0x34):
     *   +0x00 u64 start, +0x08 u64 end, +0x10 u32 r20, ... */
    if (len == 0u || (len % 52u) != 0u)
        return;
    uint32_t n = len / 52u;
    if (n > APPLE_ADT_MAX_DAPF_RANGES)
        n = APPLE_ADT_MAX_DAPF_RANGES;
    for (uint32_t i = 0; i < n; ++i) {
        const uint8_t *r = val + i * 52u;
        outRanges[i].Start = AppleAdtRd64(r + 0);
        outRanges[i].End   = AppleAdtRd64(r + 8);
        outRanges[i].R20   = AppleAdtRd32(r + 16);
        outRanges[i].R4    = AppleAdtRd32(r + 24);
        outRanges[i].R0    = ((uint32_t)r[49] << 4) | (uint32_t)r[50];
        outRanges[i].Reserved = 0u;
    }
    *outCount = n;
}

/*
 * Generic zero-allocation ADT property visitor callback.
 * Return non-zero to continue walking, 0 to stop early.
 */
typedef int (*APPLE_ADT_PROP_CALLBACK)(
    const char *const *path,
    const uint32_t *pathLen,
    uint32_t depth,
    const char *propName,
    const uint8_t *propVal,
    uint32_t propSize,
    uint32_t propRawSize,
    void *userCtx);

/*
 * Iterative zero-allocation, zero-recursion ADT property walker.
 * Uses a bounded fixed-depth stack (APPLE_ADT_MAX_DEPTH) so kernel drivers
 * satisfy strict non-recursive stack-depth verification.
 */
static __inline int
AppleAdtWalkProps(const uint8_t *buf, uint32_t size, APPLE_ADT_PROP_CALLBACK cb, void *userCtx)
{
    const char *path[APPLE_ADT_MAX_DEPTH];
    uint32_t pathLen[APPLE_ADT_MAX_DEPTH];
    uint32_t remChildren[APPLE_ADT_MAX_DEPTH];
    uint32_t pos = 0u;
    uint32_t depth = 0u;

    if (!buf || size < 8u || !cb)
        return 0;

    for (;;) {
        if (depth >= APPLE_ADT_MAX_DEPTH || pos + 8u > size)
            return 0;

        uint32_t nProps = AppleAdtRd32(buf + pos);
        uint32_t nChildren = AppleAdtRd32(buf + pos + 4u);
        pos += 8u;

        if (nProps > 512u || nChildren > 512u)
            return 0;

        uint32_t propsStart = pos;
        const char *nodeName = "";
        uint32_t nodeNameLen = 0u;
        uint32_t cursor = propsStart;

        for (uint32_t i = 0u; i < nProps; ++i) {
            if (cursor + 36u > size)
                return 0;
            const char *pName = (const char *)(buf + cursor);
            uint32_t pSize = AppleAdtRd32(buf + cursor + 32u) & 0x7fffffffu;
            uint32_t pAligned = (pSize + 3u) & ~3u;
            if (pSize > size || cursor + 36u + pAligned > size)
                return 0;
            if (AppleAdtStrEq(pName, 32u, "name")) {
                nodeName = (const char *)(buf + cursor + 36u);
                nodeNameLen = pSize;
            }
            cursor += 36u + pAligned;
        }

        if (depth == 0u && !AppleAdtStrEq(nodeName, nodeNameLen, "device-tree"))
            return 0;

        path[depth] = nodeName;
        pathLen[depth] = nodeNameLen;

        uint32_t c2 = propsStart;
        for (uint32_t i = 0u; i < nProps; ++i) {
            const char *pName = (const char *)(buf + c2);
            uint32_t rawSize = AppleAdtRd32(buf + c2 + 32u);
            uint32_t pSize = rawSize & 0x7fffffffu;
            uint32_t pAligned = (pSize + 3u) & ~3u;
            const uint8_t *val = buf + c2 + 36u;

            if (!cb(path, pathLen, depth, pName, val, pSize, rawSize, userCtx))
                return 1;
            c2 += 36u + pAligned;
        }

        pos = cursor;
        remChildren[depth] = nChildren;

        while (remChildren[depth] == 0u) {
            if (depth == 0u)
                return 1;
            --depth;
        }
        --remChildren[depth];
        ++depth;
    }
}

static uint32_t
AppleAdtChipIdFromCompatible(const uint8_t *value, uint32_t size)
{
    static const struct {
        const char *Compat;
        uint32_t ChipId;
    } kArmIoChips[] = {
        { "arm-io,t8152", 0x8152u },
        { "arm-io,t8142", 0x8142u },
        { "arm-io,t8140", 0x8140u },
        { "arm-io,t8132", 0x8132u },
        { "arm-io,t8122", 0x8122u },
        { "arm-io,t8112", 0x8112u },
        { "arm-io,t8103", 0x8103u },
        { "arm-io,t6050", 0x6050u },
        { "arm-io,t6041", 0x6041u },
        { "arm-io,t6040", 0x6040u },
        { "arm-io,t6034", 0x6034u },
        { "arm-io,t6032", 0x6032u },
        { "arm-io,t6031", 0x6031u },
        { "arm-io,t6030", 0x6030u },
        { "arm-io,t6022", 0x6022u },
        { "arm-io,t6021", 0x6021u },
        { "arm-io,t6020", 0x6020u },
        { "arm-io,t6002", 0x6002u },
        { "arm-io,t6001", 0x6001u },
        { "arm-io,t6000", 0x6000u },
    };

    for (size_t i = 0; i < sizeof(kArmIoChips) / sizeof(kArmIoChips[0]); ++i) {
        if (AppleAdtCompatListContains(value, size, kArmIoChips[i].Compat))
            return kArmIoChips[i].ChipId;
    }
    return 0u;
}

typedef struct _APPLE_ADT_CHIP_ID_QUERY {
    uint32_t Chosen;
    uint32_t Compatible;
} APPLE_ADT_CHIP_ID_QUERY;

static int
AppleAdtChipIdCallback(
    const char *const *path,
    const uint32_t *pathLen,
    uint32_t depth,
    const char *propName,
    const uint8_t *propVal,
    uint32_t propSize,
    uint32_t propRawSize,
    void *userCtx)
{
    APPLE_ADT_CHIP_ID_QUERY *query = (APPLE_ADT_CHIP_ID_QUERY *)userCtx;
    (void)propRawSize;

    if (depth != 1u)
        return 1;
    if (AppleAdtStrEq(path[1], pathLen[1], "chosen") &&
        AppleAdtStrEq(propName, 32u, "chip-id") && propSize >= 4u) {
        uint32_t id = AppleAdtRd32(propVal);
        if (id >= 0x6000u && id <= 0xFFFFu) {
            query->Chosen = id;
            return 0;
        }
    } else if (AppleAdtStrEq(path[1], pathLen[1], "arm-io") &&
               AppleAdtStrEq(propName, 32u, "compatible")) {
        query->Compatible = AppleAdtChipIdFromCompatible(propVal, propSize);
    }
    return 1;
}

/*
 * Prefer /chosen/chip-id and fall back to /arm-io/compatible.
 * A probed prefix may end after a valid property and before the full tree.
 */
static __inline uint32_t
AppleAdtDetectChipId(const uint8_t *buf, uint32_t size)
{
    APPLE_ADT_CHIP_ID_QUERY query = {0u, 0u};

    if (!buf || size < 64u)
        return 0u;

    uint32_t nProps = AppleAdtRd32(buf + 0u);
    uint32_t nChildren = AppleAdtRd32(buf + 4u);
    if (nProps == 0u || nProps >= 128u || nChildren == 0u || nChildren >= 128u)
        return 0u;

    (void)AppleAdtWalkProps(buf, size, AppleAdtChipIdCallback, &query);
    return query.Chosen != 0u ? query.Chosen : query.Compatible;
}

static __inline int
AppleAdtIsValidUnicastMac(const uint8_t mac[6])
{
    int anyNonZero = 0;
    int anyNonFF = 0;
    if (!mac || (mac[0] & 1u) != 0u)
        return 0;
    for (unsigned i = 0u; i < 6u; ++i) {
        if (mac[i] != 0x00u)
            anyNonZero = 1;
        if (mac[i] != 0xFFu)
            anyNonFF = 1;
    }
    return anyNonZero && anyNonFF;
}

typedef struct _APPLE_ADT_WIFI_MAC_QUERY {
    int ArmIoWlanValid;
    uint8_t ArmIoWlanMac[6];
    int ChosenWifiValid;
    uint8_t ChosenWifiMac[6];
} APPLE_ADT_WIFI_MAC_QUERY;

static int
AppleAdtWifiMacCallback(
    const char *const *path,
    const uint32_t *pathLen,
    uint32_t depth,
    const char *propName,
    const uint8_t *propVal,
    uint32_t propSize,
    uint32_t propRawSize,
    void *userCtx)
{
    APPLE_ADT_WIFI_MAC_QUERY *q = (APPLE_ADT_WIFI_MAC_QUERY *)userCtx;
    (void)propRawSize;

    if (propSize != 6u || !AppleAdtIsValidUnicastMac(propVal))
        return 1;

    if (depth == 2u &&
        AppleAdtStrEq(path[1], pathLen[1], "arm-io") &&
        AppleAdtStrEq(path[2], pathLen[2], "wlan") &&
        AppleAdtStrEq(propName, 32u, "local-mac-address")) {
        for (unsigned i = 0u; i < 6u; ++i)
            q->ArmIoWlanMac[i] = propVal[i];
        q->ArmIoWlanValid = 1;
    } else if (depth == 1u &&
               AppleAdtStrEq(path[1], pathLen[1], "chosen") &&
               AppleAdtStrEq(propName, 32u, "mac-address-wifi0")) {
        for (unsigned i = 0u; i < 6u; ++i)
            q->ChosenWifiMac[i] = propVal[i];
        q->ChosenWifiValid = 1;
    }
    return 1;
}

/*
 * Resolve the factory Wi-Fi MAC address from the live ADT.
 * Prefers /arm-io/wlan local-mac-address and falls back to /chosen
 * mac-address-wifi0, rejecting multicast, all-zero, and broadcast values.
 */
static __inline int
AppleAdtQueryWifiMac(const uint8_t *buf, uint32_t size, uint8_t outMac[6])
{
    APPLE_ADT_WIFI_MAC_QUERY q;
    uint8_t *p = (uint8_t *)&q;

    if (!outMac)
        return 0;
    for (unsigned i = 0u; i < 6u; ++i)
        outMac[i] = 0u;
    if (!buf || size < 64u)
        return 0;
    for (size_t i = 0; i < sizeof(q); ++i)
        p[i] = 0u;

    (void)AppleAdtWalkProps(buf, size, AppleAdtWifiMacCallback, &q);
    if (q.ArmIoWlanValid) {
        for (unsigned i = 0u; i < 6u; ++i)
            outMac[i] = q.ArmIoWlanMac[i];
        return 1;
    }
    if (q.ChosenWifiValid) {
        for (unsigned i = 0u; i < 6u; ++i)
            outMac[i] = q.ChosenWifiMac[i];
        return 1;
    }
    return 0;
}

typedef struct _APPLE_ADT_ARMIO_SEG_QUERY {
    const char *TargetName;
    int RequirePreloaded;
    int MatchedNode;
    int Preloaded;
    uint32_t Found;
    APPLE_ADT_SEG Text;
    APPLE_ADT_SEG Data;
} APPLE_ADT_ARMIO_SEG_QUERY;

static int
AppleAdtArmIoSegCallback(
    const char *const *path,
    const uint32_t *pathLen,
    uint32_t depth,
    const char *propName,
    const uint8_t *propVal,
    uint32_t propSize,
    uint32_t propRawSize,
    void *userCtx)
{
    APPLE_ADT_ARMIO_SEG_QUERY *q = (APPLE_ADT_ARMIO_SEG_QUERY *)userCtx;
    (void)propRawSize;

    if (depth < 2u || !AppleAdtStrEq(path[1], pathLen[1], "arm-io"))
        return 1;
    if (!AppleAdtStrEq(path[depth], pathLen[depth], q->TargetName))
        return 1;

    q->MatchedNode = 1;
    if (AppleAdtStrEq(propName, 32u, "pre-loaded") && propSize >= 4u) {
        if (AppleAdtRd32(propVal) != 0u)
            q->Preloaded = 1;
    } else if (AppleAdtStrEq(propName, 32u, "segment-ranges") && propSize >= 64u) {
        AppleAdtParseSegRanges(propVal, propSize, &q->Found, &q->Text, &q->Data);
    }
    return 1;
}

static __inline int
AppleAdtFindArmIoSegments(
    const uint8_t *buf,
    uint32_t size,
    const char *nodeName,
    int requirePreloaded,
    APPLE_ADT_SEG *outText,
    APPLE_ADT_SEG *outData)
{
    APPLE_ADT_ARMIO_SEG_QUERY q;
    uint8_t *p = (uint8_t *)&q;
    for (size_t i = 0; i < sizeof(q); ++i)
        p[i] = 0;
    q.TargetName = nodeName;
    q.RequirePreloaded = requirePreloaded;

    if (!AppleAdtWalkProps(buf, size, AppleAdtArmIoSegCallback, &q))
        return 0;
    if (!q.MatchedNode || !q.Found)
        return 0;
    if (requirePreloaded && !q.Preloaded)
        return 0;
    if (outText)
        *outText = q.Text;
    if (outData)
        *outData = q.Data;
    return 1;
}

static int
AppleAdtInfoCallback(
    const char *const *path,
    const uint32_t *pathLen,
    uint32_t depth,
    const char *pName,
    const uint8_t *val,
    uint32_t pSize,
    uint32_t rawSize,
    void *userCtx)
{
    APPLE_ADT_INFO *info = (APPLE_ADT_INFO *)userCtx;
    const char *nodeName = path[depth];
    uint32_t nodeNameLen = pathLen[depth];

    int isChosen = (depth == 1u && AppleAdtStrEq(nodeName, nodeNameLen, "chosen"));
    int inArmIo  = (depth >= 2u && AppleAdtStrEq(path[1], pathLen[1], "arm-io"));
    int isAne    = inArmIo && (
        (depth == 2u && (AppleAdtStrEq(nodeName, nodeNameLen, "ane") ||
                         AppleAdtStrEq(nodeName, nodeNameLen, "ane0"))) ||
        (depth == 3u && (AppleAdtStrEq(path[2], pathLen[2], "ane") ||
                         AppleAdtStrEq(path[2], pathLen[2], "ane0"))));
    int isIsp    = inArmIo && (
        (depth == 2u && (AppleAdtStrEq(nodeName, nodeNameLen, "isp") ||
                         AppleAdtStrEq(nodeName, nodeNameLen, "isp0"))) ||
        (depth == 3u && (AppleAdtStrEq(path[2], pathLen[2], "isp") ||
                         AppleAdtStrEq(path[2], pathLen[2], "isp0"))));
    int isAve    = inArmIo && (
        (depth == 2u && (AppleAdtStrEq(nodeName, nodeNameLen, "ave") ||
                         AppleAdtStrEq(nodeName, nodeNameLen, "ave0"))) ||
        (depth == 3u && (AppleAdtStrEq(path[2], pathLen[2], "ave") ||
                         AppleAdtStrEq(path[2], pathLen[2], "ave0"))));
    int isDartAne = (inArmIo && depth == 2u &&
                     (AppleAdtStrEq(nodeName, nodeNameLen, "dart-ane") ||
                      AppleAdtStrEq(nodeName, nodeNameLen, "dart-ane0")));
    int isDartIsp = (inArmIo && depth == 2u &&
                     (AppleAdtStrEq(nodeName, nodeNameLen, "dart-isp") ||
                      AppleAdtStrEq(nodeName, nodeNameLen, "dart-isp0")));

    if (depth == 0u && AppleAdtStrEq(pName, 32u, "target-type") && pSize > 0u &&
        info->TargetType[0] == '\0') {
        uint32_t out = 0u;
        for (uint32_t i = 0u; i < pSize && out + 1u < sizeof(info->TargetType); ++i) {
            uint8_t ch = val[i];
            if (ch == 0u)
                break;
            if (ch >= 'A' && ch <= 'Z')
                ch = (uint8_t)(ch - 'A' + 'a');
            if ((ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') ||
                ch == '-' || ch == '_')
                info->TargetType[out++] = (char)ch;
        }
        info->TargetType[out] = '\0';
    }
    if (isChosen && pSize == 6u && (rawSize & 0x80000000u) == 0u) {
        uint8_t allZero = (uint8_t)(val[0] | val[1] | val[2] | val[3] | val[4] | val[5]);
        uint8_t allFf   = (uint8_t)(val[0] & val[1] & val[2] & val[3] & val[4] & val[5]);
        if (allZero != 0u && allFf != 0xffu) {
            if (AppleAdtStrEq(pName, 32u, "mac-address-bluetooth0")) {
                for (uint32_t b = 0; b < 6u; ++b) info->BtMac[b] = val[b];
                info->BtMacValid = 1u;
            } else if (AppleAdtStrEq(pName, 32u, "mac-address-wifi0")) {
                for (uint32_t b = 0; b < 6u; ++b) info->WifiMac[b] = val[b];
                info->WifiMacValid = 1u;
            }
        }
    }
    if (isAne) {
        if (AppleAdtStrEq(pName, 32u, "segment-ranges") && !info->AneFound) {
            AppleAdtParseSegRanges(val, pSize, &info->AneFound,
                                   &info->AneText, &info->AneData);
        } else if (AppleAdtStrEq(pName, 32u, "ane-type") && pSize >= 4u) {
            info->AneType = AppleAdtRd32(val);
        }
    }
    if (isIsp) {
        if (AppleAdtStrEq(pName, 32u, "segment-ranges") && !info->IspFound) {
            AppleAdtParseSegRanges(val, pSize, &info->IspFound,
                                   &info->IspText, &info->IspData);
        } else if ((AppleAdtStrEq(pName, 32u, "platform-id") ||
                    AppleAdtStrEq(pName, 32u, "sensor-type")) && pSize >= 4u) {
            info->IspPlatformId = AppleAdtRd32(val);
        }
    }
    if (isAve) {
        if (AppleAdtStrEq(pName, 32u, "segment-ranges") && !info->AveFound) {
            AppleAdtParseSegRanges(val, pSize, &info->AveFound,
                                   &info->AveText, &info->AveData);
        }
    }
    if (isDartAne && AppleAdtStrEq(pName, 32u, "dapf-instance-0")) {
        AppleAdtParseDapf(val, pSize, &info->AneDapfCount, info->AneDapf);
    }
    if (isDartIsp && AppleAdtStrEq(pName, 32u, "dapf-instance-0")) {
        AppleAdtParseDapf(val, pSize, &info->IspDapfCount, info->IspDapf);
    }
    return 1;
}

static __inline int
AppleAdtParseBuffer(const uint8_t *buf, uint32_t size, uint64_t adtPhys, APPLE_ADT_INFO *info)
{
    uint8_t *p = (uint8_t *)info;
    for (size_t i = 0; i < sizeof(*info); ++i)
        p[i] = 0;

    if (!AppleAdtWalkProps(buf, size, AppleAdtInfoCallback, info))
        return 0;
    info->Valid = 1u;
    info->AdtPhys = adtPhys;
    return 1;
}

/* -------------------------------------------------------------------------
 * Shared /arm-io/ranges address translation, board-id, GPU identity, and
 * USB-C / USB4 topology discovery from live ADT.
 * ------------------------------------------------------------------------- */

#define APPLE_ADT_MAX_ARMIO_RANGES 16u
#define APPLE_ADT_USB_MAX_PORTS    4u

typedef struct _APPLE_ADT_ARMIO_RANGE {
    uint64_t BusAddr;
    uint64_t ParentAddr;
    uint64_t Size;
} APPLE_ADT_ARMIO_RANGE;

static __inline uint32_t
AppleAdtParseArmIoRanges(
    const uint8_t *val,
    uint32_t len,
    APPLE_ADT_ARMIO_RANGE *ranges,
    uint32_t maxRanges)
{
    uint32_t n;
    if (!val || !ranges || maxRanges == 0u || len < 24u)
        return 0u;
    n = len / 24u;
    if (n > maxRanges)
        n = maxRanges;
    for (uint32_t i = 0u; i < n; ++i) {
        const uint8_t *e = val + (size_t)i * 24u;
        ranges[i].BusAddr    = AppleAdtRd64(e + 0u);
        ranges[i].ParentAddr = AppleAdtRd64(e + 8u);
        ranges[i].Size       = AppleAdtRd64(e + 16u);
    }
    return n;
}

static __inline uint64_t
AppleAdtTranslateArmIoAddr(
    const APPLE_ADT_ARMIO_RANGE *ranges,
    uint32_t rangeCount,
    uint64_t busAddr,
    uint64_t size)
{
    if (!ranges)
        return busAddr;
    for (uint32_t i = 0u; i < rangeCount; ++i) {
        uint64_t b = ranges[i].BusAddr;
        uint64_t s = ranges[i].Size;
        if (busAddr >= b) {
            uint64_t off = busAddr - b;
            if (off <= s && size <= s - off)
                return ranges[i].ParentAddr + off;
        }
    }
    return busAddr;
}

typedef struct _APPLE_ADT_BOARD_ID_QUERY {
    uint32_t BoardId;
    uint32_t Valid;
} APPLE_ADT_BOARD_ID_QUERY;

static __inline int
AppleAdtBoardIdCallback(
    const char *const *path,
    const uint32_t *pathLen,
    uint32_t depth,
    const char *propName,
    const uint8_t *propVal,
    uint32_t propSize,
    uint32_t propRawSize,
    void *userCtx)
{
    APPLE_ADT_BOARD_ID_QUERY *q = (APPLE_ADT_BOARD_ID_QUERY *)userCtx;
    (void)propRawSize;
    if (depth == 1u &&
        AppleAdtStrEq(path[1], pathLen[1], "chosen") &&
        AppleAdtStrEq(propName, 32u, "board-id") &&
        propSize >= 4u) {
        q->BoardId = AppleAdtRd32(propVal);
        q->Valid = 1u;
        return 0;
    }
    return 1;
}

static __inline int
AppleAdtDetectBoardId(const uint8_t *buf, uint32_t size, uint32_t *outBoardId)
{
    APPLE_ADT_BOARD_ID_QUERY q = { 0u, 0u };
    if (!buf || size < 64u || !outBoardId)
        return 0;
    (void)AppleAdtWalkProps(buf, size, AppleAdtBoardIdCallback, &q);
    if (!q.Valid)
        return 0;
    *outBoardId = q.BoardId;
    return 1;
}

/*
 * GPU & internal-display identity summary extracted from live ADT.
 * Profile selection mirrors enum agxw_profile_id (1..22) and explicitly
 * refuses T6032 (M3 Ultra, chip-id 0x6032 -> returns 0).
 */
typedef struct _APPLE_ADT_GPU_IDENTITY {
    uint32_t ChipId;
    uint32_t CompatChipId;
    uint32_t BoardId;
    uint32_t BoardIdValid;
    uint32_t DieCount;
    uint32_t SgxFound;
    uint32_t HasGfxAsc;
    uint32_t HasGfx1Asc;
    uint32_t HasDisp0;
    uint32_t HasDcp;
    uint32_t GpuClusters;
    uint32_t T6050Variant; /* 'S', 'C', 'D', or 0 */
} APPLE_ADT_GPU_IDENTITY;

static __inline int
AppleAdtGpuIdentityCallback(
    const char *const *path,
    const uint32_t *pathLen,
    uint32_t depth,
    const char *propName,
    const uint8_t *propVal,
    uint32_t propSize,
    uint32_t propRawSize,
    void *userCtx)
{
    APPLE_ADT_GPU_IDENTITY *id = (APPLE_ADT_GPU_IDENTITY *)userCtx;
    (void)propRawSize;

    if (depth == 1u) {
        if (AppleAdtStrEq(path[1], pathLen[1], "chosen")) {
            if (AppleAdtStrEq(propName, 32u, "chip-id") && propSize >= 4u) {
                uint32_t c = AppleAdtRd32(propVal);
                if (c >= 0x6000u && c <= 0xFFFFu)
                    id->ChipId = c;
            } else if (AppleAdtStrEq(propName, 32u, "board-id") && propSize >= 4u) {
                id->BoardId = AppleAdtRd32(propVal);
                id->BoardIdValid = 1u;
            }
        } else if (AppleAdtStrEq(path[1], pathLen[1], "arm-io")) {
            if (AppleAdtStrEq(propName, 32u, "compatible")) {
                id->CompatChipId = AppleAdtChipIdFromCompatible(propVal, propSize);
            } else if (AppleAdtStrEq(propName, 32u, "die-count") && propSize >= 4u) {
                id->DieCount = AppleAdtRd32(propVal);
            }
        }
        return 1;
    }

    if (depth == 2u && AppleAdtStrEq(path[1], pathLen[1], "arm-io")) {
        if (AppleAdtStrEq(path[2], pathLen[2], "sgx")) {
            id->SgxFound = 1u;
            if (AppleAdtStrEq(propName, 32u, "gpu-num-clusters") && propSize >= 4u) {
                id->GpuClusters = AppleAdtRd32(propVal);
            } else if (AppleAdtStrEq(propName, 32u, "compatible")) {
                if (AppleAdtCompatListContains(propVal, propSize, "gpu,t6050d") ||
                    AppleAdtCompatListContains(propVal, propSize, "gpu,g17d")) {
                    id->T6050Variant = (uint32_t)'D';
                } else if (AppleAdtCompatListContains(propVal, propSize, "gpu,t6050c") ||
                           AppleAdtCompatListContains(propVal, propSize, "gpu,g17c")) {
                    id->T6050Variant = (uint32_t)'C';
                } else if (AppleAdtCompatListContains(propVal, propSize, "gpu,t6050s") ||
                           AppleAdtCompatListContains(propVal, propSize, "gpu,g17s")) {
                    id->T6050Variant = (uint32_t)'S';
                }
            }
        } else if (AppleAdtStrEq(path[2], pathLen[2], "gfx-asc")) {
            id->HasGfxAsc = 1u;
        } else if (AppleAdtStrEq(path[2], pathLen[2], "gfx1-asc")) {
            id->HasGfx1Asc = 1u;
        } else if (AppleAdtStrEq(path[2], pathLen[2], "disp0")) {
            id->HasDisp0 = 1u;
        } else if (AppleAdtStrEq(path[2], pathLen[2], "dcp")) {
            id->HasDcp = 1u;
        }
    }
    return 1;
}

static __inline int
AppleAdtQueryGpuIdentity(const uint8_t *buf, uint32_t size, APPLE_ADT_GPU_IDENTITY *out)
{
    uint8_t *p;
    if (!buf || size < 64u || !out)
        return 0;
    p = (uint8_t *)out;
    for (size_t i = 0; i < sizeof(*out); ++i)
        p[i] = 0;

    (void)AppleAdtWalkProps(buf, size, AppleAdtGpuIdentityCallback, out);
    if (out->ChipId == 0u)
        out->ChipId = out->CompatChipId;
    if (out->DieCount == 0u)
        out->DieCount = 1u;
    return out->ChipId != 0u;
}

/*
 * Map live ADT GPU identity to the matching unified enum agxw_profile_id
 * (values 1..22). Returns 0 for unsupported chips or explicitly refused T6032.
 */
static __inline uint32_t
AppleAdtSelectAgxwProfileId(const APPLE_ADT_GPU_IDENTITY *id)
{
    if (!id)
        return 0u;
    switch (id->ChipId) {
    case 0x8103u: return 4u;  /* AGXW_PROFILE_J313 */
    case 0x8112u: return 7u;  /* AGXW_PROFILE_T8112 */
    case 0x6000u: return 8u;  /* AGXW_PROFILE_T6000_V27 */
    case 0x6001u: return 9u;  /* AGXW_PROFILE_T6001 */
    case 0x6002u: return 10u; /* AGXW_PROFILE_T6002 */
    case 0x6020u: return 13u; /* AGXW_PROFILE_T6020 */
    case 0x6021u: return 14u; /* AGXW_PROFILE_T6021 */
    case 0x6022u: return 15u; /* AGXW_PROFILE_T6022 */
    case 0x8122u: return 11u; /* AGXW_PROFILE_T8122 */
    case 0x6030u: return 5u;  /* AGXW_PROFILE_J514S */
    case 0x6031u: return 2u;  /* AGXW_PROFILE_J516C */
    case 0x6032u: return 0u;  /* T6032 M3 Ultra intentionally refused */
    case 0x8132u: return 12u; /* AGXW_PROFILE_T8132 */
    case 0x6040u: return 21u; /* AGXW_PROFILE_T6040 */
    case 0x6041u: return 22u; /* AGXW_PROFILE_T6041 */
    case 0x8140u: return 16u; /* AGXW_PROFILE_T8140 */
    case 0x8142u:
        if (id->BoardIdValid && id->BoardId == 0x22u)
            return 17u; /* AGXW_PROFILE_J704 (MBP 14" M5, 13-OPP) */
        return 1u;      /* AGXW_PROFILE_J813 (MBA 13"/15" M5) */
    case 0x6050u:
        if (id->T6050Variant == (uint32_t)'D' || id->DieCount >= 2u || id->GpuClusters >= 8u)
            return 20u; /* AGXW_PROFILE_T6050_D */
        if (id->T6050Variant == (uint32_t)'C' || id->GpuClusters >= 4u)
            return 19u; /* AGXW_PROFILE_T6050_C */
        return 18u;     /* AGXW_PROFILE_T6050_S */
    case 0x8152u: return 6u;  /* AGXW_PROFILE_J804 */
    default:      return 0u;
    }
}

/*
 * USB-C / USB4 topology discovered from live ADT for AppleTypeC & AppleUsb4.
 */
typedef struct _APPLE_ADT_USB_TOPOLOGY {
    uint32_t ChipId;
    uint32_t CompatChipId;
    uint32_t BoardId;
    uint32_t BoardIdValid;
    uint32_t SpmiBusMask;  /* bit 0 = nub-spmi-a0, bit 1 = nub-spmi-a1 */
    uint32_t SpmiBusCount; /* 0..2 */
    uint32_t PortMask;     /* bit p = /arm-io/atc-phy{p} present */
    uint32_t HpmValidMask; /* bit p = HpmBus[p]/HpmUsid[p] populated */
    uint8_t  HpmBus[APPLE_ADT_USB_MAX_PORTS];
    uint8_t  HpmUsid[APPLE_ADT_USB_MAX_PORTS];
    uint8_t  MagSafeValid;
    uint8_t  MagSafeHpmBus;
    uint8_t  MagSafeHpmUsid;
    uint32_t MagSafePortType;
    uint32_t DcpExtMask;   /* bit d = /arm-io/dcpext{d} present */
    uint32_t HasLioa;
    uint32_t AopGpioValid;
    uint64_t AopGpioBus;
    uint64_t AopGpioPa;
    uint64_t AopGpioSize;
    uint32_t LstxPinValidMask;
    uint32_t LstxPins[APPLE_ADT_USB_MAX_PORTS];
    uint32_t RangeCount;
    APPLE_ADT_ARMIO_RANGE Ranges[APPLE_ADT_MAX_ARMIO_RANGES];
} APPLE_ADT_USB_TOPOLOGY;

static __inline int
AppleAdtUsbTopologyCallback(
    const char *const *path,
    const uint32_t *pathLen,
    uint32_t depth,
    const char *propName,
    const uint8_t *propVal,
    uint32_t propSize,
    uint32_t propRawSize,
    void *userCtx)
{
    APPLE_ADT_USB_TOPOLOGY *t = (APPLE_ADT_USB_TOPOLOGY *)userCtx;
    uint32_t idx = 0u;
    (void)propRawSize;

    if (depth == 1u) {
        if (AppleAdtStrEq(path[1], pathLen[1], "chosen")) {
            if (AppleAdtStrEq(propName, 32u, "chip-id") && propSize >= 4u) {
                uint32_t c = AppleAdtRd32(propVal);
                if (c >= 0x6000u && c <= 0xFFFFu)
                    t->ChipId = c;
            } else if (AppleAdtStrEq(propName, 32u, "board-id") && propSize >= 4u) {
                t->BoardId = AppleAdtRd32(propVal);
                t->BoardIdValid = 1u;
            }
        } else if (AppleAdtStrEq(path[1], pathLen[1], "arm-io")) {
            if (AppleAdtStrEq(propName, 32u, "compatible")) {
                t->CompatChipId = AppleAdtChipIdFromCompatible(propVal, propSize);
            } else if (AppleAdtStrEq(propName, 32u, "ranges") && propSize >= 24u) {
                t->RangeCount = AppleAdtParseArmIoRanges(
                    propVal, propSize, t->Ranges, APPLE_ADT_MAX_ARMIO_RANGES);
            }
        }
        return 1;
    }

    if (depth < 2u || !AppleAdtStrEq(path[1], pathLen[1], "arm-io"))
        return 1;

    if (depth == 2u) {
        if (AppleAdtStrEq(path[2], pathLen[2], "nub-spmi-a0")) {
            t->SpmiBusMask |= 1u;
        } else if (AppleAdtStrEq(path[2], pathLen[2], "nub-spmi-a1")) {
            t->SpmiBusMask |= 2u;
        } else if (AppleAdtMatchIndexedNode(path[2], pathLen[2], "atc-phy",
                                            APPLE_ADT_USB_MAX_PORTS, &idx)) {
            t->PortMask |= (1u << idx);
            if (AppleAdtStrEq(propName, 32u, "tunable-lioa") && propSize > 0u)
                t->HasLioa = 1u;
        } else if (AppleAdtMatchIndexedNode(path[2], pathLen[2], "dcpext",
                                            APPLE_ADT_USB_MAX_PORTS, &idx)) {
            t->DcpExtMask |= (1u << idx);
        } else if (AppleAdtMatchIndexedNode(path[2], pathLen[2], "acio",
                                            APPLE_ADT_USB_MAX_PORTS, &idx)) {
            if (AppleAdtStrEq(propName, 32u, "gpio-lstx") && propSize >= 4u) {
                t->LstxPins[idx] = AppleAdtRd32(propVal);
                t->LstxPinValidMask |= (1u << idx);
            }
        } else if (AppleAdtStrEq(path[2], pathLen[2], "aop-gpio") ||
                   AppleAdtStrEq(path[2], pathLen[2], "aop-gpio0")) {
            if (AppleAdtStrEq(propName, 32u, "reg") && propSize >= 16u && !t->AopGpioValid) {
                t->AopGpioBus   = AppleAdtRd64(propVal + 0u);
                t->AopGpioSize  = AppleAdtRd64(propVal + 8u);
                t->AopGpioValid = (t->AopGpioSize != 0ULL) ? 1u : 0u;
            }
            for (uint32_t p = 0u; p < APPLE_ADT_USB_MAX_PORTS; ++p) {
                char fn[20] = "function-cio_lstx0";
                fn[17] = (char)('0' + p);
                if (AppleAdtStrEq(propName, 32u, fn) && propSize >= 12u &&
                    AppleAdtRd32(propVal + 4u) == 0x4750494fu &&
                    (t->LstxPinValidMask & (1u << p)) == 0u) {
                    t->LstxPins[p] = AppleAdtRd32(propVal + 8u);
                    t->LstxPinValidMask |= (1u << p);
                }
            }
        }
        return 1;
    }

    if (depth == 3u) {
        uint8_t spmiBus = 0xFFu;
        if (AppleAdtStrEq(path[2], pathLen[2], "nub-spmi-a0"))
            spmiBus = 0u;
        else if (AppleAdtStrEq(path[2], pathLen[2], "nub-spmi-a1"))
            spmiBus = 1u;

        if (spmiBus != 0xFFu &&
            AppleAdtMatchIndexedNode(path[3], pathLen[3], "hpm",
                                     APPLE_ADT_USB_MAX_PORTS, &idx) &&
            AppleAdtStrEq(propName, 32u, "reg") && propSize >= 4u) {
            uint8_t usid = (uint8_t)(AppleAdtRd32(propVal) & 0xFFu);
            if (usid != 0u && usid != 0xFFu) {
                t->HpmBus[idx] = spmiBus;
                t->HpmUsid[idx] = usid;
                t->HpmValidMask |= (1u << idx);
            }
        } else if (spmiBus != 0xFFu && AppleAdtStrEq(path[3], pathLen[3], "hpm5")) {
            if (AppleAdtStrEq(propName, 32u, "reg") && propSize >= 4u) {
                uint8_t usid = (uint8_t)(AppleAdtRd32(propVal) & 0xFFu);
                if (usid != 0u && usid != 0xFFu) {
                    t->MagSafeHpmBus = spmiBus;
                    t->MagSafeHpmUsid = usid;
                }
            } else if (AppleAdtStrEq(propName, 32u, "port-type") && propSize >= 4u) {
                t->MagSafePortType = AppleAdtRd32(propVal);
            }
        }
    }
    return 1;
}

static __inline int
AppleAdtQueryUsbTopology(const uint8_t *buf, uint32_t size, APPLE_ADT_USB_TOPOLOGY *out)
{
    uint8_t *p;
    if (!buf || size < 64u || !out)
        return 0;
    p = (uint8_t *)out;
    for (size_t i = 0; i < sizeof(*out); ++i)
        p[i] = 0;
    for (uint32_t i = 0u; i < APPLE_ADT_USB_MAX_PORTS; ++i)
        out->HpmUsid[i] = 0xFFu;
    out->MagSafeHpmUsid = 0xFFu;

    (void)AppleAdtWalkProps(buf, size, AppleAdtUsbTopologyCallback, out);
    if (out->MagSafeHpmUsid != 0xFFu && out->MagSafePortType == 0x11u)
        out->MagSafeValid = 1u;
    if (out->ChipId == 0u)
        out->ChipId = out->CompatChipId;
    if (out->SpmiBusMask & 2u)
        out->SpmiBusCount = 2u;
    else if (out->SpmiBusMask & 1u)
        out->SpmiBusCount = 1u;
    if (out->AopGpioValid) {
        out->AopGpioPa = AppleAdtTranslateArmIoAddr(
            out->Ranges, out->RangeCount, out->AopGpioBus, out->AopGpioSize);
    }
    return out->ChipId != 0u;
}

#endif /* APPLE_ADT_CORE_H_ */
