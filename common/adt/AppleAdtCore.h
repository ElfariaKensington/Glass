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

static __inline int
AppleAdtBufContainsStr(const uint8_t *buf, size_t len, const char *needle)
{
    size_t nlen = 0;
    while (needle[nlen] != '\0')
        nlen++;
    if (nlen == 0u || len < nlen)
        return 0;
    for (size_t i = 0; i + nlen <= len; ++i) {
        size_t j = 0;
        for (; j < nlen; ++j) {
            if (buf[i + j] != (uint8_t)needle[j])
                break;
        }
        if (j == nlen)
            return 1;
    }
    return 0;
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
    case 0x6050u:
        return APPLE_ADT_MAP_BYTES_LARGE;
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

typedef struct _APPLE_ADT_GENERIC_WALK_CTX {
    const uint8_t *Base;
    uint32_t Size;
    APPLE_ADT_PROP_CALLBACK Callback;
    void *UserCtx;
    const char *Path[APPLE_ADT_MAX_DEPTH];
    uint32_t PathLen[APPLE_ADT_MAX_DEPTH];
    int Stopped;
} APPLE_ADT_GENERIC_WALK_CTX;

static int
AppleAdtWalkNodeGeneric(APPLE_ADT_GENERIC_WALK_CTX *ctx, uint32_t *pos, uint32_t depth)
{
    if (ctx->Stopped)
        return 1;
    if (depth >= APPLE_ADT_MAX_DEPTH || *pos + 8u > ctx->Size)
        return 0;

    uint32_t nProps = AppleAdtRd32(ctx->Base + *pos);
    uint32_t nChildren = AppleAdtRd32(ctx->Base + *pos + 4u);
    *pos += 8u;

    if (nProps > 512u || nChildren > 512u)
        return 0;

    uint32_t propsStart = *pos;
    const char *nodeName = "";
    uint32_t nodeNameLen = 0u;
    uint32_t cursor = propsStart;

    for (uint32_t i = 0; i < nProps; ++i) {
        if (cursor + 36u > ctx->Size)
            return 0;
        const char *pName = (const char *)(ctx->Base + cursor);
        uint32_t pSize = AppleAdtRd32(ctx->Base + cursor + 32u) & 0x7fffffffu;
        uint32_t pAligned = (pSize + 3u) & ~3u;
        if (pSize > ctx->Size || cursor + 36u + pAligned > ctx->Size)
            return 0;
        if (AppleAdtStrEq(pName, 32u, "name")) {
            nodeName = (const char *)(ctx->Base + cursor + 36u);
            nodeNameLen = pSize;
        }
        cursor += 36u + pAligned;
    }

    if (depth == 0u && !AppleAdtStrEq(nodeName, nodeNameLen, "device-tree"))
        return 0;

    ctx->Path[depth] = nodeName;
    ctx->PathLen[depth] = nodeNameLen;

    uint32_t c2 = propsStart;
    for (uint32_t i = 0; i < nProps; ++i) {
        const char *pName = (const char *)(ctx->Base + c2);
        uint32_t rawSize = AppleAdtRd32(ctx->Base + c2 + 32u);
        uint32_t pSize = rawSize & 0x7fffffffu;
        uint32_t pAligned = (pSize + 3u) & ~3u;
        const uint8_t *val = ctx->Base + c2 + 36u;

        if (!ctx->Callback(ctx->Path, ctx->PathLen, depth, pName, val, pSize, rawSize, ctx->UserCtx)) {
            ctx->Stopped = 1;
            return 1;
        }
        c2 += 36u + pAligned;
    }

    *pos = cursor;
    for (uint32_t i = 0; i < nChildren; ++i) {
        if (!AppleAdtWalkNodeGeneric(ctx, pos, depth + 1u))
            return 0;
        if (ctx->Stopped)
            return 1;
    }
    return 1;
}

static __inline int
AppleAdtWalkProps(const uint8_t *buf, uint32_t size, APPLE_ADT_PROP_CALLBACK cb, void *userCtx)
{
    APPLE_ADT_GENERIC_WALK_CTX ctx;
    uint32_t pos = 0u;
    if (!buf || size < 8u || !cb)
        return 0;
    ctx.Base = buf;
    ctx.Size = size;
    ctx.Callback = cb;
    ctx.UserCtx = userCtx;
    ctx.Stopped = 0;
    return AppleAdtWalkNodeGeneric(&ctx, &pos, 0u);
}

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
    uint32_t *outChipId = (uint32_t *)userCtx;
    (void)propRawSize;

    if (depth == 1u && AppleAdtStrEq(path[1], pathLen[1], "chosen") &&
        AppleAdtStrEq(propName, 32u, "chip-id") && propSize >= 4u) {
        uint32_t id = AppleAdtRd32(propVal);
        if (id >= 0x6000u && id <= 0xFFFFu) {
            *outChipId = id;
            return 0; /* stop walking immediately */
        }
    }
    return 1;
}

/*
 * Detect the Apple Silicon SoC chip ID from the live ADT (/chosen/chip-id
 * first via bounded structural walk, then /arm-io compatible string fallback).
 * Returns 0 when the buffer is not a valid ADT or does not match a known SoC.
 */
static __inline uint32_t
AppleAdtDetectChipId(const uint8_t *buf, uint32_t size)
{
    static const struct {
        const char *Compat;
        uint32_t ChipId;
    } kArmIoChips[] = {
        { "arm-io,t8152", 0x8152u },
        { "arm-io,t8142", 0x8142u },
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

    if (!buf || size < 64u)
        return 0u;

    uint32_t nProps = AppleAdtRd32(buf + 0u);
    uint32_t nChildren = AppleAdtRd32(buf + 4u);
    if (nProps == 0u || nProps >= 128u || nChildren == 0u || nChildren >= 128u)
        return 0u;

    uint32_t chosenChipId = 0u;
    (void)AppleAdtWalkProps(buf, size, AppleAdtChipIdCallback, &chosenChipId);
    if (chosenChipId != 0u)
        return chosenChipId;

    for (size_t i = 0; i < sizeof(kArmIoChips) / sizeof(kArmIoChips[0]); ++i) {
        if (AppleAdtBufContainsStr(buf, size, kArmIoChips[i].Compat))
            return kArmIoChips[i].ChipId;
    }
    return 0u;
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

#endif /* APPLE_ADT_CORE_H_ */
