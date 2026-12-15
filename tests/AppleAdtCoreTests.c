/* SPDX-License-Identifier: MIT */
/* Host row: cc -std=c11 -Wall -Wextra -Werror tests/AppleAdtCoreTests.c */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../common/adt/AppleAdtCore.h"

struct tree {
    uint8_t bytes[512];
    uint32_t length;
};

static void u32(struct tree *tree, uint32_t value)
{
    for (unsigned int i = 0; i < 4; ++i)
        tree->bytes[tree->length++] = (uint8_t)(value >> (i * 8));
}

static void node(struct tree *tree, uint32_t properties, uint32_t children)
{
    u32(tree, properties);
    u32(tree, children);
}

static void prop(struct tree *tree, const char *name, const void *data, uint32_t size)
{
    memcpy(tree->bytes + tree->length, name, strlen(name));
    tree->length += 32;
    u32(tree, size);
    memcpy(tree->bytes + tree->length, data, size);
    tree->length += (size + 3u) & ~3u;
}

static void chosen_node(struct tree *tree, uint32_t chosen)
{
    uint8_t chip[4] = {(uint8_t)chosen, (uint8_t)(chosen >> 8)};
    node(tree, 2, 0);
    prop(tree, "name", "chosen", sizeof("chosen"));
    prop(tree, "chip-id", chip, sizeof(chip));
}

static uint32_t detect(const char *arm_name, const char *property, const char *compat,
                       uint32_t compat_size, uint32_t chosen, int chosen_first,
                       int prefix)
{
    struct tree tree = {0};
    node(&tree, 1, chosen || prefix ? 2 : 1);
    prop(&tree, "name", "device-tree", sizeof("device-tree"));
    if (chosen && chosen_first)
        chosen_node(&tree, chosen);
    node(&tree, 2, 0);
    prop(&tree, "name", arm_name, (uint32_t)strlen(arm_name) + 1u);
    prop(&tree, property, compat, compat_size);
    const uint32_t prefix_length = tree.length;
    if ((chosen && !chosen_first) || prefix)
        chosen_node(&tree, chosen);
    return AppleAdtDetectChipId(tree.bytes, prefix ? prefix_length : tree.length);
}

int main(void)
{
    static const char list[] = "other\0arm-io,t8112";
    static const char both[] = "arm-io,t8112\0arm-io,t8142";
    static const char longer[] = "arm-io,t8112-extra";
    static const char unknown[] = "arm-io,unknown";
    assert(detect("arm-io", "compatible", list, sizeof(list), 0, 0, 0) == 0x8112);
    assert(detect("arm-io", "compatible", both, sizeof(both), 0, 0, 0) == 0x8142);
    assert(detect("arm-io", "compatible", list, sizeof(list), 0x8103, 1, 0) == 0x8103);
    assert(detect("arm-io", "compatible", list, sizeof(list), 0x8103, 0, 0) == 0x8103);
    assert(detect("arm-io", "compatible", list, sizeof(list), 1, 0, 0) == 0x8112);
    assert(detect("arm-io", "compatible", unknown, sizeof(unknown), 0, 0, 0) == 0);
    assert(detect("arm-io", "compatible", list, sizeof(list), 0, 0, 1) == 0x8112);
    assert(detect("arm-io", "compatible", longer, sizeof(longer), 0, 0, 0) == 0);
    assert(detect("arm-io", "name-extra", list, sizeof(list), 0, 0, 0) == 0);
    assert(detect("other", "compatible", list, sizeof(list), 0, 0, 0) == 0);
    puts("ADT chip detection: 10/10 cases passed");
}
