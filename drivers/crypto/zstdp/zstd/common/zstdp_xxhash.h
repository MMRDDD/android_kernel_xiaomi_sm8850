/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
#ifndef ZSTDP_XXHASH_H
#define ZSTDP_XXHASH_H

#include <linux/xxhash.h>

/* 私有符号让模块独立于 GKI 的 xxHash 导出清单。 */
#define xxh64 zstdp_xxh64
#define xxh64_reset zstdp_xxh64_reset
#define xxh64_update zstdp_xxh64_update
#define xxh64_digest zstdp_xxh64_digest

uint64_t xxh64(const void *input, size_t len, uint64_t seed);
void xxh64_reset(struct xxh64_state *state, uint64_t seed);
int xxh64_update(struct xxh64_state *state, const void *input, size_t len);
uint64_t xxh64_digest(const struct xxh64_state *state);

#endif
