// SPDX-License-Identifier: GPL-2.0+ OR BSD-3-Clause

#include <linux/crypto.h>
#include <linux/init.h>
#include <linux/jump_label.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/vmalloc.h>
#include <linux/vmstat.h>

#include <crypto/algapi.h>

#include "../../soc/qcom/qpace/qpace.h"

#define ZSTD_STATIC_LINKING_ONLY
#include "zstd/zstd.h"

#define DREEM_NORMAL_FREE_PAGES 20480

enum zstdp_encoding {
	ZSTDP_ENCODING_ZSTD,
	ZSTDP_ENCODING_QPACE,
};

static bool dynamic_enable = true;
static atomic64_t software_writes;
static atomic64_t hardware_writes;
static atomic64_t hardware_fallbacks;
static atomic64_t hardware_reads;
static atomic64_t hardware_read_errors;

module_param(dynamic_enable, bool, 0644);
MODULE_PARM_DESC(dynamic_enable, "Route zstdp-qpace writes by memory pressure");

static int backend_stats_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE,
			 "software_writes=%lld hardware_writes=%lld hardware_fallbacks=%lld hardware_reads=%lld hardware_read_errors=%lld\n",
			 atomic64_read(&software_writes),
			 atomic64_read(&hardware_writes),
			 atomic64_read(&hardware_fallbacks),
			 atomic64_read(&hardware_reads),
			 atomic64_read(&hardware_read_errors));
}

static const struct kernel_param_ops backend_stats_ops = {
	.get = backend_stats_get,
};

module_param_cb(backend_stats, &backend_stats_ops, NULL, 0444);
MODULE_PARM_DESC(backend_stats, "Compression and decompression counts for zstdp-qpace");

struct zstdp_ctx {
	ZSTD_CCtx *cctx;
	ZSTD_DCtx *dctx;
	void *cwksp;
	void *dwksp;
};

static size_t zstdp_cctx_workspace_size(void)
{
	const size_t page_size = ZSTD_estimateCCtxSize(-1);
	const size_t generic_size = ZSTD_estimateCCtxSize(1);

	if (ZSTD_isError(page_size) || ZSTD_isError(generic_size))
		return 0;

	return max(page_size, generic_size);
}

static void zstdp_free_ctx(struct zstdp_ctx *ctx)
{
	vfree(ctx->cwksp);
	ctx->cwksp = NULL;
	ctx->cctx = NULL;
	vfree(ctx->dwksp);
	ctx->dwksp = NULL;
	ctx->dctx = NULL;
}

static int zstdp_init(struct crypto_tfm *tfm)
{
	struct zstdp_ctx *ctx = crypto_tfm_ctx(tfm);
	const size_t cctx_size = zstdp_cctx_workspace_size();
	const size_t dctx_size = ZSTD_estimateDCtxSize();
	int ret;

	if (!cctx_size || ZSTD_isError(dctx_size))
		return -EINVAL;

	ctx->cwksp = vzalloc(cctx_size);
	if (!ctx->cwksp)
		return -ENOMEM;

	ctx->cctx = ZSTD_initStaticCCtx(ctx->cwksp, cctx_size);
	if (!ctx->cctx) {
		ret = -EINVAL;
		goto err_free;
	}

	ctx->dwksp = vzalloc(dctx_size);
	if (!ctx->dwksp) {
		ret = -ENOMEM;
		goto err_free;
	}

	ctx->dctx = ZSTD_initStaticDCtx(ctx->dwksp, dctx_size);
	if (!ctx->dctx) {
		ret = -EINVAL;
		goto err_free;
	}

	return 0;

err_free:
	zstdp_free_ctx(ctx);
	return ret;
}

static void zstdp_exit(struct crypto_tfm *tfm)
{
	struct zstdp_ctx *ctx = crypto_tfm_ctx(tfm);

	zstdp_free_ctx(ctx);
}

static int zstdp_set_compression_params(struct zstdp_ctx *ctx,
					unsigned int src_len)
{
	bool page = src_len == SZ_4K;
	size_t ret;

	ret = ZSTD_CCtx_reset(ctx->cctx, ZSTD_reset_session_and_parameters);
	if (ZSTD_isError(ret)) {
		return -EINVAL;
	}

	ret = ZSTD_CCtx_setParameter(ctx->cctx, ZSTD_c_compressionLevel, page ? -1 : 1);
	if (ZSTD_isError(ret)) {
		return -EINVAL;
	}

	if (page) {
		ret = ZSTD_CCtx_setParameter(ctx->cctx, ZSTD_c_literalCompressionMode,
					     ZSTD_ps_disable);
		if (ZSTD_isError(ret)) {
			return -EINVAL;
		}
	}
	return 0;
}

static int zstdp_compress(struct crypto_tfm *tfm, const u8 *src,
			  unsigned int src_len, u8 *dst,
			  unsigned int *dst_len)
{
	struct zstdp_ctx *ctx = crypto_tfm_ctx(tfm);
	size_t out_len;
	int ret;

	ret = zstdp_set_compression_params(ctx, src_len);
	if (ret)
		return ret;

	out_len = ZSTD_compress2(ctx->cctx, dst, *dst_len, src, src_len);
	if (ZSTD_isError(out_len))
		return -EINVAL;

	*dst_len = out_len;
	return 0;
}

static int zstdp_decompress(struct crypto_tfm *tfm, const u8 *src,
			    unsigned int src_len, u8 *dst,
			    unsigned int *dst_len)
{
	struct zstdp_ctx *ctx = crypto_tfm_ctx(tfm);
	size_t out_len;
	size_t ret;

	ret = ZSTD_DCtx_reset(ctx->dctx, ZSTD_reset_session_and_parameters);
	if (ZSTD_isError(ret))
		return -EINVAL;

	out_len = ZSTD_decompressDCtx(ctx->dctx, dst, *dst_len, src, src_len);
	if (ZSTD_isError(out_len))
		return -EINVAL;

	*dst_len = out_len;
	return 0;
}

static bool zstdp_qpace_preferred(void)
{
	return !READ_ONCE(dynamic_enable) || (current->flags & PF_KSWAPD) ||
	       zone_page_state(&NODE_DATA(0)->node_zones[ZONE_NORMAL],
			       NR_FREE_PAGES) < DREEM_NORMAL_FREE_PAGES;
}

static int zstdp_qpace_compress(struct crypto_tfm *tfm, const u8 *src,
				unsigned int src_len, u8 *dst,
				unsigned int *dst_len)
{
	unsigned int capacity;
	int ret;

	if (*dst_len < 2) {
		return -ENOSPC;
	}
	capacity = *dst_len - 1;

	if (src_len == PAGE_SIZE && src_len == SZ_4K && zstdp_qpace_preferred()) {
		ret = qpace_compress_page(src, dst + 1, min(capacity, SZ_4K - 2U));
		if (ret > 0) {
			dst[0] = ZSTDP_ENCODING_QPACE;
			*dst_len = ret + 1;
			atomic64_inc(&hardware_writes);
			return 0;
		}
		atomic64_inc(&hardware_fallbacks);
	}

	ret = zstdp_compress(tfm, src, src_len, dst + 1, &capacity);
	if (!ret) {
		dst[0] = ZSTDP_ENCODING_ZSTD;
		*dst_len = capacity + 1;
		atomic64_inc(&software_writes);
	}
	return ret;
}

static int zstdp_qpace_decompress(struct crypto_tfm *tfm, const u8 *src,
				  unsigned int src_len, u8 *dst,
				  unsigned int *dst_len)
{
	int ret;

	if (src_len < 2) {
		return -EINVAL;
	}
	switch (src[0]) {
	case ZSTDP_ENCODING_ZSTD:
		return zstdp_decompress(tfm, src + 1, src_len - 1, dst, dst_len);
	case ZSTDP_ENCODING_QPACE:
		if (!IS_ENABLED(CONFIG_ARM64_4K_PAGES) ||
		    src_len >= PAGE_SIZE || *dst_len < PAGE_SIZE) {
			return -EINVAL;
		}
		ret = qpace_decompress_page(src + 1, src_len - 1, dst);
		if (ret) {
			atomic64_inc(&hardware_read_errors);
			return ret;
		}
		*dst_len = PAGE_SIZE;
		atomic64_inc(&hardware_reads);
		return 0;
	default:
		return -EINVAL;
	}
}

static struct crypto_alg zstdp_alg = {
	.cra_name = "zstdp",
	.cra_driver_name = "zstdp-generic",
	.cra_flags = CRYPTO_ALG_TYPE_COMPRESS,
	.cra_priority = 100,
	.cra_ctxsize = sizeof(struct zstdp_ctx),
	.cra_module = THIS_MODULE,
	.cra_init = zstdp_init,
	.cra_exit = zstdp_exit,
	.cra_u = {
		.compress = {
			.coa_compress = zstdp_compress,
			.coa_decompress = zstdp_decompress,
		},
	},
};

static struct crypto_alg zstdp_qpace_alg = {
	.cra_name = "zstdp-qpace",
	.cra_driver_name = "zstdp-qpace",
	.cra_flags = CRYPTO_ALG_TYPE_COMPRESS,
	.cra_priority = 100,
	.cra_ctxsize = sizeof(struct zstdp_ctx),
	.cra_module = THIS_MODULE,
	.cra_init = zstdp_init,
	.cra_exit = zstdp_exit,
	.cra_u = {
		.compress = {
			.coa_compress = zstdp_qpace_compress,
			.coa_decompress = zstdp_qpace_decompress,
		},
	},
};

static int __init zstdp_mod_init(void)
{
	int ret;

	ret = crypto_register_alg(&zstdp_alg);
	if (ret) {
		return ret;
	}
	ret = crypto_register_alg(&zstdp_qpace_alg);
	if (ret) {
		crypto_unregister_alg(&zstdp_alg);
	}
	return ret;
}
module_init(zstdp_mod_init);

static void __exit zstdp_mod_exit(void)
{
	crypto_unregister_alg(&zstdp_qpace_alg);
	crypto_unregister_alg(&zstdp_alg);
}
module_exit(zstdp_mod_exit);

MODULE_LICENSE("Dual BSD/GPL");
MODULE_DESCRIPTION("Zstandard 1.6 page compression preset");
MODULE_ALIAS_CRYPTO("zstdp");
MODULE_ALIAS_CRYPTO("zstdp-qpace");
