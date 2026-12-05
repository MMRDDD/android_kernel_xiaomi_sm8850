// SPDX-License-Identifier: GPL-2.0+ OR BSD-3-Clause

#include <linux/crypto.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/sizes.h>
#include <linux/module.h>
#include <linux/vmalloc.h>

#include <crypto/algapi.h>

#define ZSTD_STATIC_LINKING_ONLY
#include "zstd/zstd.h"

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

static int __init zstdp_mod_init(void)
{
	return crypto_register_alg(&zstdp_alg);
}
module_init(zstdp_mod_init);

static void __exit zstdp_mod_exit(void)
{
	crypto_unregister_alg(&zstdp_alg);
}
module_exit(zstdp_mod_exit);

MODULE_LICENSE("Dual BSD/GPL");
MODULE_DESCRIPTION("Zstandard 1.6 page compression preset");
MODULE_ALIAS_CRYPTO("zstdp");
