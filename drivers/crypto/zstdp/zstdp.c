// SPDX-License-Identifier: GPL-2.0+ OR BSD-3-Clause

#include <linux/crypto.h>
#include <linux/init.h>
#include <linux/jump_label.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/vmstat.h>
#include <linux/workqueue.h>

#include <crypto/algapi.h>
#include <crypto/internal/acompress.h>
#include <crypto/scatterwalk.h>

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
static atomic64_t hardware_batches;
static atomic64_t hardware_batch_pages;

module_param(dynamic_enable, bool, 0644);
MODULE_PARM_DESC(dynamic_enable, "Route zstdp-qpace writes by memory pressure");

static int backend_stats_get(char *buffer, const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE,
			 "software_writes=%lld hardware_writes=%lld hardware_fallbacks=%lld hardware_reads=%lld hardware_read_errors=%lld hardware_batches=%lld hardware_batch_pages=%lld\n",
			 atomic64_read(&software_writes),
			 atomic64_read(&hardware_writes),
			 atomic64_read(&hardware_fallbacks),
			 atomic64_read(&hardware_reads),
			 atomic64_read(&hardware_read_errors),
			 atomic64_read(&hardware_batches),
			 atomic64_read(&hardware_batch_pages));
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

static int zstdp_alloc_ctx(struct zstdp_ctx *ctx)
{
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

static int zstdp_init(struct crypto_tfm *tfm)
{
	return zstdp_alloc_ctx(crypto_tfm_ctx(tfm));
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

static int zstdp_encode(struct zstdp_ctx *ctx, const u8 *src,
			unsigned int src_len, u8 *dst, unsigned int *dst_len)
{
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

static int zstdp_decode(struct zstdp_ctx *ctx, const u8 *src,
			unsigned int src_len, u8 *dst, unsigned int *dst_len)
{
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

static int zstdp_compress(struct crypto_tfm *tfm, const u8 *src,
			  unsigned int src_len, u8 *dst, unsigned int *dst_len)
{
	return zstdp_encode(crypto_tfm_ctx(tfm), src, src_len, dst, dst_len);
}

static int zstdp_decompress(struct crypto_tfm *tfm, const u8 *src,
			    unsigned int src_len, u8 *dst, unsigned int *dst_len)
{
	return zstdp_decode(crypto_tfm_ctx(tfm), src, src_len, dst, dst_len);
}

static bool zstdp_qpace_preferred(void)
{
	return !READ_ONCE(dynamic_enable) || (current->flags & PF_KSWAPD) ||
	       zone_page_state(&NODE_DATA(0)->node_zones[ZONE_NORMAL],
			       NR_FREE_PAGES) < DREEM_NORMAL_FREE_PAGES;
}

static int zstdp_qpace_encode(struct zstdp_ctx *ctx, const u8 *src,
			      unsigned int src_len, u8 *dst, unsigned int *dst_len)
{
	unsigned int capacity;
	int ret;

	if (*dst_len < 2) {
		return -ENOSPC;
	}
	capacity = *dst_len - 1;

	ret = zstdp_encode(ctx, src, src_len, dst + 1, &capacity);
	if (!ret) {
		dst[0] = ZSTDP_ENCODING_ZSTD;
		*dst_len = capacity + 1;
		atomic64_inc(&software_writes);
	}
	return ret;
}

static int zstdp_qpace_decode(struct zstdp_ctx *ctx, const u8 *src,
			      unsigned int src_len, u8 *dst, unsigned int *dst_len)
{
	int ret;

	if (src_len < 2) {
		return -EINVAL;
	}
	switch (src[0]) {
	case ZSTDP_ENCODING_ZSTD:
		return zstdp_decode(ctx, src + 1, src_len - 1, dst, dst_len);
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

static int zstdp_qpace_compress(struct crypto_tfm *tfm, const u8 *src,
				unsigned int src_len, u8 *dst, unsigned int *dst_len)
{
	return zstdp_qpace_encode(crypto_tfm_ctx(tfm), src, src_len, dst, dst_len);
}

static int zstdp_qpace_decompress(struct crypto_tfm *tfm, const u8 *src,
				  unsigned int src_len, u8 *dst, unsigned int *dst_len)
{
	return zstdp_qpace_decode(crypto_tfm_ctx(tfm), src, src_len, dst, dst_len);
}

#define ZSTDP_ACOMP_MAX_SIZE (ZSTD_COMPRESSBOUND(PAGE_SIZE) + 1)
#define ZSTDP_ACOMP_MAX_PENDING (2 * QPACE_COMPRESS_BATCH_MAX)

enum zstdp_acomp_op {
	ZSTDP_ACOMP_COMPRESS,
	ZSTDP_ACOMP_DECOMPRESS,
	ZSTDP_ACOMP_COMPRESS_RING,
};

static struct workqueue_struct *zstdp_wq;
static LIST_HEAD(zstdp_pending);
static DEFINE_SPINLOCK(zstdp_pending_lock);
static unsigned int zstdp_nr_pending;

/* 工作线程独占软件上下文、暂存页和压缩环请求数组。 */
static struct zstdp_ctx zstdp_acomp_ctx;
static u8 zstdp_acomp_src[ZSTDP_ACOMP_MAX_SIZE];
static u8 zstdp_acomp_dst[ZSTDP_ACOMP_MAX_SIZE];
static struct qpace_compress_request zstdp_ring[QPACE_COMPRESS_BATCH_MAX];
static struct acomp_req *zstdp_ring_reqs[QPACE_COMPRESS_BATCH_MAX];
static int zstdp_ring_lengths[QPACE_COMPRESS_BATCH_MAX];

static void zstdp_acomp_complete(struct acomp_req *req, int ret)
{
	list_del_init(&req->base.list);
	acomp_request_complete(req, ret);
}

static void zstdp_acomp_dst_free(struct scatterlist *dst)
{
	kfree(dst);
}

static int zstdp_acomp_one(struct acomp_req *req, enum zstdp_acomp_op op)
{
	bool decompress = op == ZSTDP_ACOMP_DECOMPRESS;
	unsigned int len = min_t(unsigned int, req->dlen, sizeof(zstdp_acomp_dst));
	int ret;

	if (!req->dst && !len)
		len = decompress ? PAGE_SIZE : sizeof(zstdp_acomp_dst);
	scatterwalk_map_and_copy(zstdp_acomp_src, req->src, 0, req->slen, 0);
	if (decompress)
		ret = zstdp_qpace_decode(&zstdp_acomp_ctx, zstdp_acomp_src,
					 req->slen, zstdp_acomp_dst, &len);
	else
		ret = zstdp_qpace_encode(&zstdp_acomp_ctx, zstdp_acomp_src,
					 req->slen, zstdp_acomp_dst, &len);
	if (ret)
		return ret;

	if (!req->dst) {
		req->dst = kmalloc(sizeof(*req->dst) + len, GFP_NOWAIT);
		if (!req->dst)
			return -ENOMEM;
		sg_init_one(req->dst, req->dst + 1, len);
	}
	scatterwalk_map_and_copy(zstdp_acomp_dst, req->dst, 0, len, 1);
	req->dlen = len;
	return 0;
}

static void zstdp_acomp_ring(struct list_head *batch, bool *active)
{
	struct acomp_req *req;
	unsigned int count = 0;
	int ret;

	list_for_each_entry(req, batch, base.list) {
		enum zstdp_acomp_op *op = acomp_request_ctx(req);

		if (*op == ZSTDP_ACOMP_COMPRESS_RING)
			zstdp_ring_reqs[count++] = req;
	}
	if (count < 2 || !qpace_compress_batch_ready())
		return;
	if (!*active) {
		if (qpace_try_get())
			return;
		*active = true;
	}

	for (unsigned int i = 0; i < count; i++) {
		req = zstdp_ring_reqs[i];
		scatterwalk_map_and_copy(page_address(zstdp_ring[i].input_page),
					 req->src, 0, PAGE_SIZE, 0);
	}
	ret = qpace_compress_batch(zstdp_ring, count, zstdp_ring_lengths);
	if (ret) {
		/* 迟到的 DMA 由驱动回收，下批须重新获取活动引用。 */
		put_qpace();
		*active = false;
		return;
	}

	atomic64_inc(&hardware_batches);
	atomic64_add(count, &hardware_batch_pages);
	for (unsigned int i = 0; i < count; i++) {
		u8 encoding = ZSTDP_ENCODING_QPACE;
		int len = zstdp_ring_lengths[i];

		req = zstdp_ring_reqs[i];
		if (len <= 0 || len >= PAGE_SIZE - 1 || len >= req->dlen)
			continue;

		scatterwalk_map_and_copy(&encoding, req->dst, 0, 1, 1);
		scatterwalk_map_and_copy(page_address(zstdp_ring[i].output_page),
					 req->dst, 1, len, 1);
		req->dlen = len + 1;
		atomic64_inc(&hardware_writes);
		zstdp_acomp_complete(req, 0);
	}
}

static void zstdp_acomp_work(struct work_struct *work)
{
	bool active = false;

	for (;;) {
		unsigned long flags;
		LIST_HEAD(batch);

		spin_lock_irqsave(&zstdp_pending_lock, flags);
		for (unsigned int i = 0; i < QPACE_COMPRESS_BATCH_MAX && zstdp_nr_pending; i++) {
			list_move_tail(zstdp_pending.next, &batch);
			zstdp_nr_pending--;
		}
		spin_unlock_irqrestore(&zstdp_pending_lock, flags);
		if (list_empty(&batch))
			break;

		zstdp_acomp_ring(&batch, &active);
		while (!list_empty(&batch)) {
			struct acomp_req *req;
			enum zstdp_acomp_op *op;
			int ret;

			req = list_first_entry(&batch, struct acomp_req, base.list);
			op = acomp_request_ctx(req);
			if (*op == ZSTDP_ACOMP_COMPRESS_RING) {
				atomic64_inc(&hardware_fallbacks);
				ret = -EAGAIN;
			} else {
				ret = zstdp_acomp_one(req, *op);
			}
			zstdp_acomp_complete(req, ret);
		}
		cond_resched();
	}
	if (active)
		put_qpace();
}
static DECLARE_WORK(zstdp_work, zstdp_acomp_work);

static bool zstdp_acomp_queue(struct list_head *requests, unsigned int count)
{
	unsigned long flags;
	bool accepted;

	spin_lock_irqsave(&zstdp_pending_lock, flags);
	accepted = count <= ZSTDP_ACOMP_MAX_PENDING - zstdp_nr_pending;
	if (accepted) {
		list_splice_tail_init(requests, &zstdp_pending);
		zstdp_nr_pending += count;
	}
	spin_unlock_irqrestore(&zstdp_pending_lock, flags);
	if (accepted)
		queue_work(zstdp_wq, &zstdp_work);
	return accepted;
}

static bool zstdp_acomp_valid(struct acomp_req *req, unsigned int max_src)
{
	return req->src && req->slen && req->slen <= max_src &&
	       sg_nents_for_len(req->src, req->slen) > 0 &&
	       (!req->dst || (req->dlen && sg_nents_for_len(req->dst, req->dlen) > 0));
}

static int zstdp_acomp_submit(struct acomp_req *req, enum zstdp_acomp_op op,
			      unsigned int max_src)
{
	enum zstdp_acomp_op *operation = acomp_request_ctx(req);
	LIST_HEAD(requests);

	if (!zstdp_acomp_valid(req, max_src))
		return -EINVAL;
	*operation = op;
	list_add(&req->base.list, &requests);
	if (zstdp_acomp_queue(&requests, 1))
		return -EINPROGRESS;

	list_del_init(&req->base.list);
	return -EAGAIN;
}

static int zstdp_acomp_compress(struct acomp_req *req)
{
	return zstdp_acomp_submit(req, ZSTDP_ACOMP_COMPRESS, PAGE_SIZE);
}

static int zstdp_acomp_decompress(struct acomp_req *req)
{
	return zstdp_acomp_submit(req, ZSTDP_ACOMP_DECOMPRESS, ZSTDP_ACOMP_MAX_SIZE);
}

static void zstdp_acomp_compress_batch(struct list_head *requests)
{
	bool preferred = zstdp_qpace_preferred() && qpace_compress_batch_ready();
	struct acomp_req *req, *next;
	unsigned int count = 0;

	list_for_each_entry_safe(req, next, requests, base.list) {
		enum zstdp_acomp_op *op = acomp_request_ctx(req);

		if (preferred && req->slen == SZ_4K && req->dst &&
		    zstdp_acomp_valid(req, PAGE_SIZE)) {
			*op = ZSTDP_ACOMP_COMPRESS_RING;
			count++;
		} else {
			/* 回收线程沿用同步 zstdp 路径处理软件偏好。 */
			zstdp_acomp_complete(req, -EAGAIN);
		}
	}
	if (count > 1 && zstdp_acomp_queue(requests, count))
		return;
	list_for_each_entry_safe(req, next, requests, base.list)
		zstdp_acomp_complete(req, -EAGAIN);
}

static struct acomp_alg zstdp_qpace_acomp = {
	.compress = zstdp_acomp_compress,
	.decompress = zstdp_acomp_decompress,
	.dst_free = zstdp_acomp_dst_free,
	.reqsize = sizeof(enum zstdp_acomp_op),
	.base = {
		.cra_name = "zstdp-qpace",
		.cra_driver_name = "zstdp-qpace-async",
		.cra_priority = 100,
		.cra_flags = CRYPTO_ALG_ASYNC,
		.cra_module = THIS_MODULE,
	},
	.compress_batch = zstdp_acomp_compress_batch,
};

static void zstdp_acomp_cleanup(void)
{
	if (zstdp_wq)
		destroy_workqueue(zstdp_wq);
	for (unsigned int i = 0; i < ARRAY_SIZE(zstdp_ring); i++) {
		if (zstdp_ring[i].input_page)
			put_page(zstdp_ring[i].input_page);
		if (zstdp_ring[i].output_page)
			put_page(zstdp_ring[i].output_page);
	}
	zstdp_free_ctx(&zstdp_acomp_ctx);
}

static int zstdp_acomp_init(void)
{
	int ret;

	ret = zstdp_alloc_ctx(&zstdp_acomp_ctx);
	if (ret)
		return ret;
	ret = -ENOMEM;
	zstdp_wq = alloc_workqueue("zstdp-qpace", WQ_MEM_RECLAIM, 1);
	if (!zstdp_wq)
		goto err;
	for (unsigned int i = 0; i < ARRAY_SIZE(zstdp_ring); i++) {
		zstdp_ring[i].input_page = alloc_page(GFP_KERNEL);
		zstdp_ring[i].output_page = alloc_page(GFP_KERNEL);
		if (!zstdp_ring[i].input_page || !zstdp_ring[i].output_page)
			goto err;
	}
	ret = crypto_register_acomp(&zstdp_qpace_acomp);
	if (!ret)
		return 0;
err:
	zstdp_acomp_cleanup();
	return ret;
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
	.cra_driver_name = "zstdp-qpace-sync",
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

static bool zstdp_acomp_registered;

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
		return ret;
	}
	if (IS_ENABLED(CONFIG_MEMCOMP) && IS_ENABLED(CONFIG_ARM64_4K_PAGES)) {
		ret = zstdp_acomp_init();
		if (ret)
			pr_warn("zstdp-qpace: async setup failed: %d\n", ret);
		else
			zstdp_acomp_registered = true;
	}
	return 0;
}
module_init(zstdp_mod_init);

static void __exit zstdp_mod_exit(void)
{
	if (zstdp_acomp_registered) {
		crypto_unregister_acomp(&zstdp_qpace_acomp);
		zstdp_acomp_cleanup();
	}
	crypto_unregister_alg(&zstdp_qpace_alg);
	crypto_unregister_alg(&zstdp_alg);
}
module_exit(zstdp_mod_exit);

MODULE_LICENSE("Dual BSD/GPL");
MODULE_DESCRIPTION("Zstandard 1.6 page compression preset");
MODULE_ALIAS_CRYPTO("zstdp");
MODULE_ALIAS_CRYPTO("zstdp-qpace");
