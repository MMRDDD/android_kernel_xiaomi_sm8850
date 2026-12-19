// SPDX-License-Identifier: GPL-2.0+ OR BSD-3-Clause

#include <linux/crypto.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/scatterlist.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include <crypto/algapi.h>
#include <crypto/internal/acompress.h>
#include <crypto/scatterwalk.h>

#include "../../soc/qcom/qpace/qpace.h"

#define ZSTD_STATIC_LINKING_ONLY
#include "zstd/zstd.h"
#include "zstd/zstd_errors.h"

enum zstdp_encoding {
	ZSTDP_ENCODING_ZSTD,
	ZSTDP_ENCODING_QPACE,
};

static atomic64_t urgent_writes;
static atomic64_t ring_writes;
static atomic64_t direct_inputs;
static atomic64_t direct_outputs;
static atomic64_t bounce_inputs;
static atomic64_t ring_rejected;
static atomic64_t ring_timeouts;
static atomic64_t queue_full;
static atomic64_t no_slot;
static atomic64_t unavailable;
static atomic64_t too_large;
static atomic64_t hw_errors;
static atomic64_t urgent_timeouts;
static atomic64_t software_writes;
static atomic64_t hardware_writes;
static atomic64_t hardware_fallbacks;
static atomic64_t hardware_reads;
static atomic64_t hardware_read_errors;
static atomic64_t hardware_batches;
static atomic64_t hardware_batch_pages;

static int backend_stats_get(char *buffer, const struct kernel_param *kp)
{
	static const struct {
		const char *name;
		atomic64_t *value;
	} stats[] = {
#define QPACE_STAT(counter) { #counter, &counter }
		QPACE_STAT(software_writes),
		QPACE_STAT(hardware_writes),
		QPACE_STAT(hardware_fallbacks),
		QPACE_STAT(hardware_reads),
		QPACE_STAT(hardware_read_errors),
		QPACE_STAT(hardware_batches),
		QPACE_STAT(hardware_batch_pages),
		QPACE_STAT(ring_writes),
		QPACE_STAT(urgent_writes),
		QPACE_STAT(direct_inputs),
		QPACE_STAT(direct_outputs),
		QPACE_STAT(bounce_inputs),
		QPACE_STAT(ring_rejected),
		QPACE_STAT(ring_timeouts),
		QPACE_STAT(queue_full),
		QPACE_STAT(no_slot),
		QPACE_STAT(unavailable),
		QPACE_STAT(too_large),
		QPACE_STAT(hw_errors),
		QPACE_STAT(urgent_timeouts),
#undef QPACE_STAT
	};
	int len = 0;

	for (unsigned int i = 0; i < ARRAY_SIZE(stats); i++) {
		len += scnprintf(buffer + len, PAGE_SIZE - len, "%s=%lld%c",
				 stats[i].name, atomic64_read(stats[i].value),
				 i + 1 == ARRAY_SIZE(stats) ? '\n' : ' ');
	}
	return len;
}

static const struct kernel_param_ops backend_stats_ops = {
	.get = backend_stats_get,
};

module_param_cb(backend_stats, &backend_stats_ops, NULL, 0444);
MODULE_PARM_DESC(backend_stats, "Compression and decompression counts for qpace-lzq");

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
	if (ZSTD_isError(out_len)) {
		return out_len == (size_t)-ZSTD_error_dstSize_tooSmall ? -ENOSPC : -EINVAL;
	}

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

static int zstdp_fallback(struct zstdp_ctx *ctx, const u8 *src, unsigned int src_len,
			  u8 *dst, unsigned int *dst_len, int error)
{
	unsigned int capacity;
	int ret;

	if (*dst_len < 2) {
		return -ENOSPC;
	}
	atomic64_inc(&hardware_fallbacks);
	switch (error) {
	case -EAGAIN:
		atomic64_inc(&no_slot);
		break;
	case -EBUSY:
	case -ENODEV:
	case -EOPNOTSUPP:
		atomic64_inc(&unavailable);
		break;
	case -ENOSPC:
		atomic64_inc(&too_large);
		break;
	case -ETIMEDOUT:
		atomic64_inc(&urgent_timeouts);
		break;
	default:
		atomic64_inc(&hw_errors);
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

static int zstdp_qpace_encode(struct zstdp_ctx *ctx, const u8 *src,
			      unsigned int src_len, u8 *dst, unsigned int *dst_len)
{
	int len = -EOPNOTSUPP;

	if (*dst_len < 2) {
		return -ENOSPC;
	}
	if (IS_ENABLED(CONFIG_ARM64_4K_PAGES) && src_len == PAGE_SIZE) {
		len = qpace_compress_page(src, dst + 1,
					  min_t(unsigned int, *dst_len - 1, PAGE_SIZE - 2));
		if (len > 0) {
			dst[0] = ZSTDP_ENCODING_QPACE;
			*dst_len = len + 1;
			atomic64_inc(&urgent_writes);
			atomic64_inc(&hardware_writes);
			return 0;
		}
	}
	return zstdp_fallback(ctx, src, src_len, dst, dst_len, len);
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
#define ZSTDP_RING_SLOTS 32
#define ZSTDP_ACOMP_MAX_PENDING (2 * QPACE_COMPRESS_BATCH_MAX)
#define ZSTDP_PRIORITY_BURST 8

enum zstdp_acomp_op {
	ZSTDP_ACOMP_COMPRESS,
	ZSTDP_ACOMP_DECOMPRESS,
};

static LIST_HEAD(zstdp_pending);
static LIST_HEAD(zstdp_priority);
static DEFINE_SPINLOCK(zstdp_pending_lock);
static unsigned int zstdp_nr_pending;
static unsigned int zstdp_priority_run;

/* 同一工作项串行访问软件上下文和槽。中断及看门狗只负责唤醒。 */
static struct zstdp_ctx zstdp_acomp_ctx;
static u8 zstdp_acomp_src[ZSTDP_ACOMP_MAX_SIZE];
static u8 zstdp_acomp_dst[ZSTDP_ACOMP_MAX_SIZE];
static struct qpace_stream stream;
static unsigned int outstanding;

struct zstdp_slot {
	struct page *input;
	struct page *output;
	struct acomp_req *req;
	unsigned int index;
};

static struct zstdp_slot slots[ZSTDP_RING_SLOTS];
static struct qpace_compress_request transfers[ZSTDP_RING_SLOTS];
static struct zstdp_slot *prepared[ZSTDP_RING_SLOTS];

static void zstdp_acomp_complete(struct acomp_req *req, int ret)
{
	list_del_init(&req->base.list);
	acomp_request_complete(req, ret);
}

static void zstdp_acomp_dst_free(struct scatterlist *dst)
{
	if (dst && !sg_is_last(dst)) {
		put_page(sg_page(sg_next(dst)));
	}
	kfree(dst);
}

static int zstdp_acomp_one(struct acomp_req *req, int error)
{
	enum zstdp_acomp_op *op = acomp_request_ctx(req);
	bool decompress = *op == ZSTDP_ACOMP_DECOMPRESS;
	unsigned int len = min_t(unsigned int, req->dlen, sizeof(zstdp_acomp_dst));
	int ret;

	if (!req->dst && !len) {
		len = decompress ? PAGE_SIZE : sizeof(zstdp_acomp_dst);
	}
	scatterwalk_map_and_copy(zstdp_acomp_src, req->src, 0, req->slen, 0);
	if (decompress) {
		ret = zstdp_qpace_decode(&zstdp_acomp_ctx, zstdp_acomp_src,
					  req->slen, zstdp_acomp_dst, &len);
	} else if (error) {
		/* 环已执行过的请求只允许再尝试一次软件压缩。 */
		ret = zstdp_fallback(&zstdp_acomp_ctx, zstdp_acomp_src, req->slen,
				      zstdp_acomp_dst, &len, error);
	} else {
		ret = zstdp_qpace_encode(&zstdp_acomp_ctx, zstdp_acomp_src,
					  req->slen, zstdp_acomp_dst, &len);
	}
	if (ret) {
		return ret;
	}

	if (!req->dst) {
		req->dst = kmalloc(sizeof(*req->dst) + len, GFP_NOWAIT);
		if (!req->dst) {
			return -ENOMEM;
		}
		sg_init_one(req->dst, req->dst + 1, len);
	}
	scatterwalk_map_and_copy(zstdp_acomp_dst, req->dst, 0, len, 1);
	req->dlen = len;
	return 0;
}

static int zstdp_ring_result(struct zstdp_slot *slot, int len)
{
	struct acomp_req *req = slot->req;
	u8 encoding = ZSTDP_ENCODING_QPACE;

	if (len <= 0 || len >= (int)PAGE_SIZE - 1 || (req->dlen && len >= req->dlen)) {
		return zstdp_acomp_one(req, len < 0 ? len : -ENOSPC);
	}
	if (!req->dst) {
		struct page *replacement = alloc_page(GFP_NOWAIT);
		struct scatterlist *dst;

		/* 分开存放前缀和载荷，直接把硬件输出页交给调用者。 */
		dst = kmalloc(2 * sizeof(*dst) + 1, GFP_NOWAIT);
		if (!replacement || !dst) {
			if (replacement) {
				put_page(replacement);
			}
			kfree(dst);
			return -ENOMEM;
		}
		sg_init_table(dst, 2);
		*(u8 *)(dst + 2) = encoding;
		sg_set_buf(dst, dst + 2, 1);
		sg_set_page(dst + 1, slot->output, len, 0);
		slot->output = replacement;
		req->dst = dst;
		atomic64_inc(&direct_outputs);
	} else {
		/* 隔离超时后仍可能写入的 DMA。 */
		scatterwalk_map_and_copy(&encoding, req->dst, 0, 1, 1);
		scatterwalk_map_and_copy(page_address(slot->output), req->dst, 1, len, 1);
	}
	req->dlen = len + 1;
	atomic64_inc(&ring_writes);
	atomic64_inc(&hardware_writes);
	return 0;
}

static void zstdp_reap(void)
{
	int done = qpace_poll(&stream);

	if (!done) {
		return;
	}
	if (done == -ETIMEDOUT) {
		atomic64_inc(&ring_timeouts);
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(slots); i++) {
		struct zstdp_slot *slot = &slots[i];
		struct acomp_req *req = slot->req;
		int len;

		if (!req) {
			continue;
		}
		len = done < 0 ? -EIO : stream.lengths[slot->index];
		if (!len) {
			continue;
		}
		stream.lengths[slot->index] = 0;
		zstdp_acomp_complete(req, zstdp_ring_result(slot, len));
		slot->req = NULL;
		outstanding--;
	}
}

static void zstdp_watchdog(struct work_struct *work)
{
	queue_work(stream.wq, stream.work);
}
static DECLARE_DELAYED_WORK(watchdog, zstdp_watchdog);

static void zstdp_take_batch(struct list_head *batch, unsigned int limit)
{
	unsigned long flags;

	spin_lock_irqsave(&zstdp_pending_lock, flags);
	while (limit-- && zstdp_nr_pending) {
		if (!list_empty(&zstdp_priority) &&
		    (list_empty(&zstdp_pending) || zstdp_priority_run < ZSTDP_PRIORITY_BURST)) {
			list_move_tail(zstdp_priority.next, batch);
			if (zstdp_priority_run < ZSTDP_PRIORITY_BURST) {
				zstdp_priority_run++;
			}
		} else {
			list_move_tail(zstdp_pending.next, batch);
			zstdp_priority_run = 0;
		}
		zstdp_nr_pending--;
	}
	spin_unlock_irqrestore(&zstdp_pending_lock, flags);
}

static void zstdp_submit_batch(struct list_head *batch)
{
	struct acomp_req *req, *next;
	unsigned int count = 0, free_slot = 0;
	int first;

	list_for_each_entry_safe(req, next, batch, base.list) {
		enum zstdp_acomp_op *op = acomp_request_ctx(req);
		struct zstdp_slot *slot;
		struct page *page;

		if (*op == ZSTDP_ACOMP_DECOMPRESS || req->slen != PAGE_SIZE ||
		    !qpace_compress_batch_ready()) {
			zstdp_acomp_complete(req, zstdp_acomp_one(req, 0));
			continue;
		}
		while (slots[free_slot].req) {
			free_slot++;
		}
		slot = &slots[free_slot++];
		page = sg_page(req->src);
		if (!req->src->offset && req->src->length >= PAGE_SIZE &&
		    qpace_direct_input(page)) {
			transfers[count].input_page = page;
			atomic64_inc(&direct_inputs);
		} else {
			scatterwalk_map_and_copy(page_address(slot->input), req->src,
						 0, PAGE_SIZE, 0);
			transfers[count].input_page = slot->input;
			atomic64_inc(&bounce_inputs);
		}
		transfers[count].output_page = slot->output;
		prepared[count++] = slot;
		slot->req = req;
		list_del_init(&req->base.list);
	}
	if (!count) {
		return;
	}
	first = qpace_append(&stream, transfers, count);
	if (first < 0) {
		atomic64_add(count, &ring_rejected);
		for (unsigned int i = 0; i < count; i++) {
			req = prepared[i]->req;
			prepared[i]->req = NULL;
			zstdp_acomp_complete(req, zstdp_acomp_one(req, 0));
		}
		return;
	}
	for (unsigned int i = 0; i < count; i++) {
		prepared[i]->index = (first + i) % DESCRIPTORS_PER_RING;
	}
	outstanding += count;
	atomic64_inc(&hardware_batches);
	atomic64_add(count, &hardware_batch_pages);
}

static void zstdp_acomp_work(struct work_struct *work)
{
	for (;;) {
		LIST_HEAD(batch);

		if (outstanding) {
			zstdp_reap();
		}
		zstdp_take_batch(&batch, ARRAY_SIZE(slots) - outstanding);
		if (list_empty(&batch)) {
			break;
		}
		zstdp_submit_batch(&batch);
		cond_resched();
	}
	if (outstanding) {
		queue_delayed_work(stream.wq, &watchdog, msecs_to_jiffies(100));
	} else {
		cancel_delayed_work(&watchdog);
	}
}
static DECLARE_WORK(zstdp_work, zstdp_acomp_work);

static bool zstdp_acomp_queue(struct list_head *requests, unsigned int count)
{
	struct list_head *queue = current->flags & PF_KSWAPD ? &zstdp_pending : &zstdp_priority;
	unsigned long flags;
	bool accepted;

	spin_lock_irqsave(&zstdp_pending_lock, flags);
	accepted = count <= ZSTDP_ACOMP_MAX_PENDING - zstdp_nr_pending;
	if (accepted) {
		list_splice_tail_init(requests, queue);
		zstdp_nr_pending += count;
	}
	spin_unlock_irqrestore(&zstdp_pending_lock, flags);
	if (accepted) {
		queue_work(stream.wq, stream.work);
	} else {
		atomic64_add(count, &queue_full);
	}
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

	if (!zstdp_acomp_valid(req, max_src)) {
		return -EINVAL;
	}
	*operation = op;
	list_add(&req->base.list, &requests);
	if (zstdp_acomp_queue(&requests, 1)) {
		return -EINPROGRESS;
	}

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
	struct acomp_req *req, *next;
	unsigned int count = 0;

	list_for_each_entry_safe(req, next, requests, base.list) {
		enum zstdp_acomp_op *op = acomp_request_ctx(req);

		if (zstdp_acomp_valid(req, PAGE_SIZE)) {
			*op = ZSTDP_ACOMP_COMPRESS;
			count++;
		} else {
			zstdp_acomp_complete(req, -EINVAL);
		}
	}
	if (count && zstdp_acomp_queue(requests, count)) {
		return;
	}
	list_for_each_entry_safe(req, next, requests, base.list) {
		zstdp_acomp_complete(req, -EAGAIN);
	}
}

static struct acomp_alg zstdp_qpace_acomp = {
	.compress = zstdp_acomp_compress,
	.decompress = zstdp_acomp_decompress,
	.dst_free = zstdp_acomp_dst_free,
	.reqsize = sizeof(enum zstdp_acomp_op),
	.base = {
		.cra_name = "qpace-lzq",
		.cra_driver_name = "qpace-v1-ring",
		.cra_priority = 300,
		.cra_flags = CRYPTO_ALG_ASYNC,
		.cra_module = THIS_MODULE,
	},
	.compress_batch = zstdp_acomp_compress_batch,
};

static void zstdp_acomp_cleanup(void)
{
	if (stream.wq) {
		cancel_delayed_work_sync(&watchdog);
		destroy_workqueue(stream.wq);
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(slots); i++) {
		if (slots[i].input) {
			put_page(slots[i].input);
		}
		if (slots[i].output) {
			put_page(slots[i].output);
		}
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
	stream.work = &zstdp_work;
	stream.wq = alloc_workqueue("qpace-lzq", WQ_MEM_RECLAIM, 1);
	if (!stream.wq) {
		goto err;
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(slots); i++) {
		slots[i].input = alloc_page(GFP_KERNEL);
		slots[i].output = alloc_page(GFP_KERNEL);
		if (!slots[i].input || !slots[i].output) {
			goto err;
		}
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
	.cra_name = "qpace-lzq",
	.cra_driver_name = "qpace-v1",
	.cra_flags = CRYPTO_ALG_TYPE_COMPRESS,
	.cra_priority = 300,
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
	if (IS_ENABLED(CONFIG_MEMCOMP) && IS_ENABLED(CONFIG_ARM64_4K_PAGES) &&
	    qpace_compress_batch_ready()) {
		ret = zstdp_acomp_init();
		if (ret) {
			pr_warn("qpace-lzq: async setup failed: %d\n", ret);
		} else {
			zstdp_acomp_registered = true;
		}
	}
	ret = crypto_register_alg(&zstdp_qpace_alg);
	if (ret) {
		if (zstdp_acomp_registered) {
			crypto_unregister_acomp(&zstdp_qpace_acomp);
			zstdp_acomp_cleanup();
		}
		crypto_unregister_alg(&zstdp_alg);
		return ret;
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
MODULE_DESCRIPTION("QPaCE LZQ page compression with Zstandard 1.6 fallback");
MODULE_ALIAS_CRYPTO("zstdp");
MODULE_ALIAS_CRYPTO("qpace-lzq");
