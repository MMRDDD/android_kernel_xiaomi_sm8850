/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/mm.h>

struct qpace_transfer_descriptor {
	uint64_t dst_addr;
	uint64_t src_addr;
	uint64_t size:20;

	uint64_t ed_reserved:44;

	uint32_t crc;
	uint32_t crc_enable:1;
	uint32_t crc_mode:1;
	uint32_t crc_keep:1;

	uint32_t pcm:1;

	uint32_t operation:3;

	uint32_t unused_1:1;

	uint32_t page_count:6;

	uint32_t sctx:2;
	uint32_t dctx:2;

	uint32_t beosc:1;
	uint32_t bei:1;

	uint32_t rf:1;
	uint32_t wa:1;

	uint32_t event_ring_id:4;

	uint32_t unused_2:4;

	uint32_t pcd:1;

	uint32_t noop:1;
};

#define CYCLE_BIT_MASK BIT(30)
#define QPACE_COMP_TOO_BIG 0x2
struct qpace_event_descriptor {
	uint64_t td_addr;
	uint64_t out_addr;
	union {
		uint64_t flags;

		struct {
			uint64_t size:20;
			uint64_t completion_code:4;
			uint64_t tr_ring_id:4;
			uint64_t unused:2;
			uint64_t cycle_bit:1;
			uint64_t replication_found:1;
			uint64_t rep_word:32;
		};
	};

	uint32_t crc;

	uint32_t reserved;
};

/* 仅将线性映射内的完整普通页交给硬件，并保留页引用直到完成。 */
static inline bool qpace_direct_input(struct page *page)
{
	return !PageSlab(page) && !PageReserved(page) && !is_zone_device_page(page) &&
	       page_to_phys(page) <= GENMASK_ULL(35, 0) - (PAGE_SIZE - 1);
}

struct qpace_compress_request {
	struct page *input_page;
	struct page *output_page;
};

enum ring_vals {
	COMPRESS_RING,
	COPY_RING,
	NUM_RINGS,
};

#define RING_SIZE_ORDER 0
#define DESCRIPTOR_SIZE 32
#define DESCRIPTORS_PER_RING ((PAGE_SIZE << RING_SIZE_ORDER) / DESCRIPTOR_SIZE)
#define QPACE_COMPRESS_BATCH_MAX (DESCRIPTORS_PER_RING - 1)

/* 单个工作线程串行追加和回收，中断只唤醒该线程。 */
struct qpace_stream {
	struct workqueue_struct *wq;
	struct work_struct *work;
	int lengths[DESCRIPTORS_PER_RING];
};

typedef void (*process_ed_fn)(struct qpace_event_descriptor *ed, int ed_index);

DECLARE_STATIC_KEY_FALSE(qpace_drv_probed);

#if IS_ENABLED(CONFIG_QTI_PAGE_COMPRESSION_ENGINE)

/*
 * qpace_urgent_compress() - compress a page
 * @input_addr: Input address of the page to be compressed
 * @output_addr: Address to output the compressed page to
 *
 * Compress a page of PAGE_SIZE bytes and output it to @output_addr.
 *
 * Returns the size of the compressed page in bytes if successful and returns
 * -EINVAL if compression failed.
 */
int qpace_urgent_compress(phys_addr_t input_addr,
			  phys_addr_t output_addr);


/*
 * qpace_urgent_decompress() - decompress a page that was compressed by QPaCE
 * @input_addr: Input address of the compressed page
 * @output_addr: Address to output the decompressed page to
 * @input_size: size of the compressed input-page
 *
 * Decompressed a compressed page previously compressed by QPaCE. The output is
 * expected to be PAGE_SIZE bytes.
 *
 * Returns the size of the decompressed page in bytes if successful (though the
 * caller should know its page sized), and returns -EINVAL if decompression
 * failed.
 */
int qpace_urgent_decompress(phys_addr_t input_addr,
			    phys_addr_t output_addr,
			    size_t input_size);

/* 同步压缩整页，返回有效字节数或负错误码。 */
int qpace_compress_page(const void *src, void *dst, unsigned int capacity);

/* 追加成功后返回首个硬件槽号。完成长度按槽号写入 stream。 */
int qpace_append(struct qpace_stream *stream,
		 const struct qpace_compress_request *requests, unsigned int count);

/* 回收事件，停滞时再通知一次，超时后隔离未完成页。 */
int qpace_poll(struct qpace_stream *stream);

/* Decompress through driver-owned aligned pages so timeout cannot DMA to caller memory. */
int qpace_decompress_page(const void *src, unsigned int len, void *dst);

/*
 * qpace_queue_copy() - queue a copy operation
 * @tr_num: The transfer ring to queue the request to
 * @src_addr: Input address of the object to copy
 * @dst_addr: Address to copy the object to
 * @copy_size: Number of bytes to copy
 *
 * Queue a copy request to a chosen transfer ring
 */
int qpace_queue_copy(int tr_num, phys_addr_t src_addr,
		      phys_addr_t dst_addr, size_t copy_size);

/*
 * qpace_queue_compress() - queue a compression operation
 * @tr_num: The transfer ring to queue the request to
 * @src_addr: Input address of the object to copy
 * @dst_addr: Address to copy the object to
 *
 * Queue a compression request to a chosen transfer ring
 */
int qpace_queue_compress(int tr_num, phys_addr_t src_addr,
			  phys_addr_t dst_addr);

/*
 * 获取输入和输出页的引用，将整批请求写入传输环。
 * 成功时返回首个描述符索引，失败时保留调用前的队列状态。
 */
int qpace_queue_compress_batch(int tr_num,
			       const struct qpace_compress_request *requests,
			       unsigned int count);

bool qpace_compress_batch_ready(void);

/*
 * qpace_check_compress_err() - check a compression result
 * @ed: The event descriptor of the compression request
 *
 * Return: true if there is error, false otherwise.
 */
bool qpace_check_compress_err(struct qpace_event_descriptor *ed);
/*
 * qpace_trigger_tr() - Have QPaCE process outstanding TD in the transfer ring
 * @tr_num: Transfer ring to have qpace take submissions from for processing
 *
 * Have QPaCE process outstanding transfer descriptors / TDs in the transfer ring,
 * i.e. QPaCE will process the requests submitted from the qpace_queue_* operations.
 * This boils down to updating a HW register that points to the end of the valid
 * in the ring buffer.
 *
 * Return: positive for the requests number that submitted to HW, 0 if the ring had
 * no items to submit.
 */
size_t qpace_trigger_tr(int tr_num);

/*
 * qpace_wait_for_tr_consumption() - Wait for event completion interrupt for @tr_num
 * @tr_num: Transfer ring to have qpace take submissions from for processing
 * @nr_trigger: requests triggered in one batch
 * @no_sleep: If true, poll on the relevant completion event, go to sleep otherwise.
 *
 * Wait for there to be a completion event for the event ring corresponding to the
 * transfer ring @tr_num. Can be sleeping or non-sleeping based on @no_sleep.
 */
int qpace_wait_for_tr_consumption(int tr_num, size_t nr_trigger, bool no_sleep);

/*
 * qpace_consume_er() - process completed event descriptors in the event ring @er_num
 * @er_num: Event ring for which we want process completed event descriptors
 * @success_handler: Callback for processing a successful event
 * @fail_handler: Callback for processing a failed event
 * @consume: If true, consume the event descriptors, otherwise just iterate over them.
 *
 * Process the completed events in the event ring corresponding to @er_num
 *
 * Return: the number of consumed entries in the ring correspond to @er_num
 */
int qpace_consume_er(int er_num,
		     process_ed_fn success_handler,
		     process_ed_fn fail_handler, bool consume);

/*
 *  is_qpace_enabled() - return true if qpace is enabled
 */
bool is_qpace_dev_available(void);

/*
 * get_qpace() - grab an additional reference to QPaCE
 *
 * Grabs an additional reference to QPaCE to stop it from entering
 * power collapse, even if all of its rings are emptied. This can be used
 * to prevent uncessarily re-initialization of QPaCE rings, and to avoid
 * the overhead of turning on the clocks again.
 */
void get_qpace(void);

int qpace_try_get(void);

/*
 * put_qpace() - Drop the reference obtained by get_qpace().
 */
void put_qpace(void);

bool qpace_write_ready(void);

void qpace_drain_late(int tr_num);

#else /* CONFIG_QTI_PAGE_COMPRESSION_ENGINE */


static inline bool is_qpace_dev_available(void)
{
	return false;
}

static inline int qpace_urgent_compress(phys_addr_t input_addr,
					phys_addr_t output_addr)
{
	return -EINVAL;
}

static inline int qpace_urgent_decompress(phys_addr_t input_addr,
					  phys_addr_t output_addr,
					  size_t input_size)
{
	return -EINVAL;
}

static inline int qpace_compress_page(const void *src, void *dst, unsigned int capacity)
{
	return -ENODEV;
}

static inline int qpace_append(struct qpace_stream *stream,
			       const struct qpace_compress_request *requests, unsigned int count)
{
	return -ENODEV;
}

static inline int qpace_poll(struct qpace_stream *stream)
{
	return -ENODEV;
}

static inline int qpace_decompress_page(const void *src, unsigned int len,
					void *dst)
{
	return -ENODEV;
}

static inline int qpace_queue_copy(int tr_num, phys_addr_t src_addr,
				    phys_addr_t dst_addr, size_t copy_size)
{
	return -EINVAL;
}

static inline int qpace_queue_compress(int tr_num, phys_addr_t src_addr,
					phys_addr_t dst_addr)
{
	return -EINVAL;
}

static inline int qpace_queue_compress_batch(int tr_num,
					     const struct qpace_compress_request *requests,
					     unsigned int count)
{
	return -ENODEV;
}

static inline bool qpace_compress_batch_ready(void)
{
	return false;
}

static inline bool qpace_check_compress_err(struct qpace_event_descriptor *ed)
{
	return false;
}

static inline size_t qpace_trigger_tr(int tr_num)
{
	return 0;
}

static inline int qpace_wait_for_tr_consumption(int tr_num, size_t nr_trigger,
					       bool no_sleep)
{
	return -ENODEV;
}

static inline int qpace_consume_er(int er_num,
				   process_ed_fn success_handler,
				   process_ed_fn fail_handler, bool consume)
{
	return 0;
}

static inline void get_qpace(void)
{

}

static inline int qpace_try_get(void)
{
	return -ENODEV;
}

static inline void put_qpace(void)
{

}

static inline bool qpace_write_ready(void)
{
	return false;
}

static inline void qpace_drain_late(int tr_num)
{
}

#endif
