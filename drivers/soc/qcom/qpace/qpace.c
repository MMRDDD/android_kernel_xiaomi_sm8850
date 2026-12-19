// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of_platform.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/mm.h>
#include <linux/delay.h>
#include <linux/atomic.h>
#include <linux/pm_qos.h>
#include <linux/cpu.h>
#include <linux/interconnect.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/iopoll.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/highmem.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#include <dt-bindings/interconnect/qcom,icc.h>

#include "qpace-constants.h"
#include "qpace-reg-accessors.h"
#include "qpace.h"

#define CREATE_TRACE_POINTS
#include <trace/events/qpace.h>

#define QPACE_REG_PAGE_SIZE (1 << 12)
#define QPACE_URGENT_TIMEOUT_US (100 * USEC_PER_MSEC)

/*
 * General config, statistic and debug registers for QPaCE
 */
static void __iomem *qpace_gen_regs;
#define QPACE_READ_GEN_REG(offset) readl(qpace_gen_regs + offset)
#define QPACE_WRITE_GEN_REG(offset, val) writel(val, qpace_gen_regs + offset)

/*
 * Register interface for controlling behavior of QPaCE's decomp, comp and copy
 * cores
 */
static void __iomem *qpace_gen_core_regs;
#define QPACE_READ_GEN_CORE_REG(offset) readl(qpace_gen_core_regs + offset)
#define QPACE_WRITE_GEN_CORE_REG(offset, val) writel(val, qpace_gen_core_regs + offset)

static void __iomem *qpace_comp_core_regs;
#define QPACE_READ_COMP_CORE_REG(offset) readl(qpace_comp_core_regs + offset)
#define QPACE_WRITE_COMP_CORE_REG(offset, val) writel(val, qpace_comp_core_regs + offset)

static void __iomem *qpace_decomp_core_regs;
static void __iomem *qpace_copy_core_regs;

/*
 * Register interface for submitting requests to QPaCE and for getting the
 * output of the commands
 */
static void __iomem *qpace_urg_regs;
#define QPACE_READ_URG_CMD_REG(idx, offset)				\
({									\
	readl(qpace_urg_regs + (idx * QPACE_REG_PAGE_SIZE) + offset);	\
})									\

#define QPACE_WRITE_URG_CMD_REG(idx, offset, val)				\
{										\
	writel(val, qpace_urg_regs + (idx * QPACE_REG_PAGE_SIZE) + offset);	\
}										\

#define QPACE_WRITE_URG_CMD_CTX_REG(offset, urg_reg_num, ctx_num, val)		\
{										\
	writel(val, qpace_urg_regs + (urg_reg_num * QPACE_REG_PAGE_SIZE) +	\
	       offset + (ctx_num * URG_CMD_CONTEXT_SPACING));			\
}										\

static void __iomem *qpace_tr_regs;
#define QPACE_READ_TR_REG(idx, offset) readl(qpace_tr_regs + (idx * QPACE_REG_PAGE_SIZE) + offset)

#define QPACE_WRITE_TR_REG(idx, offset, val)					\
{										\
	writel(val, qpace_tr_regs + (idx * QPACE_REG_PAGE_SIZE) + offset);	\
}										\

static void __iomem *qpace_er_regs;
#define QPACE_READ_ER_REG(idx, offset) readl(qpace_er_regs + (idx * QPACE_REG_PAGE_SIZE) + offset)

#define QPACE_WRITE_ER_REG(idx, offset, val)					\
{										\
	writel(val, qpace_er_regs + (idx * QPACE_REG_PAGE_SIZE) + offset);	\
}										\

static void __iomem *qpace_gen_cmd_regs;
#define QPACE_READ_GEN_CMD_REG(offset) readl(qpace_gen_cmd_regs + offset)
#define QPACE_WRITE_GEN_CMD_REG(offset, val) writel(val, qpace_gen_cmd_regs + offset)

static bool qpace_suspended;
static bool qpace_resume_failed;
static struct icc_path *qpace_interconnect;
static struct device *qpace_dev;
static DEFINE_SPINLOCK(qpace_state_lock);
static unsigned int active_urgent;
static unsigned int active_rings;
static bool qpace_write_faulted;
static bool qpace_page_compression_ready;
static bool qpace_ring_compression_ready;
static bool qpace_ring_faulted[NUM_RINGS];

#define QPACE_QOS_IDLE_JIFFIES 5
#define QPACE_QOS_CPU_LATENCY_US 300
#define QPACE_ICC_BW_IDLE 1
#define QPACE_ICC_BW_ACTIVE 10000000

struct qpace_vote {
	struct device *cpu;
	struct dev_pm_qos_request request;
	struct delayed_work work;
	unsigned long expires;
	bool pending;
	bool active;
};

static struct qpace_vote *qpace_cpu_votes;
static struct qpace_vote qpace_bw_vote;

/* 连续请求只延长有效期，避免每页都调用可睡眠的带宽和延迟接口。 */
static void qpace_update_vote(struct work_struct *work)
{
	struct qpace_vote *vote = container_of(to_delayed_work(work), struct qpace_vote, work);
	unsigned long flags, now;
	bool active;
	int ret;

	spin_lock_irqsave(&qpace_state_lock, flags);
	now = jiffies;
	active = qpace_cpu_votes && !qpace_suspended && time_before(now, vote->expires);
	if (active) {
		queue_delayed_work(system_highpri_wq, &vote->work, vote->expires - now);
	} else {
		vote->pending = false;
	}
	spin_unlock_irqrestore(&qpace_state_lock, flags);

	if (active == vote->active) {
		return;
	}
	if (vote->cpu) {
		ret = dev_pm_qos_update_request(&vote->request, active ?
				QPACE_QOS_CPU_LATENCY_US : PM_QOS_RESUME_LATENCY_DEFAULT_VALUE);
	} else {
		ret = icc_set_bw(qpace_interconnect, 0, active ?
				 QPACE_ICC_BW_ACTIVE : QPACE_ICC_BW_IDLE);
	}
	if (ret < 0) {
		dev_warn_ratelimited(vote->cpu ?: qpace_dev,
				     "Failed to update QPaCE QoS: %d\n", ret);
	} else {
		vote->active = active;
	}
}

static void qpace_extend_vote(struct qpace_vote *vote)
{
	lockdep_assert_held(&qpace_state_lock);
	vote->expires = jiffies + QPACE_QOS_IDLE_JIFFIES;
	if (!vote->pending) {
		vote->pending = true;
		queue_delayed_work(system_highpri_wq, &vote->work, 0);
	}
}

static void qpace_note_activity(void)
{
	unsigned long flags;

	spin_lock_irqsave(&qpace_state_lock, flags);
	if (qpace_cpu_votes && !qpace_suspended) {
		struct qpace_vote *vote = &qpace_cpu_votes[smp_processor_id()];

		if (vote->cpu) {
			qpace_extend_vote(vote);
		}
		qpace_extend_vote(&qpace_bw_vote);
	}
	spin_unlock_irqrestore(&qpace_state_lock, flags);
}

static int qpace_dynamic_qos_init(void)
{
	struct qpace_vote *votes;
	int cpu, ret;

	votes = kcalloc(nr_cpu_ids, sizeof(*votes), GFP_KERNEL);
	if (!votes) {
		return -ENOMEM;
	}
	INIT_DELAYED_WORK(&qpace_bw_vote.work, qpace_update_vote);
	for_each_possible_cpu(cpu) {
		struct device *dev = get_cpu_device(cpu);

		if (!dev) {
			continue;
		}
		INIT_DELAYED_WORK(&votes[cpu].work, qpace_update_vote);
		ret = dev_pm_qos_add_request(dev, &votes[cpu].request, DEV_PM_QOS_RESUME_LATENCY,
					     PM_QOS_RESUME_LATENCY_DEFAULT_VALUE);
		if (ret < 0) {
			dev_warn(dev, "Failed to add QPaCE latency request: %d\n", ret);
			continue;
		}
		votes[cpu].cpu = dev;
	}
	qpace_cpu_votes = votes;
	return 0;
}

static void qpace_dynamic_qos_clear(struct device *dev, bool remove_requests)
{
	struct qpace_vote *votes = qpace_cpu_votes;
	unsigned long flags;
	int cpu, ret;

	if (remove_requests) {
		spin_lock_irqsave(&qpace_state_lock, flags);
		qpace_cpu_votes = NULL;
		spin_unlock_irqrestore(&qpace_state_lock, flags);
	}
	cancel_delayed_work_sync(&qpace_bw_vote.work);
	qpace_bw_vote.pending = false;
	qpace_bw_vote.active = false;
	for_each_possible_cpu(cpu) {
		struct qpace_vote *vote = &votes[cpu];

		if (!vote->cpu) {
			continue;
		}
		cancel_delayed_work_sync(&vote->work);
		vote->pending = false;
		vote->active = false;
		if (remove_requests) {
			ret = dev_pm_qos_remove_request(&vote->request);
		} else {
			ret = dev_pm_qos_update_request(&vote->request,
						       PM_QOS_RESUME_LATENCY_DEFAULT_VALUE);
		}
		if (ret < 0) {
			dev_warn(vote->cpu, "Failed to release QPaCE latency request: %d\n", ret);
		}
	}
	if (remove_requests) {
		kfree(votes);
	} else {
		ret = icc_set_bw(qpace_interconnect, 0, QPACE_ICC_BW_IDLE);
		if (ret) {
			dev_warn(dev, "Failed to reset QPaCE bandwidth: %d\n", ret);
		}
	}
}

DEFINE_STATIC_KEY_FALSE(qpace_drv_probed);
EXPORT_SYMBOL_GPL(qpace_drv_probed);

struct qpace_urgent_context {
	struct page *direct_input;
	struct page *input_page;
	struct page *output_page;
	bool busy;
	bool poisoned;
};

static DEFINE_RAW_SPINLOCK(qpace_urgent_lock);
static struct qpace_urgent_context
	qpace_urgent_contexts[NUM_TRS_ERS_URG_CMD_REGS];

static void qpace_reap_urgent(struct work_struct *work);
static DECLARE_DELAYED_WORK(qpace_urgent_reaper, qpace_reap_urgent);

struct qpace_late_reaper {
	struct delayed_work work;
	int ring_num;
	bool draining;
};

static struct qpace_late_reaper qpace_late_reapers[NUM_RINGS];

static void qpace_free_urgent_pages(void *unused)
{
	for (int i = 0; i < ARRAY_SIZE(qpace_urgent_contexts); i++) {
		struct qpace_urgent_context *context = &qpace_urgent_contexts[i];

		if (context->input_page) {
			__free_page(context->input_page);
		}
		if (context->output_page) {
			__free_page(context->output_page);
		}
		memset(context, 0, sizeof(*context));
	}
}

static int qpace_alloc_urgent_pages(struct device *dev)
{
	int ret = devm_add_action_or_reset(dev, qpace_free_urgent_pages, NULL);

	if (ret) {
		return ret;
	}
	for (int i = 0; i < ARRAY_SIZE(qpace_urgent_contexts); i++) {
		struct qpace_urgent_context *context = &qpace_urgent_contexts[i];

		context->input_page = alloc_page(GFP_KERNEL | __GFP_ZERO);
		context->output_page = alloc_page(GFP_KERNEL);
		if (!context->input_page || !context->output_page) {
			return -ENOMEM;
		}
	}
	return 0;
}

/*
 * =============================================================================
 * Urgent init code
 * =============================================================================
 */

/* Urgent command registers */
enum urg_reg_cxts {
	URG_COMP_CNTXT,
	URG_DECOMP_CNTXT,
	URG_COPY_CNTXT
};

static inline void program_urg_comp_context(int urg_reg_num)
{
	u32 urg_cmd_settings = 0;

	/* Set the limit of the compression output size */
	urg_cmd_settings = FIELD_PREP(URG_CMD_0_CFG_CNTXT_SIZE_SIZE, PAGE_SIZE - 1);
	QPACE_WRITE_URG_CMD_CTX_REG(QPACE_URG_CMD_0_CFG_CNTXT_SIZE_n_OFFSET,
				    urg_reg_num, URG_COMP_CNTXT,
				    urg_cmd_settings);

	urg_cmd_settings = FIELD_PREP(URG_CMD_0_CFG_CNTXT_MISC_OPER, COMP);

	/* Indicate that the compression imput size is an order 0 page */
	urg_cmd_settings |= FIELD_PREP(URG_CMD_0_CFG_CNTXT_MISC_PAGE_CNT, 0);

	/* Program part of the SMMU input and output SIDs */
	urg_cmd_settings |= FIELD_PREP(URG_CMD_0_CFG_CNTXT_MISC_SCTX,
				       DEFAULT_SMMU_CONTEXT);
	urg_cmd_settings |= FIELD_PREP(URG_CMD_0_CFG_CNTXT_MISC_DCTX,
				       DEFAULT_SMMU_CONTEXT);

	/* Cache accesses in the system cache during compression */
	urg_cmd_settings |= FIELD_PREP(URG_CMD_0_CFG_CNTXT_MISC_WA, 1);

	QPACE_WRITE_URG_CMD_CTX_REG(QPACE_URG_CMD_0_CFG_CNTXT_MISC_n_OFFSET,
				    urg_reg_num, URG_COMP_CNTXT,
				    urg_cmd_settings);
}

static inline void program_urg_decomp_context(int urg_reg_num)
{
	u32 urg_cmd_settings = 0;

	/* The input size will be programmed by a requestor */
	urg_cmd_settings = FIELD_PREP(URG_CMD_0_CFG_CNTXT_SIZE_SIZE, 0);
	QPACE_WRITE_URG_CMD_CTX_REG(QPACE_URG_CMD_0_CFG_CNTXT_SIZE_n_OFFSET,
				    urg_reg_num, URG_DECOMP_CNTXT,
				    urg_cmd_settings);

	urg_cmd_settings = FIELD_PREP(URG_CMD_0_CFG_CNTXT_MISC_OPER, DECOMP);

	/* Program part of the SMMU input and output SIDs */
	urg_cmd_settings |= FIELD_PREP(URG_CMD_0_CFG_CNTXT_MISC_SCTX,
				       DEFAULT_SMMU_CONTEXT);
	urg_cmd_settings |= FIELD_PREP(URG_CMD_0_CFG_CNTXT_MISC_DCTX,
				       DEFAULT_SMMU_CONTEXT);

	/* Cache accesses in the system cache during decompression */
	urg_cmd_settings |= FIELD_PREP(URG_CMD_0_CFG_CNTXT_MISC_WA, 1);

	QPACE_WRITE_URG_CMD_CTX_REG(QPACE_URG_CMD_0_CFG_CNTXT_MISC_n_OFFSET,
				    urg_reg_num, URG_DECOMP_CNTXT,
				    urg_cmd_settings);
}

static void program_urg_command_contexts(void)
{
	int urg_reg_num;

	/* Configure the needed contexts for each of the urgent command registers */
	for (urg_reg_num = 0; urg_reg_num < NUM_TRS_ERS_URG_CMD_REGS; urg_reg_num++) {
		program_urg_comp_context(urg_reg_num);
		program_urg_decomp_context(urg_reg_num);
	}
}

/*
 * =============================================================================
 * Urgent operation code
 * =============================================================================
 */

static inline int qpace_urgent_command_trigger(phys_addr_t input_addr,
					       phys_addr_t output_addr,
					       int urg_reg_num,
					       enum urg_reg_cxts command,
					       u32 *stat_reg)
{
	void *td_dst_src_reg = qpace_urg_regs + (urg_reg_num * QPACE_REG_PAGE_SIZE) +
			       QPACE_URG_CMD_0_TD_DST_ADDR_L_CFG_CNTXT_OFFSET;
	u64 urg_addr_field_lower, urg_addr_field_upper;
	unsigned long ret;

	urg_addr_field_lower = FIELD_PREP(URG_CMD_0_TD_DST_ADDR_L__CMD_CFG_CNTXT,
					command);
	urg_addr_field_lower |= GENMASK(63, 8) & output_addr;

	urg_addr_field_upper = input_addr;

	/* Ensure that preceding stores that QPaCE will depend on are done executing */
	dma_wmb();

	asm volatile(
	"stp %0, %1, [%2]\n"
	: : "r" (urg_addr_field_lower), "r" (urg_addr_field_upper), "r" (td_dst_src_reg)
	: "memory");

	ret = read_poll_timeout_atomic(QPACE_READ_URG_CMD_REG, *stat_reg,
		FIELD_GET(URG_CMD_0_ED_STAT_COMP_CODE, *stat_reg) != OP_URG_ONGOING, 1,
			QPACE_URGENT_TIMEOUT_US, false, urg_reg_num,
			QPACE_URG_CMD_0_ED_STAT_OFFSET);
	return ret ? -ETIMEDOUT : 0;
}

static void qpace_urgent_put(void)
{
	unsigned long flags;

	spin_lock_irqsave(&qpace_state_lock, flags);
	if (!--active_urgent && !active_rings) {
		pm_relax(qpace_dev);
	}
	spin_unlock_irqrestore(&qpace_state_lock, flags);
}

static void qpace_reap_urgent(struct work_struct *work)
{
	unsigned long flags;
	struct page *inputs[ARRAY_SIZE(qpace_urgent_contexts)];
	unsigned int reaped = 0;
	bool pending = false;

	raw_spin_lock_irqsave(&qpace_urgent_lock, flags);
	for (int i = 0; i < ARRAY_SIZE(qpace_urgent_contexts); i++) {
		struct qpace_urgent_context *context = &qpace_urgent_contexts[i];
		u32 status;

		if (!context->poisoned) {
			continue;
		}
		status = QPACE_READ_URG_CMD_REG(i, QPACE_URG_CMD_0_ED_STAT_OFFSET);
		if (FIELD_GET(URG_CMD_0_ED_STAT_COMP_CODE, status) == OP_URG_ONGOING) {
			pending = true;
			continue;
		}
		/* 终止状态确认硬件已经结束访问，命令槽可重新用于解压。 */
		inputs[reaped++] = context->direct_input;
		context->direct_input = NULL;
		context->poisoned = false;
	}
	raw_spin_unlock_irqrestore(&qpace_urgent_lock, flags);

	if (pending) {
		schedule_delayed_work(&qpace_urgent_reaper, HZ);
	}
	for (unsigned int i = 0; i < reaped; i++) {
		if (inputs[i]) {
			put_page(inputs[i]);
		}
		qpace_urgent_put();
		module_put(THIS_MODULE);
	}
}

static int qpace_urgent_begin(struct qpace_urgent_context **context,
			      enum urg_reg_cxts command)
{
	struct qpace_urgent_context *selected = NULL;
	unsigned int nr_slots = ARRAY_SIZE(qpace_urgent_contexts);
	bool healthy_slot = false;
	unsigned long flags;

	if (!static_branch_unlikely(&qpace_drv_probed)) {
		return -ENODEV;
	}

	/* 缺页读回可使用全部命令槽，压缩留出一个供解压专用。 */
	if (command == URG_COMP_CNTXT) {
		nr_slots--;
	}

	spin_lock_irqsave(&qpace_state_lock, flags);
	if (qpace_resume_failed) {
		spin_unlock_irqrestore(&qpace_state_lock, flags);
		return -EIO;
	}
	if (qpace_suspended) {
		spin_unlock_irqrestore(&qpace_state_lock, flags);
		return -EBUSY;
	}
	if (command == URG_COMP_CNTXT && qpace_write_faulted) {
		spin_unlock_irqrestore(&qpace_state_lock, flags);
		return -EIO;
	}
	if (!active_urgent++ && !active_rings) {
		pm_stay_awake(qpace_dev);
	}
	spin_unlock_irqrestore(&qpace_state_lock, flags);

	raw_spin_lock_irqsave(&qpace_urgent_lock, flags);
	for (int i = 0; i < nr_slots; i++) {
		unsigned int slot = (raw_smp_processor_id() + i) % nr_slots;
		struct qpace_urgent_context *candidate = &qpace_urgent_contexts[slot];

		if (candidate->poisoned) {
			continue;
		}
		healthy_slot = true;
		if (!candidate->busy) {
			candidate->busy = true;
			selected = candidate;
			break;
		}
	}
	raw_spin_unlock_irqrestore(&qpace_urgent_lock, flags);

	if (!selected) {
		qpace_urgent_put();
		return healthy_slot ? -EAGAIN : -EIO;
	}

	*context = selected;
	return 0;
}

static void qpace_urgent_end(struct qpace_urgent_context *context,
			     bool poison_context)
{
	unsigned long flags;

	if (poison_context) {
		__module_get(THIS_MODULE);
	}
	raw_spin_lock_irqsave(&qpace_urgent_lock, flags);
	if (poison_context) {
		context->poisoned = true;
	}
	context->busy = false;
	raw_spin_unlock_irqrestore(&qpace_urgent_lock, flags);

	if (poison_context) {
		/* 完成状态出现前，保留硬件仍可能访问的暂存页。 */
		schedule_delayed_work(&qpace_urgent_reaper, 1);
		return;
	}
	qpace_urgent_put();
}

static void qpace_mark_write_fault(void)
{
	unsigned long flags;

	spin_lock_irqsave(&qpace_state_lock, flags);
	WRITE_ONCE(qpace_write_faulted, true);
	spin_unlock_irqrestore(&qpace_state_lock, flags);
}

static int qpace_urgent_page(const void *src, unsigned int input_size,
			     void *dst, unsigned int capacity,
			     enum urg_reg_cxts command)
{
	struct qpace_urgent_context *context;
	phys_addr_t input_addr, output_addr;
	u32 status;
	unsigned int code;
	unsigned int output_size;
	bool retried = false;
	int ret, begin_ret;

	if (!src || !dst || !input_size || input_size > PAGE_SIZE) {
		return -EINVAL;
	}

	/*
	 * 保持持槽者可运行，让其他 CPU 在所有健康命令槽均被占用时
	 * 有界等待读回。新压缩请求遇到拥堵时直接回到软件压缩。
	 */
	preempt_disable();
	if (command == URG_DECOMP_CNTXT) {
		ret = read_poll_timeout_atomic(qpace_urgent_begin, begin_ret,
				begin_ret != -EAGAIN, 1, QPACE_URGENT_TIMEOUT_US,
				false, &context, command);
		if (ret || begin_ret == -EBUSY) {
			ret = -EAGAIN;
		} else {
			ret = begin_ret;
		}
	} else {
		ret = qpace_urgent_begin(&context, command);
	}
	if (ret) {
		goto out_preempt;
	}
	qpace_note_activity();

	if (command == URG_COMP_CNTXT && IS_ALIGNED((unsigned long)src, PAGE_SIZE) &&
	    virt_addr_valid(src) && PageAnon(virt_to_page(src)) &&
	    qpace_direct_input(virt_to_page(src))) {
		context->direct_input = virt_to_page(src);
		get_page(context->direct_input);
		input_addr = page_to_phys(context->direct_input);
	} else {
		memcpy(page_address(context->input_page), src, input_size);
		input_addr = page_to_phys(context->input_page);
	}
	output_addr = page_to_phys(context->output_page);

retry:
	ret = qpace_urgent_command_trigger(input_addr, output_addr,
					   context - qpace_urgent_contexts,
					   command, &status);
	if (ret) {
		qpace_mark_write_fault();
		qpace_urgent_end(context, true);
		goto out_preempt;
	}

	code = FIELD_GET(URG_CMD_0_ED_STAT_COMP_CODE, status);
	if (command == URG_COMP_CNTXT &&
	    (code == QPACE_COMP_TOO_BIG ||
	     (code == OP_OK && (status & URG_CMD_0_ED_STAT_RF)))) {
		ret = -ENOSPC;
		goto out_release;
	}
	if (code != OP_OK) {
		if (code == OP_BUS_ERROR || code == OP_TIMED_OUT) {
			qpace_mark_write_fault();
		} else if (command == URG_DECOMP_CNTXT && !retried) {
			retried = true;
			goto retry;
		}
		ret = -EIO;
		goto out_release;
	}

	output_size = FIELD_GET(URG_CMD_0_ED_STAT_SIZE, status);
	if (!output_size || output_size > PAGE_SIZE ||
	    (command == URG_DECOMP_CNTXT && output_size != PAGE_SIZE)) {
		if (command == URG_DECOMP_CNTXT && !retried) {
			retried = true;
			goto retry;
		}
		ret = -EIO;
		goto out_release;
	}
	if (output_size > capacity) {
		ret = -ENOSPC;
		goto out_release;
	}

	memcpy(dst, page_address(context->output_page), output_size);
	ret = output_size;
out_release:
	if (context->direct_input) {
		put_page(context->direct_input);
		context->direct_input = NULL;
	}
	qpace_urgent_end(context, false);
out_preempt:
	preempt_enable();
	return ret;
}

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
int qpace_urgent_compress(phys_addr_t input_addr, phys_addr_t output_addr)
{
	struct page *input_page, *output_page;
	void *input, *output;
	int ret;

	if (!IS_ALIGNED(input_addr, PAGE_SIZE) ||
	    !IS_ALIGNED(output_addr, PAGE_SIZE) ||
	    !pfn_valid(PHYS_PFN(input_addr)) || !pfn_valid(PHYS_PFN(output_addr)))
		return -EINVAL;

	input_page = pfn_to_page(PHYS_PFN(input_addr));
	output_page = pfn_to_page(PHYS_PFN(output_addr));
	input = kmap_local_page(input_page);
	output = kmap_local_page(output_page);
	ret = qpace_urgent_page(input, PAGE_SIZE, output, PAGE_SIZE, URG_COMP_CNTXT);
	kunmap_local(output);
	kunmap_local(input);
	return ret;
}
EXPORT_SYMBOL_GPL(qpace_urgent_compress);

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
			    size_t input_size)
{
	struct page *input_page, *output_page;
	void *input, *output;
	unsigned long offset = offset_in_page(input_addr);
	int ret;

	if (!input_size || input_size > PAGE_SIZE || offset + input_size > PAGE_SIZE ||
	    !IS_ALIGNED(output_addr, PAGE_SIZE) ||
	    !pfn_valid(PHYS_PFN(input_addr)) || !pfn_valid(PHYS_PFN(output_addr)))
		return -EINVAL;

	input_page = pfn_to_page(PHYS_PFN(input_addr));
	output_page = pfn_to_page(PHYS_PFN(output_addr));
	input = kmap_local_page(input_page);
	output = kmap_local_page(output_page);
	trace_start_qpace_urgent_decompress((void *)input_addr,
					    (void *)output_addr, input_size);
	ret = qpace_urgent_page(input + offset, input_size, output, PAGE_SIZE,
			       URG_DECOMP_CNTXT);
	trace_end_qpace_urgent_decompress((void *)input_addr,
					  (void *)output_addr, input_size, ret);
	kunmap_local(output);
	kunmap_local(input);
	return ret;
}
EXPORT_SYMBOL_GPL(qpace_urgent_decompress);

int qpace_decompress_page(const void *src, unsigned int len, void *dst)
{
	int ret;

	trace_start_qpace_urgent_decompress((void *)src, dst, len);
	ret = qpace_urgent_page(src, len, dst, PAGE_SIZE, URG_DECOMP_CNTXT);
	trace_end_qpace_urgent_decompress((void *)src, dst, len, ret);
	return ret == PAGE_SIZE ? 0 : ret < 0 ? ret : -EIO;
}
EXPORT_SYMBOL_GPL(qpace_decompress_page);

int qpace_compress_page(const void *src, void *dst, unsigned int capacity)
{
	if (!READ_ONCE(qpace_page_compression_ready)) {
		return -ENODEV;
	}

	return qpace_urgent_page(src, PAGE_SIZE, dst, capacity, URG_COMP_CNTXT);
}
EXPORT_SYMBOL_GPL(qpace_compress_page);

static int qpace_test_page_compression(void)
{
	u8 *input, *compressed, *output;
	int len, ret;

	input = vzalloc(3 * PAGE_SIZE);
	if (!input) {
		return -ENOMEM;
	}
	compressed = input + PAGE_SIZE;
	output = compressed + PAGE_SIZE;
	for (unsigned int i = 0; i < PAGE_SIZE; i++) {
		input[i] = (i % 64) ^ (i / 256);
	}

	len = qpace_urgent_page(input, PAGE_SIZE, compressed, PAGE_SIZE - 1,
			       URG_COMP_CNTXT);
	if (len < 0) {
		ret = len;
		goto out;
	}
	ret = qpace_decompress_page(compressed, len, output);
	if (!ret && memcmp(input, output, PAGE_SIZE)) {
		ret = -EIO;
	}
out:
	vfree(input);
	return ret;
}

/*
 * =============================================================================
 * Ring init code
 * =============================================================================
 */

struct transfer_ring {
	struct qpace_transfer_descriptor *ring_buffer_start;

	struct qpace_transfer_descriptor *hw_read_ptr;
	struct qpace_transfer_descriptor *hw_write_ptr;

	size_t item_count;
	bool submitted;
	bool exclusive;
	struct page *input_pages[DESCRIPTORS_PER_RING];
	struct page *output_pages[DESCRIPTORS_PER_RING];
};

struct event_ring {
	struct completion ring_has_events;
	struct qpace_event_descriptor *ring_buffer_start;

	struct qpace_event_descriptor *hw_read_ptr;
	struct qpace_event_descriptor *hw_write_ptr;
	bool cycle_bit;
};

static struct transfer_ring *tr_rings;
static struct event_ring *ev_rings;
static struct qpace_stream *qpace_owner;
static unsigned long qpace_progress;
static bool qpace_renotified;


static inline void deinit_transfer_ring(int tr_num)
{
	__free_pages(virt_to_page(tr_rings[tr_num].ring_buffer_start), RING_SIZE_ORDER);
}

static inline int init_transfer_ring(int tr_num, bool reinit_ring)
{
	struct page *page_ptr;
	u32 tr_ring_reg_val;
	phys_addr_t ring_start_phys, ring_end_phys;

	BUILD_BUG_ON(sizeof(struct qpace_transfer_descriptor) != DESCRIPTOR_SIZE);

	if (!reinit_ring) {
		/* Allocate TR buffer */
		page_ptr = alloc_pages(GFP_KERNEL | __GFP_ZERO,
					RING_SIZE_ORDER);
		if (!page_ptr)
			return -ENOMEM;

		tr_rings[tr_num].ring_buffer_start = page_to_virt(page_ptr);
	}

	/*
	 * Set block-event-interrupt on all TDs by default. We will set bei = 0
	 * only one TD per batch, in order to have a single interrupt for a
	 * batch.
	 */
	for (int td_id = 0; td_id < DESCRIPTORS_PER_RING; td_id++)
		tr_rings[tr_num].ring_buffer_start[td_id].bei = 1;

	/* Configure the ring registers */
	tr_ring_reg_val = FIELD_PREP(DMA_TR_MGR_0_CFG_CACHEALLOC, LLC_NO_CACHE_OP);
	tr_ring_reg_val |= FIELD_PREP(DMA_TR_MGR_0_CFG_CTX,
				  DEFAULT_SMMU_CONTEXT);
	/*
	 * Leave COMP_SIZE_OVER_LIMIT_FORCE_EVT as is and let interrupt
	 * generation settings be done on a per-TD basis.
	 */
	QPACE_WRITE_TR_REG(tr_num, QPACE_DMA_TR_MGR_0_CFG_OFFSET,
			   tr_ring_reg_val);

	/* Initialize HW and SW ring pointers */
	tr_rings[tr_num].hw_write_ptr = tr_rings[tr_num].ring_buffer_start;
	tr_rings[tr_num].hw_read_ptr = tr_rings[tr_num].ring_buffer_start +
				       DESCRIPTORS_PER_RING - 1;

	ring_start_phys = virt_to_phys(tr_rings[tr_num].hw_write_ptr);
	ring_end_phys = virt_to_phys(tr_rings[tr_num].hw_read_ptr + 1);

	tr_ring_reg_val = FIELD_GET(GENMASK(63, 32), ring_start_phys);
	QPACE_WRITE_TR_REG(tr_num, QPACE_DMA_TR_MGR_0_START_H_OFFSET,
			   tr_ring_reg_val);
	QPACE_WRITE_TR_REG(tr_num, QPACE_DMA_TR_MGR_0_START_L_OFFSET,
			   FIELD_GET(GENMASK(31, 0), ring_start_phys));

	tr_ring_reg_val = FIELD_GET(GENMASK(63, 32), ring_end_phys);
	QPACE_WRITE_TR_REG(tr_num, QPACE_DMA_TR_MGR_0_END_H_OFFSET,
			   tr_ring_reg_val);
	QPACE_WRITE_TR_REG(tr_num, QPACE_DMA_TR_MGR_0_END_L_OFFSET,
			   FIELD_GET(GENMASK(31, 0), ring_end_phys));

	return 0;
}

static void deinit_transfer_rings(int num_rings_to_deinit)
{
	for (int tr_num = 0; tr_num < num_rings_to_deinit; tr_num++)
		deinit_transfer_ring(tr_num);

	kfree(tr_rings);
}

static int init_transfer_rings(void)
{
	int ret;

	tr_rings = kmalloc_array(NUM_RINGS, sizeof(struct transfer_ring),
				 GFP_KERNEL | __GFP_ZERO);
	if (!tr_rings)
		return -ENOMEM;
	for (int tr_num = 0; tr_num < NUM_RINGS; tr_num++) {
		ret = init_transfer_ring(tr_num, false);
		if (ret) {
			deinit_transfer_rings(tr_num);
			return ret;
		}
	}

	return 0;
}

static inline void deinit_event_ring(int er_num)
{
	__free_pages(virt_to_page(ev_rings[er_num].ring_buffer_start), RING_SIZE_ORDER);
}

static inline int init_event_ring(int er_num, bool reinit_ring)
{
	struct page *page_ptr;
	u32 ev_ring_reg_val;
	phys_addr_t ring_start_phys, ring_end_phys;

	BUILD_BUG_ON(sizeof(struct qpace_event_descriptor) != DESCRIPTOR_SIZE);

	init_completion(&ev_rings[er_num].ring_has_events);

	if (!reinit_ring) {
		/* Allocate EV buffer */
		page_ptr = alloc_pages(GFP_KERNEL | __GFP_ZERO,
					RING_SIZE_ORDER);
		if (!page_ptr)
			return -ENOMEM;

		ev_rings[er_num].ring_buffer_start = page_to_virt(page_ptr);
	}

	/* Configure the ring registers */
	ev_ring_reg_val = FIELD_PREP(DMA_ER_MGR_0_CFG_CACHEALLOC, LLC_ALLOC);
	ev_ring_reg_val |= FIELD_PREP(DMA_ER_MGR_0_CFG_CTX,
				  DEFAULT_SMMU_CONTEXT);
	QPACE_WRITE_ER_REG(er_num, QPACE_DMA_ER_MGR_0_CFG_OFFSET,
			   ev_ring_reg_val);

	/* Initialize HW and SW ring pointers */
	ev_rings[er_num].hw_write_ptr = ev_rings[er_num].ring_buffer_start;
	ev_rings[er_num].hw_read_ptr = ev_rings[er_num].ring_buffer_start +
				       DESCRIPTORS_PER_RING - 1;

	ring_start_phys = virt_to_phys(ev_rings[er_num].hw_write_ptr);
	ring_end_phys = virt_to_phys(ev_rings[er_num].hw_read_ptr + 1);

	QPACE_WRITE_ER_REG(er_num, QPACE_DMA_ER_MGR_0_START_H_OFFSET,
			   FIELD_GET(GENMASK(63, 32), ring_start_phys));
	QPACE_WRITE_ER_REG(er_num, QPACE_DMA_ER_MGR_0_START_L_OFFSET,
			   FIELD_GET(GENMASK(31, 0), ring_start_phys));

	QPACE_WRITE_ER_REG(er_num, QPACE_DMA_ER_MGR_0_END_L_OFFSET,
			   FIELD_GET(GENMASK(31, 0), ring_end_phys));
	QPACE_WRITE_ER_REG(er_num, QPACE_DMA_ER_MGR_0_END_H_OFFSET,
			   FIELD_GET(GENMASK(63, 32), ring_end_phys));

	QPACE_WRITE_ER_REG(er_num, QPACE_DMA_ER_MGR_0_RD_PTR_H_OFFSET,
			   FIELD_GET(GENMASK(63, 32), ring_end_phys));
	QPACE_WRITE_ER_REG(er_num, QPACE_DMA_ER_MGR_0_RD_PTR_L_OFFSET,
			   FIELD_GET(GENMASK(31, 0), ring_end_phys) - DESCRIPTOR_SIZE);

	ev_rings[er_num].cycle_bit = false;

	/*
	 * Since struct event_ring->cycle_bit is zero initialized, for the initial pass
	 * by HW, an invalid ED will need to have a cycle bit of 1 / true, which will be
	 * cleared once a valid event has been placed in an ED.
	 */
	for (struct qpace_event_descriptor *ed = ev_rings[er_num].ring_buffer_start;
	     ed < ev_rings[er_num].ring_buffer_start + DESCRIPTORS_PER_RING;
	     ed++)
		ed->cycle_bit = true;

	return 0;
}

static void deinit_event_rings(int num_rings_to_deinit)
{
	for (int er_num = 0; er_num < num_rings_to_deinit; er_num++)
		deinit_event_ring(er_num);

	kfree(ev_rings);
}

static int init_event_rings(void)
{
	int ret;

	ev_rings = kmalloc_array(NUM_RINGS, sizeof(struct event_ring),
				 GFP_KERNEL | __GFP_ZERO);
	if (!ev_rings)
		return -ENOMEM;

	for (int er_num = 0; er_num < NUM_RINGS; er_num++) {
		ret = init_event_ring(er_num, false);
		if (ret) {
			deinit_event_rings(er_num);
			return ret;
		}
	}

	/* Enable interrupt generation for all in-use rings */
	QPACE_WRITE_GEN_CMD_REG(QPACE_COMMON_EE_DMA_ER_COMPL_INTR_EN_OFFSET,
				(1 << NUM_RINGS) - 1);

	return 0;
}

static DEFINE_MUTEX(qpace_ref_lock);
static bool rings_inited_since_activation[NUM_RINGS];

static void _get_qpace(void)
{
	unsigned long flags;
	bool first_ring;

	lockdep_assert_held(&qpace_ref_lock);
	spin_lock_irqsave(&qpace_state_lock, flags);
	first_ring = !active_rings++;
	if (first_ring && !active_urgent) {
		pm_stay_awake(qpace_dev);
	}
	spin_unlock_irqrestore(&qpace_state_lock, flags);
}

static void _put_qpace(void)
{
	unsigned long flags;
	bool last_ring;

	lockdep_assert_held(&qpace_ref_lock);
	spin_lock_irqsave(&qpace_state_lock, flags);
	last_ring = !--active_rings;
	if (last_ring && !active_urgent) {
		pm_relax(qpace_dev);
	}
	spin_unlock_irqrestore(&qpace_state_lock, flags);

	if (last_ring) {
		for (int i = 0; i < ARRAY_SIZE(rings_inited_since_activation); i++) {
			rings_inited_since_activation[i] = false;
		}
	}
}

void get_qpace(void)
{
	mutex_lock(&qpace_ref_lock);
	_get_qpace();
	mutex_unlock(&qpace_ref_lock);
}
EXPORT_SYMBOL_GPL(get_qpace);

void put_qpace(void)
{
	mutex_lock(&qpace_ref_lock);
	_put_qpace();
	mutex_unlock(&qpace_ref_lock);
}
EXPORT_SYMBOL_GPL(put_qpace);

int qpace_try_get(void)
{
	unsigned long flags;
	int ret = 0;

	if (!static_branch_unlikely(&qpace_drv_probed))
		return -ENODEV;

	mutex_lock(&qpace_ref_lock);
	spin_lock_irqsave(&qpace_state_lock, flags);
	if (qpace_suspended) {
		ret = -EBUSY;
	} else if (qpace_write_faulted || qpace_ring_faulted[COMPRESS_RING]) {
		ret = -EIO;
	}
	spin_unlock_irqrestore(&qpace_state_lock, flags);
	if (!ret)
		_get_qpace();
	mutex_unlock(&qpace_ref_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(qpace_try_get);

bool qpace_write_ready(void)
{
	if (!static_branch_unlikely(&qpace_drv_probed))
		return false;

	return !READ_ONCE(qpace_suspended) && !READ_ONCE(qpace_write_faulted);
}
EXPORT_SYMBOL_GPL(qpace_write_ready);

/*
 * get_ring() - prepare a given ring for usage and ref count its usage
 * @ring_num: the ring we want to use
 *
 * Call the necessary PM callbacks on the first get_ring() call. Initialize
 * @ring_num if it has not been initialized already for the current usage
 * period. This function implicitly increments a reference counter that
 * tracks the number of items in the ring.
 *
 * Returns 0 if successful, -EINVAL if qpace is suspended.
 */
static int get_ring(int ring_num)
{
	struct transfer_ring *tr;
	unsigned long flags;
	int ret = 0;

	if (ring_num < 0 || ring_num >= NUM_RINGS)
		return -EINVAL;
	if (!static_branch_unlikely(&qpace_drv_probed))
		return -ENODEV;

	tr = &tr_rings[ring_num];

	/* protect active_rings and qpace_suspended */
	mutex_lock(&qpace_ref_lock);
	spin_lock_irqsave(&qpace_state_lock, flags);
	if (qpace_suspended || qpace_ring_faulted[ring_num])
		ret = -EBUSY;
	spin_unlock_irqrestore(&qpace_state_lock, flags);
	if (ret)
		goto out_unlock;

	if (!tr->item_count) {
		_get_qpace();

		if (!rings_inited_since_activation[ring_num]) {
			ret = init_event_ring(ring_num, true);
			if (!ret)
				ret = init_transfer_ring(ring_num, true);
			if (ret) {
				_put_qpace();
				goto out_unlock;
			}
			rings_inited_since_activation[ring_num] = true;
		}
	}
	tr->item_count++;

out_unlock:
	mutex_unlock(&qpace_ref_lock);
	return ret;
}

/*
 * put_ring() - Reduce the number of items tracked by a ring
 * @ring_num: The ring we're modifying usage stats for
 * @n_consumed_entries: The number of items we want to mark as unused
 *
 * Reduces the number of items tracked by a ring. If a ring has no more
 * queued items, it becomes inactive. If all rings become inactive, then
 * we call the necessary PM callbacks to allow QPaCE's resources to be
 * collapsed.
 */
static void put_ring(int ring_num, int  n_consumed_entries)
{
	struct transfer_ring *tr = &tr_rings[ring_num];

	mutex_lock(&qpace_ref_lock);
	tr->item_count -= n_consumed_entries;

	if (!tr->item_count) {
		unsigned long flags;

		if (ring_num == COMPRESS_RING) {
			spin_lock_irqsave(&qpace_state_lock, flags);
			qpace_owner = NULL;
			spin_unlock_irqrestore(&qpace_state_lock, flags);
		}
		tr->submitted = false;
		tr->exclusive = false;
		_put_qpace();
	}

	mutex_unlock(&qpace_ref_lock);
}

/*
 * =============================================================================
 * Ring operation code
 * =============================================================================
 */

static inline void transfer_ring_increment(struct transfer_ring *ring)
{
	if (ring->hw_write_ptr == ring->ring_buffer_start + DESCRIPTORS_PER_RING - 1)
		ring->hw_write_ptr = ring->ring_buffer_start;
	else
		ring->hw_write_ptr++;
}

/*
 * qpace_queue_copy() - queue a copy operation
 * @tr_num: The transfer ring to queue the request to
 * @src_addr: Input address of the object to copy
 * @dst_addr: Address to copy the object to
 * @copy_size: Number of bytes to copy
 *
 * Queue a copy request to a chosen transfer ring
 */
int qpace_queue_copy(int tr_num, phys_addr_t src_addr, phys_addr_t dst_addr, size_t copy_size)
{
	struct transfer_ring *ring;
	struct qpace_transfer_descriptor *td;
	int ret;

	if (tr_num != COPY_RING) {
		return -EINVAL;
	}
	ret = get_ring(tr_num);
	if (ret)
		return ret;

	ring = &tr_rings[tr_num];
	td = ring->hw_write_ptr;

	td->src_addr = src_addr;
	td->dst_addr = dst_addr;

	td->size = copy_size;
	td->operation = COPY;

	/* Deallocate cache line from system cache during copy */
	td->rf = 1;

	/* Page count not needed for copy */

	/* Use default SIDs */

	/* We pair each transfer ring with a unique event ring */
	td->event_ring_id = tr_num;
	td->bei = 1;
	ret = ring->hw_write_ptr - ring->ring_buffer_start;
	transfer_ring_increment(ring);

	return ret;
}
EXPORT_SYMBOL_GPL(qpace_queue_copy);

/*
 * qpace_queue_compress() - queue a compression operation
 * @tr_num: The transfer ring to queue the request to
 * @src_addr: Input address of the object to copy
 * @dst_addr: Address to copy the object to
 *
 * Queue a compression request to a chosen transfer ring
 */
int qpace_queue_compress(int tr_num, phys_addr_t src_addr, phys_addr_t dst_addr)
{
	struct qpace_compress_request request;

	if (tr_num != COMPRESS_RING ||
	    !IS_ALIGNED(src_addr, PAGE_SIZE) ||
	    !IS_ALIGNED(dst_addr, PAGE_SIZE) ||
	    !pfn_valid(PHYS_PFN(src_addr)) || !pfn_valid(PHYS_PFN(dst_addr)))
		return -EINVAL;

	request.input_page = pfn_to_page(PHYS_PFN(src_addr));
	request.output_page = pfn_to_page(PHYS_PFN(dst_addr));

	return qpace_queue_compress_batch(tr_num, &request, 1);
}
EXPORT_SYMBOL_GPL(qpace_queue_compress);

static int __qpace_queue_compress_batch(int tr_num,
				      const struct qpace_compress_request *requests,
				      unsigned int count, struct qpace_stream *stream)
{
	struct transfer_ring *ring;
	unsigned long flags;
	int first_slot, ret = 0;

	if (tr_num != COMPRESS_RING || !requests || !count ||
	    count > QPACE_COMPRESS_BATCH_MAX)
		return -EINVAL;
	if (!static_branch_unlikely(&qpace_drv_probed))
		return -ENODEV;

	for (unsigned int i = 0; i < count; i++)
		if (!requests[i].input_page || !requests[i].output_page)
			return -EINVAL;

	ring = &tr_rings[tr_num];
	mutex_lock(&qpace_ref_lock);
	spin_lock_irqsave(&qpace_state_lock, flags);
	if (qpace_suspended)
		ret = -EBUSY;
	else if (qpace_write_faulted || qpace_ring_faulted[tr_num])
		ret = -EIO;
	spin_unlock_irqrestore(&qpace_state_lock, flags);
	if (ret)
		goto out_unlock;

	if (ring->item_count && (stream ? READ_ONCE(qpace_owner) != stream :
				 (ring->exclusive || ring->submitted))) {
		ret = -EBUSY;
		goto out_unlock;
	}
	if (ring->item_count > QPACE_COMPRESS_BATCH_MAX - count) {
		ret = -ENOSPC;
		goto out_unlock;
	}

	if (!ring->item_count) {
		_get_qpace();
		if (!rings_inited_since_activation[tr_num]) {
			ret = init_event_ring(tr_num, true);
			if (!ret)
				ret = init_transfer_ring(tr_num, true);
			if (ret) {
				_put_qpace();
				goto out_unlock;
			}
			rings_inited_since_activation[tr_num] = true;
		}
	}

	first_slot = ring->hw_write_ptr - ring->ring_buffer_start;
	/* 乱序完成可能在写指针前留下尚未回收的槽。 */
	for (unsigned int i = 0; i < count; i++) {
		if (ring->input_pages[(first_slot + i) % DESCRIPTORS_PER_RING]) {
			ret = -EBUSY;
			goto out_unlock;
		}
	}
	if (stream && !ring->item_count) {
		spin_lock_irqsave(&qpace_state_lock, flags);
		qpace_owner = stream;
		spin_unlock_irqrestore(&qpace_state_lock, flags);
		qpace_progress = jiffies;
		qpace_renotified = false;
	}
	for (unsigned int i = 0; i < count; i++) {
		struct qpace_transfer_descriptor *td = ring->hw_write_ptr;
		int slot = td - ring->ring_buffer_start;

		get_page(requests[i].input_page);
		get_page(requests[i].output_page);
		ring->input_pages[slot] = requests[i].input_page;
		ring->output_pages[slot] = requests[i].output_page;

		td->src_addr = page_to_phys(requests[i].input_page);
		td->dst_addr = page_to_phys(requests[i].output_page);
		td->size = PAGE_SIZE - 1;
		td->operation = COMP;
		td->wa = 1;
		td->event_ring_id = tr_num;
		td->bei = 1;

		transfer_ring_increment(ring);
	}
	ring->item_count += count;
	/* 仅允许同一提交者在回收前追加请求。 */
	ring->exclusive = !!stream;

out_unlock:
	mutex_unlock(&qpace_ref_lock);
	return ret ? ret : first_slot;
}

int qpace_queue_compress_batch(int tr_num,
			       const struct qpace_compress_request *requests,
			       unsigned int count)
{
	return __qpace_queue_compress_batch(tr_num, requests, count, NULL);
}
EXPORT_SYMBOL_GPL(qpace_queue_compress_batch);

/*
 * OP_BUS_ERROR and OP_TIMED_OUT should be critial error.
 * QPACE_COMP_TOO_BIG reports that the page exceeded the descriptor size.
 * This typically occurs if the page is completely uncompressible. The logic then
 * goes to huge_class_size case, which is fine.
 */
bool qpace_check_compress_err(struct qpace_event_descriptor *ed)
{
	return ed->completion_code != OP_OK && ed->completion_code != QPACE_COMP_TOO_BIG;
}

EXPORT_SYMBOL_GPL(qpace_check_compress_err);

static inline void qpace_free_tr_entries(int tr_num, int n_consumed_entries)
{
	struct transfer_ring *ring = &tr_rings[tr_num];

	/* Update hw_read_ptr */
	int offset = (ring->hw_read_ptr - ring->ring_buffer_start);
	int new_offset = (offset + n_consumed_entries) % DESCRIPTORS_PER_RING;

	ring->hw_read_ptr = ring->ring_buffer_start + new_offset;
}

static inline bool transfer_ring_is_empty(struct transfer_ring *ring)
{
	return ring->item_count == 0;
}

static void qpace_notify(int tr_num, struct transfer_ring *ring)
{
	phys_addr_t write_ptr_addr;

	write_ptr_addr = virt_to_phys(ring->hw_write_ptr);
	dma_wmb();

	QPACE_WRITE_TR_REG(tr_num, QPACE_DMA_TR_MGR_0_WR_PTR_H_OFFSET,
			   FIELD_GET(GENMASK(63, 32), write_ptr_addr));

	/* Below write triggers processing */
	QPACE_WRITE_TR_REG(tr_num, QPACE_DMA_TR_MGR_0_WR_PTR_L_OFFSET,
			   FIELD_GET(GENMASK(31, 0), write_ptr_addr));
}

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
size_t qpace_trigger_tr(int tr_num)
{
	struct transfer_ring *ring = &tr_rings[tr_num];
	struct qpace_transfer_descriptor *last_processed_td;

	/* bail if ring is empty */
	if (transfer_ring_is_empty(ring))
		return 0;

	if (ring->hw_write_ptr == ring->ring_buffer_start)
		last_processed_td = ring->ring_buffer_start + DESCRIPTORS_PER_RING - 1;
	else
		last_processed_td = ring->hw_write_ptr - 1;

	last_processed_td->bei = 0;
	ring->submitted = true;
	qpace_note_activity();
	qpace_notify(tr_num, ring);
	return ring->item_count;
}
EXPORT_SYMBOL_GPL(qpace_trigger_tr);

static inline bool read_last_cycle_bit(struct qpace_event_descriptor *ed)
{
	return FIELD_GET(CYCLE_BIT_MASK, READ_ONCE(ed->flags));
}
/*
 * qpace_wait_for_tr_consumption() - Wait for event completion interrupt for @tr_num
 * @tr_num: Transfer ring to have qpace take submissions from for processing
 * @nr_trigger: requests triggered in one batch
 * @no_sleep: If true, poll on the relevant completion event, go to sleep otherwise.
 *
 * Wait for there to be a completion event for the event ring corresponding to the
 * transfer ring @tr_num. Can be sleeping or non-sleeping based on @no_sleep.
 */
int qpace_wait_for_tr_consumption(int tr_num, size_t nr_trigger, bool no_sleep)
{
	struct event_ring *ev_ring;
	struct qpace_event_descriptor *last_ed_to_consume;
	int ret;
	bool last_cycle_bit, val;
	unsigned long timeout_us = 100 * USEC_PER_MSEC;
	size_t offset;

	if (tr_num < 0 || tr_num >= NUM_RINGS || !nr_trigger ||
	    nr_trigger > DESCRIPTORS_PER_RING - 1)
		return -EINVAL;
	if (!static_branch_unlikely(&qpace_drv_probed))
		return -ENODEV;
	ev_ring = &ev_rings[tr_num];

	if (!no_sleep) {
		/* Returns 0 on timeout */
		ret = wait_for_completion_timeout(&ev_rings[tr_num].ring_has_events,
						usecs_to_jiffies(timeout_us));
		if (!ret)
			pr_debug("QPACE: Interrupt timeout, checking event descriptor\n");
	} else {
		/* Return -ETIMEDOUT on timeout */
		ret = read_poll_timeout_atomic(try_wait_for_completion,
				val, val, 1, timeout_us, false,
				&ev_rings[tr_num].ring_has_events);
		if (ret)
			pr_debug("QPACE: Interrupt timeout, checking event descriptor\n");
	}

	/*
	 * calculate last ed to consume from triggered requests from
	 * last time qpace_trigger_tr
	 */
	offset = ev_ring->hw_write_ptr - ev_ring->ring_buffer_start;
	offset += nr_trigger - 1;
	last_cycle_bit = ev_ring->cycle_bit;
	if (offset >= DESCRIPTORS_PER_RING) {
		last_cycle_bit = !ev_ring->cycle_bit;
		offset %= DESCRIPTORS_PER_RING;
	}
	last_ed_to_consume = ev_ring->ring_buffer_start + offset;
	pr_debug("nr_trigger: %zx last_offset: %zx  cycle_bit: %x\n",
			nr_trigger, offset, last_cycle_bit);

	/*
	 * Check the last_ed_to_consume to see if it has been created yet. If not,
	 * treat the interrupt as spurious and wait for another one.
	 */
	if (no_sleep) {
		ret = read_poll_timeout_atomic(read_last_cycle_bit, val, val == last_cycle_bit,
					       8, timeout_us, false, last_ed_to_consume);
	} else {
		ret = read_poll_timeout(read_last_cycle_bit, val, val == last_cycle_bit,
					8, timeout_us, false, last_ed_to_consume);
	}
	return ret ? -ETIMEDOUT : 0;
}
EXPORT_SYMBOL_GPL(qpace_wait_for_tr_consumption);

static inline void qpace_free_er_entries(int er_num, int n_consumed_entries)
{
	struct event_ring *ring = &ev_rings[er_num];
	phys_addr_t last_processed_ed_phys_addr;

	/* Update RD_PTR to last-processed ED */
	if (ring->hw_write_ptr == ring->ring_buffer_start)
		ring->hw_read_ptr = ring->ring_buffer_start + DESCRIPTORS_PER_RING - 1;
	else
		ring->hw_read_ptr = ring->hw_write_ptr - 1;

	last_processed_ed_phys_addr = virt_to_phys(ring->hw_read_ptr);

	QPACE_WRITE_ER_REG(er_num, QPACE_DMA_ER_MGR_0_RD_PTR_H_OFFSET,
			   FIELD_GET(GENMASK(63, 32), last_processed_ed_phys_addr));
	QPACE_WRITE_ER_REG(er_num, QPACE_DMA_ER_MGR_0_RD_PTR_L_OFFSET,
			   FIELD_GET(GENMASK(31, 0), last_processed_ed_phys_addr));

	put_ring(er_num, n_consumed_entries);
}

static int qpace_compress_result(const struct qpace_event_descriptor *ed)
{
	if (ed->completion_code == QPACE_COMP_TOO_BIG ||
	    (ed->completion_code == OP_OK && ed->replication_found))
		return -ENOSPC;
	if (ed->completion_code != OP_OK || !ed->size || ed->size >= PAGE_SIZE)
		return -EIO;
	return ed->size;
}

static int __qpace_consume_er(int er_num, process_ed_fn success_handler,
			      process_ed_fn fail_handler, bool consume,
			      int *lengths)
{
	struct event_ring *ring;
	struct transfer_ring *tr;
	struct qpace_event_descriptor *ed;
	phys_addr_t tr_base;
	unsigned int count = 0;
	bool cycle;

	if (er_num < 0 || er_num >= NUM_RINGS ||
	    !static_branch_unlikely(&qpace_drv_probed)) {
		return -ENODEV;
	}

	ring = &ev_rings[er_num];
	tr = &tr_rings[er_num];
	ed = ring->hw_write_ptr;
	cycle = ring->cycle_bit;
	tr_base = virt_to_phys(tr->ring_buffer_start);

	while (count < READ_ONCE(tr->item_count) && read_last_cycle_bit(ed) == cycle) {
		phys_addr_t td_offset;
		process_ed_fn handler;
		unsigned int slot;

		/* 观察到循环位后才可读取硬件发布的描述符和输出。 */
		dma_rmb();
		if (er_num == COMPRESS_RING) {
			td_offset = ed->td_addr - tr_base;
			slot = td_offset / DESCRIPTOR_SIZE;
			if (ed->tr_ring_id != er_num ||
			    td_offset >= DESCRIPTORS_PER_RING * DESCRIPTOR_SIZE ||
			    !IS_ALIGNED(td_offset, DESCRIPTOR_SIZE) ||
			    !tr->input_pages[slot]) {
				qpace_mark_write_fault();
				pr_err_ratelimited("QPaCE: invalid completion TD for ring %d\n",
						   er_num);
				break;
			}
		} else {
			slot = ed - ring->ring_buffer_start;
		}

		if (ed->completion_code == OP_BUS_ERROR ||
		    ed->completion_code == OP_TIMED_OUT) {
			qpace_mark_write_fault();
		}
		if (lengths) {
			lengths[slot] = qpace_compress_result(ed);
		}
		handler = ed->completion_code == OP_OK ? success_handler : fail_handler;
		if (handler) {
			handler(ed, slot);
		}
		if (consume && er_num == COMPRESS_RING) {
			put_page(tr->input_pages[slot]);
			put_page(tr->output_pages[slot]);
			tr->input_pages[slot] = NULL;
			tr->output_pages[slot] = NULL;
		}

		count++;
		if (++ed == ring->ring_buffer_start + DESCRIPTORS_PER_RING) {
			ed = ring->ring_buffer_start;
			cycle = !cycle;
		}
	}

	if (consume && count) {
		ring->hw_write_ptr = ed;
		ring->cycle_bit = cycle;
		qpace_free_tr_entries(er_num, count);
		qpace_free_er_entries(er_num, count);
	}
	return count;
}

int qpace_consume_er(int er_num, process_ed_fn success_handler,
		     process_ed_fn fail_handler, bool consume)
{
	return __qpace_consume_er(er_num, success_handler, fail_handler, consume, NULL);
}
EXPORT_SYMBOL_GPL(qpace_consume_er);

static void qpace_reap_late(struct work_struct *work)
{
	struct qpace_late_reaper *reaper =
		container_of(to_delayed_work(work), struct qpace_late_reaper, work);
	int ring_num = reaper->ring_num;
	unsigned long flags;

	qpace_consume_er(ring_num, NULL, NULL, true);
	mutex_lock(&qpace_ref_lock);
	if (tr_rings[ring_num].item_count) {
		schedule_delayed_work(&reaper->work, HZ);
		mutex_unlock(&qpace_ref_lock);
		return;
	}

	spin_lock_irqsave(&qpace_state_lock, flags);
	WRITE_ONCE(qpace_ring_faulted[ring_num], false);
	spin_unlock_irqrestore(&qpace_state_lock, flags);
	reaper->draining = false;
	mutex_unlock(&qpace_ref_lock);
	module_put(THIS_MODULE);
}

static void __qpace_drain_late(int ring_num, bool exclusive)
{
	struct qpace_late_reaper *reaper;
	struct transfer_ring *ring;
	unsigned long flags;

	if (ring_num < 0 || ring_num >= NUM_RINGS ||
	    !static_branch_unlikely(&qpace_drv_probed)) {
		return;
	}

	reaper = &qpace_late_reapers[ring_num];
	ring = &tr_rings[ring_num];
	mutex_lock(&qpace_ref_lock);
	if (ring->item_count && ring->submitted && ring->exclusive == exclusive &&
	    !reaper->draining) {
		spin_lock_irqsave(&qpace_state_lock, flags);
		WRITE_ONCE(qpace_ring_faulted[ring_num], true);
		spin_unlock_irqrestore(&qpace_state_lock, flags);
		reaper->draining = true;
		__module_get(THIS_MODULE);
		schedule_delayed_work(&reaper->work, HZ);
	}
	mutex_unlock(&qpace_ref_lock);
}

void qpace_drain_late(int ring_num)
{
	__qpace_drain_late(ring_num, false);
}
EXPORT_SYMBOL_GPL(qpace_drain_late);

bool qpace_compress_batch_ready(void)
{
	return READ_ONCE(qpace_ring_compression_ready) && qpace_write_ready() &&
		!READ_ONCE(qpace_ring_faulted[COMPRESS_RING]);
}
EXPORT_SYMBOL_GPL(qpace_compress_batch_ready);

static void qpace_stop_stream(void)
{
	unsigned long flags;

	spin_lock_irqsave(&qpace_state_lock, flags);
	qpace_owner = NULL;
	spin_unlock_irqrestore(&qpace_state_lock, flags);
	__qpace_drain_late(COMPRESS_RING, true);
}

int qpace_append(struct qpace_stream *stream,
		 const struct qpace_compress_request *requests, unsigned int count)
{
	int slot;

	if (!stream || !stream->wq || !stream->work || !qpace_compress_batch_ready()) {
		return -ENODEV;
	}
	slot = __qpace_queue_compress_batch(COMPRESS_RING, requests, count, stream);
	if (slot >= 0) {
		qpace_trigger_tr(COMPRESS_RING);
	}
	return slot;
}
EXPORT_SYMBOL_GPL(qpace_append);

int qpace_poll(struct qpace_stream *stream)
{
	int done;

	if (!stream || READ_ONCE(qpace_owner) != stream) {
		return -ENODEV;
	}
	done = __qpace_consume_er(COMPRESS_RING, NULL, NULL, true, stream->lengths);
	if (done > 0) {
		qpace_progress = jiffies;
		qpace_renotified = false;
		return done;
	}
	if (!done && time_before(jiffies, qpace_progress + msecs_to_jiffies(100))) {
		return 0;
	}
	if (!done && !qpace_renotified && qpace_compress_batch_ready()) {
		qpace_renotified = true;
		qpace_progress = jiffies;
		qpace_notify(COMPRESS_RING, &tr_rings[COMPRESS_RING]);
		return 0;
	}

	qpace_stop_stream();
	return done ?: -ETIMEDOUT;
}
EXPORT_SYMBOL_GPL(qpace_poll);

static int qpace_test_ring_compression(void)
{
	struct qpace_compress_request requests[2] = {};
	struct page *output_page;
	struct qpace_stream test = {};
	int indices[ARRAY_SIZE(requests)];
	int ret = -ENOMEM;

	output_page = alloc_page(GFP_KERNEL);
	if (!output_page)
		return -ENOMEM;

	for (unsigned int i = 0; i < ARRAY_SIZE(requests); i++) {
		u8 *input;

		requests[i].input_page = alloc_page(GFP_KERNEL);
		requests[i].output_page = alloc_page(GFP_KERNEL);
		if (!requests[i].input_page || !requests[i].output_page)
			goto out;

		input = page_address(requests[i].input_page);
		for (unsigned int j = 0; j < PAGE_SIZE; j++)
			input[j] = (j % 64) ^ (j / 256) ^ i;
	}

	ret = qpace_try_get();
	if (ret)
		goto out;
	/* 在回收首项之前追加第二项，确认硬件接受连续更新写指针。 */
	for (unsigned int i = 0; i < ARRAY_SIZE(requests); i++) {
		ret = __qpace_queue_compress_batch(COMPRESS_RING, &requests[i], 1, &test);
		if (ret < 0) {
			if (i) {
				qpace_stop_stream();
			}
			put_qpace();
			goto out;
		}
		indices[i] = ret;
		qpace_trigger_tr(COMPRESS_RING);
	}
	ret = qpace_wait_for_tr_consumption(COMPRESS_RING, ARRAY_SIZE(requests), false);
	if (__qpace_consume_er(COMPRESS_RING, NULL, NULL, true, test.lengths) !=
	    ARRAY_SIZE(requests)) {
		qpace_stop_stream();
		ret = ret ?: -EIO;
		put_qpace();
		goto out;
	}
	put_qpace();

	for (unsigned int i = 0; i < ARRAY_SIZE(requests); i++) {
		ret = test.lengths[indices[i]];
		if (ret < 0)
			break;
		ret = qpace_decompress_page(page_address(requests[i].output_page),
					    ret, page_address(output_page));
		if (ret)
			break;
		if (memcmp(page_address(requests[i].input_page),
			   page_address(output_page), PAGE_SIZE)) {
			ret = -EIO;
			break;
		}
	}

out:
	for (unsigned int i = 0; i < ARRAY_SIZE(requests); i++) {
		if (requests[i].input_page)
			put_page(requests[i].input_page);
		if (requests[i].output_page)
			put_page(requests[i].output_page);
	}
	__free_page(output_page);
	return ret;
}

/*
 * =============================================================================
 * Interrupt handlers
 * =============================================================================
 */

static irqreturn_t urgent_interrupt_handler(int irq, void *unused)
{
	pr_debug("Urgent interrupt handled\n");
	return IRQ_HANDLED;
}

static irqreturn_t event_or_word_error_interrupt_handler(int irq, void *unused)
{
	u32 status_reg = QPACE_READ_GEN_CMD_REG(QPACE_COMMON_EE_DMA_ER_COMPL_STAT_OFFSET);

	for (int er_num = 0; er_num < NUM_RINGS; er_num++) {
		if (status_reg & (1 << er_num)) {
			QPACE_WRITE_GEN_CMD_REG(QPACE_COMMON_EE_DMA_ER_COMPL_STAT_CLR_OFFSET,
					       BIT(er_num));
			if (er_num == COMPRESS_RING) {
				spin_lock(&qpace_state_lock);
				if (qpace_owner && qpace_owner->wq) {
					queue_work(qpace_owner->wq, qpace_owner->work);
				}
				spin_unlock(&qpace_state_lock);
			}
			complete(&ev_rings[er_num].ring_has_events);
		}
	}

	if (status_reg & (COMMON_EE_DMA_ER_COMPL_S_DMA_ER_BUS_ERR_STAT |
			  COMMON_EE_DMA_ER_COMPL_S_DMA_TR_BUS_ERR_STAT)) {
		u32 tr_err = QPACE_READ_GEN_CMD_REG(QPACE_COMMON_EE_DMA_TR_BUS_ERR_STAT_OFFSET);
		u32 er_err = QPACE_READ_GEN_CMD_REG(QPACE_COMMON_EE_DMA_ER_BUS_ERR_STAT_OFFSET);

		qpace_mark_write_fault();
		pr_err_ratelimited("QPaCE: DMA bus error, TR=%#x ER=%#x\n", tr_err, er_err);
		QPACE_WRITE_GEN_CMD_REG(QPACE_COMMON_EE_DMA_TR_BUS_ERR_STAT_CLR_OFFSET, tr_err);
		QPACE_WRITE_GEN_CMD_REG(QPACE_COMMON_EE_DMA_ER_BUS_ERR_STAT_CLR_OFFSET, er_err);
	}

	return IRQ_HANDLED;
}

/*
 * =============================================================================
 * Power management
 * =============================================================================
 */

static inline bool _qpace_power_on(void)
{
	unsigned long ready_status;
	int remaining_attempts = 5;

	QPACE_WRITE_GEN_CORE_REG(QPACE_CORE_OPER_CORE_RUN_STOP_OFFSET,
				 QPACE_RUN);
	ready_status = QPACE_READ_GEN_CORE_REG(QPACE_CORE_OPER_CORE_READY_OFFSET);
	while (!ready_status) {

		remaining_attempts--;
		if (!remaining_attempts) {
			pr_err("Timeout in waiting for QPaCE to turn off\n");
			return false;
		}

		udelay(QPACE_STATE_CHANGE_TIMEOUT_US);

		ready_status = QPACE_READ_GEN_CORE_REG(QPACE_CORE_OPER_CORE_READY_OFFSET);
	}

	return true;
}

static int qpace_power_on(struct device *dev)
{
	int ret, ret2;

	qpace_interconnect = devm_of_icc_get(dev, NULL);
	if (IS_ERR_OR_NULL(qpace_interconnect)) {
		ret = PTR_ERR(qpace_interconnect);

		pr_err("%s: devm_of_icc_get() failed with %d\n", __func__, ret);
		return qpace_interconnect ? ret : -EINVAL;
	}

	ret = device_init_wakeup(dev, true);
	if (ret) {
		pr_err("%s: device_init_wakeup() failed with %d\n", __func__, ret);
		return ret;
	}

	ret = qpace_dynamic_qos_init();
	if (ret) {
		dev_err(dev, "Failed to initialize dynamic QoS: %d\n", ret);
		goto rm_wakeup_capable;
	}

	icc_set_tag(qpace_interconnect, QCOM_ICC_TAG_ACTIVE_ONLY);
	ret = icc_set_bw(qpace_interconnect, 0, QPACE_ICC_BW_IDLE);
	if (ret) {
		pr_err("Failed to turn on QPaCE VCD: %d\n", ret);
		goto rm_dynamic_qos;
	}

	if (!_qpace_power_on()) {
		pr_err("Failed to start QPaCE\n");
		ret = -EINVAL;
		goto rm_bw;
	}

	return 0;

rm_bw:
	ret2 = icc_set_bw(qpace_interconnect, 0, 0);
	if (ret2) {
		pr_err("Failed to remove QPaCE VCD vote: %d\n", ret2);
	}
rm_dynamic_qos:
	qpace_dynamic_qos_clear(dev, true);
rm_wakeup_capable:
	device_init_wakeup(dev, false);

	return ret;
}

static inline bool _qpace_power_off(void)
{
	unsigned long ready_status;
	int remaining_attempts = 5;

	QPACE_WRITE_GEN_CORE_REG(QPACE_CORE_OPER_CORE_RUN_STOP_OFFSET,
				 QPACE_STOP);
	ready_status = QPACE_READ_GEN_CORE_REG(QPACE_CORE_OPER_CORE_READY_OFFSET);
	while (ready_status) {

		remaining_attempts--;
		if (!remaining_attempts) {
			pr_err("Timeout in waiting for QPaCE to turn off\n");
			return false;
		}

		udelay(QPACE_STATE_CHANGE_TIMEOUT_US);

		ready_status = QPACE_READ_GEN_CORE_REG(QPACE_CORE_OPER_CORE_READY_OFFSET);
	}

	return true;
}

static void qpace_power_off(struct device *dev)
{
	int ret;

	qpace_dynamic_qos_clear(dev, true);

	/* If this fails we can still remove our vote for the VCD to turn QPaCE off */
	if (!_qpace_power_off()) {
		pr_err("Failed to stop QPaCE\n");
	}

	ret = icc_set_bw(qpace_interconnect, 0, 0);
	if (ret) {
		pr_err("Failed to turn off QPaCE VCD: %d\n", ret);
	}

	device_init_wakeup(dev, false);
}

/*
 * =============================================================================
 * Init code
 * =============================================================================
 */

static inline int qpace_register_ioremap(struct device *dev)
{
	qpace_gen_regs = devm_ioremap(dev, QPACE_GEN_REGS_BASE_ADDR,
				      PAGE_SIZE);
	if (!qpace_gen_regs)
		return -EINVAL;

	qpace_gen_core_regs = devm_ioremap(dev, QPACE_GEN_CORE_REGS_BASE_ADDR,
					   PAGE_SIZE);
	if (!qpace_gen_core_regs)
		return -EINVAL;

	qpace_comp_core_regs = devm_ioremap(dev, QPACE_COMP_CORE_REGS_BASE_ADDR,
					    PAGE_SIZE);
	if (!qpace_comp_core_regs)
		return -EINVAL;

	qpace_decomp_core_regs = devm_ioremap(dev, QPACE_DECOMP_CORE_REGS_BASE_ADDR,
					      PAGE_SIZE);
	if (!qpace_decomp_core_regs)
		return -EINVAL;

	qpace_copy_core_regs = devm_ioremap(dev, QPACE_COPY_CORE_REGS_BASE_ADDR,
					    PAGE_SIZE);
	if (!qpace_copy_core_regs)
		return -EINVAL;

	qpace_urg_regs = devm_ioremap(dev, QPACE_URG_REGS_BASE_ADDR,
				      PAGE_SIZE * NUM_TRS_ERS_URG_CMD_REGS);
	if (!qpace_urg_regs)
		return -EINVAL;

	qpace_tr_regs = devm_ioremap(dev, QPACE_TR_REGS_BASE_ADDR,
				     PAGE_SIZE * NUM_TRS_ERS_URG_CMD_REGS);
	if (!qpace_tr_regs)
		return -EINVAL;

	qpace_er_regs = devm_ioremap(dev, QPACE_ER_REGS_BASE_ADDR,
				     PAGE_SIZE * NUM_TRS_ERS_URG_CMD_REGS);
	if (!qpace_er_regs)
		return -EINVAL;

	qpace_gen_cmd_regs = devm_ioremap(dev, QPACE_EE_REGS_BASE_ADDR,
					  PAGE_SIZE);
	if (!qpace_gen_cmd_regs)
		return -EINVAL;

	return 0;
}

static void qpace_program_hardware(void)
{
	u32 reg_val;

	/* Select CPU SCID for our system cache slice */
	reg_val = QPACE_READ_GEN_REG(QPACE_CORE_QNS4_CFG_OFFSET);
	reg_val &= ~CORE_QNS4_CFG_CACHEINDEX;
	reg_val |= FIELD_PREP(CORE_QNS4_CFG_CACHEINDEX, 0x1);
	QPACE_WRITE_GEN_REG(QPACE_CORE_QNS4_CFG_OFFSET, reg_val);

	/*
	 * Make all compression engiens as bulk, to trade start-up latency with
	 * power savings.
	 */
	reg_val = QPACE_READ_COMP_CORE_REG(QPACE_COMP_CORE_BULK_MODE_OFFSET);
	reg_val |= COMP_CORE_BULK_MODE_CORE_0 | COMP_CORE_BULK_MODE_CORE_1 |
		   COMP_CORE_BULK_MODE_CORE_2 | COMP_CORE_BULK_MODE_CORE_3 |
		   COMP_CORE_BULK_MODE_CORE_4;
	QPACE_WRITE_COMP_CORE_REG(QPACE_COMP_CORE_BULK_MODE_OFFSET, reg_val);

	reg_val = QPACE_READ_GEN_CORE_REG(QPACE_CORE_OPER_CFG_OFFSET);
	reg_val |= CORE_OPER_CFG_COMP_MEM_PWR_DWN_1;
	QPACE_WRITE_GEN_CORE_REG(QPACE_CORE_OPER_CFG_OFFSET,
				 reg_val);

	program_urg_command_contexts();
}

static int qpace_init(void)
{
	int ret;

	qpace_program_hardware();
	ret = init_transfer_rings();
	if (ret)
		return ret;

	ret = init_event_rings();
	if (ret)
		goto deinit_transfer_rings;

	return 0;

deinit_transfer_rings:
	deinit_transfer_rings(NUM_RINGS);

	return ret;
}

enum QPACE_INTERRUPTS {
	QPACE_IRQ_RING_AND_BUS_ERR,
	QPACE_IRQ_URGENT
};

static int qpace_register_interrupts(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ring_irq, urgent_irq, ret;

	ring_irq = platform_get_irq(pdev, QPACE_IRQ_RING_AND_BUS_ERR);
	if (ring_irq < 0) {
		return ring_irq;
	}
	urgent_irq = platform_get_irq(pdev, QPACE_IRQ_URGENT);
	if (urgent_irq < 0) {
		return urgent_irq;
	}

	ret = devm_request_irq(dev, ring_irq, event_or_word_error_interrupt_handler,
			       0, "qpace-event-or-word-err-irq", NULL);
	if (ret) {
		return ret;
	}
	ret = devm_request_irq(dev, urgent_irq, urgent_interrupt_handler,
			       0, "qpace-urgent-irq", NULL);
	if (ret) {
		devm_free_irq(dev, ring_irq, NULL);
	}
	return ret;
}

bool is_qpace_dev_available(void)
{
	struct device_node *node;

	for_each_compatible_node(node, NULL, "qcom,qpace") {
		if (of_device_is_available(node)) {
			of_node_put(node);
			return true;
		}
	}
	return false;
}
EXPORT_SYMBOL_GPL(is_qpace_dev_available);

static int qpace_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int ret;

	if (!of_dma_is_coherent(dev->of_node) ||
	    of_property_match_string(dev->of_node, "qcom,iommu-dma", "bypass") < 0) {
		return dev_err_probe(dev, -EINVAL,
				     "QPaCE requires coherent physical DMA addresses\n");
	}

	ret = qpace_alloc_urgent_pages(dev);
	if (ret) {
		return ret;
	}
	ret = qpace_register_ioremap(dev);
	if (ret) {
		return ret;
	}
	ret = qpace_power_on(dev);
	if (ret) {
		return ret;
	}
	ret = qpace_init();
	if (ret) {
		goto power_off;
	}

	for (int i = 0; i < NUM_RINGS; i++) {
		qpace_late_reapers[i].ring_num = i;
		INIT_DELAYED_WORK(&qpace_late_reapers[i].work, qpace_reap_late);
	}
	ret = qpace_register_interrupts(pdev);
	if (ret) {
		deinit_event_rings(NUM_RINGS);
		deinit_transfer_rings(NUM_RINGS);
		goto power_off;
	}

	qpace_dev = dev;
	/* 在其他 CPU 通过探测标志使用驱动前发布初始化结果。 */
	smp_mb();
	static_branch_enable(&qpace_drv_probed);
	if (IS_ENABLED(CONFIG_MEMCOMP) && IS_ENABLED(CONFIG_CRYPTO_ZSTDP) &&
	    IS_ENABLED(CONFIG_ARM64_4K_PAGES)) {
		ret = qpace_test_page_compression();
		if (ret) {
			dev_warn(dev, "QPaCE urgent round-trip failed: %d\n", ret);
		} else {
			WRITE_ONCE(qpace_page_compression_ready, true);
		}
		ret = qpace_test_ring_compression();
		if (ret) {
			dev_warn(dev, "QPaCE compression ring round-trip failed: %d\n", ret);
		} else {
			WRITE_ONCE(qpace_ring_compression_ready, true);
		}
	}
	return 0;

power_off:
	qpace_power_off(dev);
	return ret;
}

static void qpace_remove(struct platform_device *pdev)
{
	WRITE_ONCE(qpace_page_compression_ready, false);
	WRITE_ONCE(qpace_ring_compression_ready, false);
	static_branch_disable(&qpace_drv_probed);
	cancel_delayed_work_sync(&qpace_urgent_reaper);
	for (int i = 0; i < NUM_RINGS; i++) {
		cancel_delayed_work_sync(&qpace_late_reapers[i].work);
	}
	devm_free_irq(&pdev->dev, platform_get_irq(pdev, QPACE_IRQ_RING_AND_BUS_ERR), NULL);
	devm_free_irq(&pdev->dev, platform_get_irq(pdev, QPACE_IRQ_URGENT), NULL);
	qpace_power_off(&pdev->dev);
	deinit_transfer_rings(NUM_RINGS);
	deinit_event_rings(NUM_RINGS);
}

static const struct of_device_id qpace_match_table[] = {
	{.compatible = "qcom,qpace"},
	{},
};

static int qpace_suspend(struct device *dev)
{
	unsigned long flags;
	int ret = 0;

	mutex_lock(&qpace_ref_lock);
	spin_lock_irqsave(&qpace_state_lock, flags);
	if (active_rings || active_urgent) {
		ret = -EBUSY;
	} else {
		WRITE_ONCE(qpace_suspended, true);
	}
	spin_unlock_irqrestore(&qpace_state_lock, flags);
	mutex_unlock(&qpace_ref_lock);
	if (!ret) {
		qpace_dynamic_qos_clear(dev, false);
	}

	return ret;
}

static int qpace_resume(struct device *dev)
{
	unsigned long flags;

	mutex_lock(&qpace_ref_lock);
	if (!QPACE_READ_GEN_CORE_REG(QPACE_CORE_OPER_CORE_READY_OFFSET) &&
	    !_qpace_power_on()) {
		spin_lock_irqsave(&qpace_state_lock, flags);
		qpace_resume_failed = true;
		spin_unlock_irqrestore(&qpace_state_lock, flags);
		mutex_unlock(&qpace_ref_lock);
		dev_err(dev, "QPaCE did not start after resume\n");
		return -EIO;
	}

	qpace_program_hardware();
	spin_lock_irqsave(&qpace_state_lock, flags);
	qpace_resume_failed = false;
	WRITE_ONCE(qpace_suspended, false);
	spin_unlock_irqrestore(&qpace_state_lock, flags);
	mutex_unlock(&qpace_ref_lock);
	return 0;
}

const struct dev_pm_ops qpace_pm_ops = {
	.suspend = qpace_suspend,
	.resume = qpace_resume,
};

static struct platform_driver qpace_driver = {
	.probe = qpace_probe,
	.remove = qpace_remove,
	.driver = {
		.name = "qcom-qpace",
		.of_match_table = qpace_match_table,
		.suppress_bind_attrs = true,
		.pm = &qpace_pm_ops,
	},
};

static int __init qpace_module_init(void)
{
	return platform_driver_register(&qpace_driver);
}

static void __exit qpace_module_exit(void)
{
	platform_driver_unregister(&qpace_driver);
}

module_init(qpace_module_init);
module_exit(qpace_module_exit);

MODULE_LICENSE("GPL");

