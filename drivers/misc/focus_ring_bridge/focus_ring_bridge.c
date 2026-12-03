// SPDX-License-Identifier: GPL-2.0-only

#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define FOCUS_RING_DEV_NAME		"maxic, focus_ring_bridge"
#define FOCUS_RING_VENDOR_ID		0x9120
#define FOCUS_RING_PRODUCT_ID		0x9126
#define FOCUS_RING_ROTATION_VAL		60
#define FOCUS_RING_MOTION_VAL		6

struct focus_ring_bridge {
	struct platform_device *pdev;
	struct input_dev *input_dev;
	int add_one_irq;
	int add_two_irq;
	int add_three_irq;
	int sub_one_irq;
	int sub_two_irq;
	int sub_three_irq;
	int rotation_irq;
	int motion_ping_irq;
	int motion_pang_irq;
};

static void focus_ring_report(struct input_dev *input_dev, int value, int count)
{
	int i;

	for (i = 0; i < count; i++) {
		input_report_rel(input_dev, REL_WHEEL, value);
		input_sync(input_dev);
	}
}

static irqreturn_t focus_ring_bridge_irq_handler(int irq, void *data)
{
	struct focus_ring_bridge *obj = data;

	if (!obj || !obj->input_dev)
		return IRQ_NONE;

	if (irq == obj->add_one_irq)
		focus_ring_report(obj->input_dev, 1, 1);
	else if (irq == obj->add_two_irq)
		focus_ring_report(obj->input_dev, 1, 2);
	else if (irq == obj->add_three_irq)
		focus_ring_report(obj->input_dev, 1, 3);
	else if (irq == obj->sub_one_irq)
		focus_ring_report(obj->input_dev, -1, 1);
	else if (irq == obj->sub_two_irq)
		focus_ring_report(obj->input_dev, -1, 2);
	else if (irq == obj->sub_three_irq)
		focus_ring_report(obj->input_dev, -1, 3);
	else if (irq == obj->rotation_irq)
		focus_ring_report(obj->input_dev, FOCUS_RING_ROTATION_VAL, 1);
	else if (irq == obj->motion_ping_irq || irq == obj->motion_pang_irq)
		focus_ring_report(obj->input_dev, FOCUS_RING_MOTION_VAL, 1);
	else
		dev_dbg(&obj->pdev->dev, "unexpected irq:%d\n", irq);

	return IRQ_HANDLED;
}

static int focus_ring_bridge_input_open(struct input_dev *dev)
{
	return 0;
}

static void focus_ring_bridge_input_close(struct input_dev *dev)
{
}

static int focus_ring_bridge_request_irq(struct focus_ring_bridge *obj,
					 struct device_node *np,
					 const char *name, int *irq_out)
{
	struct device *dev = &obj->pdev->dev;
	int irq, rc;

	irq = of_irq_get_byname(np, name);
	if (irq < 0) {
		dev_err(dev, "of_irq_get_byname %s failed: %d\n", name, irq);
		return irq;
	}

	rc = devm_request_threaded_irq(dev, irq, NULL,
				       focus_ring_bridge_irq_handler,
				       IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				       name, obj);
	if (rc < 0) {
		dev_err(dev, "request %s (%d) failed: %d\n", name, irq, rc);
		return rc;
	}

	*irq_out = irq;
	return 0;
}

static int focus_ring_bridge_register_input(struct focus_ring_bridge *obj)
{
	struct device *dev = &obj->pdev->dev;
	struct input_dev *input_dev;
	int rc;

	input_dev = devm_input_allocate_device(dev);
	if (!input_dev)
		return -ENOMEM;

	input_dev->name = FOCUS_RING_DEV_NAME;
	input_dev->id.vendor = FOCUS_RING_VENDOR_ID;
	input_dev->id.product = FOCUS_RING_PRODUCT_ID;
	input_dev->open = focus_ring_bridge_input_open;
	input_dev->close = focus_ring_bridge_input_close;
	input_set_capability(input_dev, EV_REL, REL_WHEEL);
	input_set_drvdata(input_dev, obj);

	rc = input_register_device(input_dev);
	if (rc) {
		dev_err(dev, "failed to register input device: %d\n", rc);
		return rc;
	}

	obj->input_dev = input_dev;
	return 0;
}

static int focus_ring_bridge_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct focus_ring_bridge *obj;
	struct {
		const char *name;
		int *irq;
	} irqs[9];
	int i, rc;

	obj = devm_kzalloc(&pdev->dev, sizeof(*obj), GFP_KERNEL);
	if (!obj)
		return -ENOMEM;

	obj->pdev = pdev;
	platform_set_drvdata(pdev, obj);

	irqs[0].name = "add_one_irq";
	irqs[0].irq = &obj->add_one_irq;
	irqs[1].name = "add_two_irq";
	irqs[1].irq = &obj->add_two_irq;
	irqs[2].name = "add_three_irq";
	irqs[2].irq = &obj->add_three_irq;
	irqs[3].name = "sub_one_irq";
	irqs[3].irq = &obj->sub_one_irq;
	irqs[4].name = "sub_two_irq";
	irqs[4].irq = &obj->sub_two_irq;
	irqs[5].name = "sub_three_irq";
	irqs[5].irq = &obj->sub_three_irq;
	irqs[6].name = "rotation_irq";
	irqs[6].irq = &obj->rotation_irq;
	irqs[7].name = "motion_ping_irq";
	irqs[7].irq = &obj->motion_ping_irq;
	irqs[8].name = "motion_pang_irq";
	irqs[8].irq = &obj->motion_pang_irq;

	for (i = 0; i < ARRAY_SIZE(irqs); i++) {
		rc = focus_ring_bridge_request_irq(obj, np, irqs[i].name,
						   irqs[i].irq);
		if (rc < 0)
			return rc;
	}

	rc = focus_ring_bridge_register_input(obj);
	if (rc < 0)
		return rc;

	dev_info(&pdev->dev, "focus_ring_bridge_probe success\n");
	return 0;
}

static const struct of_device_id focus_ring_bridge_of_match[] = {
	{ .compatible = "xiaomi-focus-ring" },
	{ }
};
MODULE_DEVICE_TABLE(of, focus_ring_bridge_of_match);

static struct platform_driver focus_ring_bridge_driver = {
	.probe = focus_ring_bridge_probe,
	.driver = {
		.name = "focus_ring_bridge",
		.of_match_table = focus_ring_bridge_of_match,
	},
};
module_platform_driver(focus_ring_bridge_driver);

MODULE_AUTHOR("xiaomi");
MODULE_DESCRIPTION("focus_ring_bridge driver");
MODULE_LICENSE("GPL");
