// SPDX-License-Identifier: GPL-2.0-only
/*
 * Elish keyboard gate. USB presence describes the internal MCU,
 * not the detachable cover. Keep physical HID interfaces input-less and publish
 * native input children only after a validated connection reply.
 */

#include <linux/completion.h>
#include <linux/hid.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/usb.h>
#include <linux/workqueue.h>

#include "hid-ids.h"
#include "hid-xiaomi-elish.h"

#define ELISH_INTERFACES	4
#define ELISH_COMMAND_IF	2
#define ELISH_NOTIFY_IF	3
#define ELISH_DEBOUNCE_MS	100
#define ELISH_QUERY_SIZE	32

struct elish_interface;

struct elish_device {
	struct list_head node;
	struct usb_device *usb;
	unsigned int users;
	struct mutex lock; /* Serializes interface lifetime and connection work. */
	struct elish_interface *interfaces[ELISH_INTERFACES];
	struct delayed_work query_work;
	struct completion reply;
	spinlock_t reply_lock; /* Protects replies and notification generation. */
	bool pending;
	struct elish_gate gate;
	unsigned int generation;
	unsigned int seen_generation;
	unsigned int queries;
	unsigned long query_not_before;
	int last_state;
	int notified_state;
	int state;
	u8 flags;
	u8 *command;
};

struct elish_interface {
	struct elish_device *elish;
	struct hid_device *hdev;
	struct hid_device __rcu *child;
	unsigned int number;
};

static LIST_HEAD(elish_devices);
static DEFINE_MUTEX(elish_devices_lock);

static unsigned int query_delay_ms;
module_param(query_delay_ms, uint, 0444);
MODULE_PARM_DESC(query_delay_ms, "Initial query delay for boot testing (max 60000 ms)");

static unsigned int poll_interval_ms = 5000;
module_param(poll_interval_ms, uint, 0444);
MODULE_PARM_DESC(poll_interval_ms, "Missed-notification recovery interval (1000..60000 ms)");

static int elish_child_parse(struct hid_device *child)
{
	struct hid_device *physical = child->driver_data;

	return hid_parse_report(child, physical->dev_rdesc, physical->dev_rsize);
}

static int elish_child_start(struct hid_device *child)
{
	return 0;
}

static void elish_child_stop(struct hid_device *child)
{
}

static int elish_child_open(struct hid_device *child)
{
	return hid_hw_open(child->driver_data);
}

static void elish_child_close(struct hid_device *child)
{
	hid_hw_close(child->driver_data);
}

static int elish_child_raw_request(struct hid_device *child,
				   unsigned char reportnum, u8 *buf, size_t size,
				   unsigned char type, int request)
{
	return hid_hw_raw_request(child->driver_data, reportnum, buf, size,
				  type, request);
}

static int elish_child_output_report(struct hid_device *child, u8 *buf,
				     size_t size)
{
	return hid_hw_output_report(child->driver_data, buf, size);
}

static const struct hid_ll_driver elish_child_ll_driver = {
	.parse = elish_child_parse,
	.start = elish_child_start,
	.stop = elish_child_stop,
	.open = elish_child_open,
	.close = elish_child_close,
	.raw_request = elish_child_raw_request,
	.output_report = elish_child_output_report,
};

/* Caller holds the device lock. Native HID drivers own the children's input. */
static int elish_create_child(struct elish_interface *iface)
{
	struct hid_device *physical = iface->hdev;
	struct hid_device *child;
	int ret;

	if (rcu_access_pointer(iface->child))
		return 0;
	child = hid_allocate_device();
	if (IS_ERR(child))
		return PTR_ERR(child);

	child->ll_driver = &elish_child_ll_driver;
	child->driver_data = physical;
	child->dev.parent = physical->dev.parent;
	child->bus = physical->bus;
	child->vendor = physical->vendor;
	child->product = physical->product;
	child->version = physical->version;
	child->type = physical->type;
	child->country = physical->country;
	strscpy(child->name, physical->name, sizeof(child->name));
	strscpy(child->phys, physical->phys, sizeof(child->phys));
	strscpy(child->uniq, physical->uniq, sizeof(child->uniq));
	/* Leave group unset so the native generic/multitouch driver is selected. */
	ret = hid_add_device(child);
	if (ret) {
		hid_destroy_device(child);
		return ret;
	}
	rcu_assign_pointer(iface->child, child);
	hid_info(physical, "MCU verified: published native HID child for interface %u\n",
		 iface->number);
	return 0;
}

static void elish_destroy_child(struct elish_interface *iface)
{
	struct hid_device *child;

	child = rcu_dereference_protected(iface->child, lockdep_is_held(&iface->elish->lock));
	if (!child)
		return;
	RCU_INIT_POINTER(iface->child, NULL);
	synchronize_rcu();
	hid_destroy_device(child);
}

static int elish_query(struct elish_device *elish, struct hid_device *hdev)
{
	unsigned long flags;
	int ret;

	reinit_completion(&elish->reply);
	spin_lock_irqsave(&elish->reply_lock, flags);
	elish->state = -ETIMEDOUT;
	elish->pending = true;
	spin_unlock_irqrestore(&elish->reply_lock, flags);

	/* Keep the DMA buffer separate from fields changed by receive callbacks. */
	ret = hid_hw_output_report(hdev, elish->command, ELISH_QUERY_SIZE);
	if (ret == ELISH_QUERY_SIZE) {
		wait_for_completion_timeout(&elish->reply, msecs_to_jiffies(1000));
		spin_lock_irqsave(&elish->reply_lock, flags);
		ret = elish->state;
		spin_unlock_irqrestore(&elish->reply_lock, flags);
	} else if (ret >= 0) {
		ret = -EIO;
	}
	spin_lock_irqsave(&elish->reply_lock, flags);
	elish->pending = false;
	spin_unlock_irqrestore(&elish->reply_lock, flags);
	return ret;
}

static void elish_query_work(struct work_struct *work)
{
	struct elish_device *elish = container_of(to_delayed_work(work),
						struct elish_device, query_work);
	struct elish_interface *command;
	unsigned long flags, now, delay;
	unsigned int generation;
	unsigned int i;
	bool changed;
	int ret, state;

	delay = msecs_to_jiffies(clamp(poll_interval_ms, 1000U, 60000U));
	mutex_lock(&elish->lock);
	command = elish->interfaces[ELISH_COMMAND_IF];
	if (!command)
		goto out;
	now = jiffies;
	if (time_before(now, elish->query_not_before)) {
		delay = elish->query_not_before - now;
		goto again;
	}
	spin_lock_irqsave(&elish->reply_lock, flags);
	generation = elish->generation;
	spin_unlock_irqrestore(&elish->reply_lock, flags);
	if (generation != elish->seen_generation)
		elish->gate.detach_pending = false;
	elish->seen_generation = generation;
	elish->queries++;
	hid_dbg(command->hdev, "connection query %u: requesting MCU state\n", elish->queries);
	state = elish_query(elish, command->hdev);
	spin_lock_irqsave(&elish->reply_lock, flags);
	changed = generation != elish->generation;
	spin_unlock_irqrestore(&elish->reply_lock, flags);
	if (changed) {
		/* A cover event raced the query; do not apply that stale result. */
		elish->gate.detach_pending = false;
		delay = msecs_to_jiffies(ELISH_DEBOUNCE_MS);
		goto again;
	}
	changed = elish_gate_update(&elish->gate, state, jiffies,
				    msecs_to_jiffies(ELISH_DEBOUNCE_MS));
	if (state < 0) {
		if (state != elish->last_state)
			hid_warn(command->hdev, "MCU state unknown (%d); keeping input %s\n",
				 state, elish->gate.attached ? "enabled" : "withheld");
		goto remember;
	}
	if (!state) {
		if (changed) {
			for (i = 0; i < 2; i++)
				if (elish->interfaces[i])
					elish_destroy_child(elish->interfaces[i]);
			hid_info(command->hdev, "confirmed MCU detach: input removed\n");
		} else if (!elish->gate.attached && elish->last_state != 0) {
			hid_info(command->hdev, "validated MCU disconnected: input withheld\n");
		}
		if (elish->gate.detach_pending)
			delay = msecs_to_jiffies(ELISH_DEBOUNCE_MS);
		goto remember;
	}
	if (changed)
		hid_info(command->hdev,
			 "validated MCU A2 reply: flags=0x%02x connected; enabling input\n",
			 elish->flags);
	for (i = 0; i < 2; i++) {
		if (!elish->interfaces[i])
			continue;
		ret = elish_create_child(elish->interfaces[i]);
		if (ret)
			hid_err(command->hdev, "interface %u child creation failed: %d\n",
				i, ret);
	}
remember:
	elish->last_state = state;
again:
	/* A notification already queued at a shorter delay takes precedence. */
	queue_delayed_work(system_freezable_wq, &elish->query_work, delay);
out:
	mutex_unlock(&elish->lock);
}

static struct elish_device *elish_get(struct usb_device *usb)
{
	static const u8 query[ELISH_QUERY_SIZE] = {
		0x4e, 0x31, 0x80, 0x38, 0xa1, 0x01, 0x01, 0xda,
	};
	struct elish_device *elish;

	mutex_lock(&elish_devices_lock);
	list_for_each_entry(elish, &elish_devices, node) {
		if (elish->usb == usb) {
			elish->users++;
			goto out;
		}
	}
	elish = kzalloc_obj(*elish);
	if (!elish)
		goto out;
	elish->command = kmemdup(query, sizeof(query), GFP_KERNEL);
	if (!elish->command) {
		kfree(elish);
		elish = NULL;
		goto out;
	}
	elish->usb = usb_get_dev(usb);
	elish->users = 1;
	elish->last_state = -EAGAIN;
	elish->notified_state = -EAGAIN;
	mutex_init(&elish->lock);
	spin_lock_init(&elish->reply_lock);
	init_completion(&elish->reply);
	INIT_DELAYED_WORK(&elish->query_work, elish_query_work);
	list_add(&elish->node, &elish_devices);
out:
	mutex_unlock(&elish_devices_lock);
	return elish;
}

static void elish_put(struct elish_device *elish)
{
	bool release;

	mutex_lock(&elish_devices_lock);
	release = !--elish->users;
	if (release)
		list_del(&elish->node);
	mutex_unlock(&elish_devices_lock);
	if (release) {
		cancel_delayed_work_sync(&elish->query_work);
		usb_put_dev(elish->usb);
		kfree(elish->command);
		kfree(elish);
	}
}

static int elish_raw_event(struct hid_device *hdev, struct hid_report *report,
			   u8 *data, int size)
{
	struct elish_interface *iface = hid_get_drvdata(hdev);
	struct elish_device *elish = iface->elish;
	struct hid_device *child;
	unsigned long flags;
	int state;

	if (iface->number < 2) {
		rcu_read_lock();
		child = rcu_dereference(iface->child);
		if (child)
			hid_input_report(child, report->type, data, size, 1);
		rcu_read_unlock();
		return 1;
	}
	if (report->type != HID_INPUT_REPORT)
		return 0;
	if (iface->number == ELISH_NOTIFY_IF) {
		state = elish_notification_state(data, size);
		if (state == -EPROTO || state == -EBADMSG)
			return 0;
		spin_lock_irqsave(&elish->reply_lock, flags);
		/* Ignore repeated status echoes, including any caused by a query. */
		if (elish->notified_state == state) {
			spin_unlock_irqrestore(&elish->reply_lock, flags);
			return 0;
		}
		elish->notified_state = state;
		elish->generation++;
		spin_unlock_irqrestore(&elish->reply_lock, flags);
		hid_dbg(hdev, "validated MCU notification: flags=0x%02x; scheduling query\n",
			data[9]);
		mod_delayed_work(system_freezable_wq, &elish->query_work,
				 msecs_to_jiffies(ELISH_DEBOUNCE_MS));
		return 0;
	}
	if (iface->number != ELISH_COMMAND_IF)
		return 0;
	state = elish_connection_state(data, size);
	if (state == -EPROTO || state == -EBADMSG)
		return 0;
	spin_lock_irqsave(&elish->reply_lock, flags);
	if (elish->pending) {
		elish->state = state;
		elish->flags = data[9];
		elish->pending = false;
		complete(&elish->reply);
	}
	spin_unlock_irqrestore(&elish->reply_lock, flags);
	return 0;
}

static int elish_probe(struct hid_device *hdev, const struct hid_device_id *id)
{
	static const unsigned int descriptor_sizes[] = { 117, 260, 76, 25 };
	struct usb_interface *intf = to_usb_interface(hdev->dev.parent);
	struct elish_interface *iface;
	struct elish_device *elish;
	unsigned int number = intf->cur_altsetting->desc.bInterfaceNumber;
	int ret;

	if (number >= ELISH_INTERFACES ||
	    hdev->dev_rsize != descriptor_sizes[number]) {
		hid_err(hdev, "unsupported interface %u descriptor size %u; input withheld\n",
			number, hdev->dev_rsize);
		return -ENODEV;
	}
	iface = kzalloc_obj(*iface);
	if (!iface)
		return -ENOMEM;
	elish = elish_get(interface_to_usbdev(intf));
	if (!elish) {
		kfree(iface);
		return -ENOMEM;
	}
	iface->elish = elish;
	iface->hdev = hdev;
	iface->number = number;
	hid_set_drvdata(hdev, iface);
	ret = hid_parse(hdev);
	if (ret)
		goto err_put;
	if (number < 2)
		hid_info(hdev, "interface %u: input withheld pending MCU connection\n",
			 number);
	ret = hid_hw_start(hdev, HID_CONNECT_DRIVER |
			   (number >= 2 ? HID_CONNECT_HIDRAW : 0));
	if (ret)
		goto err_put;
	if (number >= ELISH_COMMAND_IF) {
		ret = hid_hw_open(hdev);
		if (ret)
			goto err_stop;
	}
	mutex_lock(&elish->lock);
	elish->interfaces[number] = iface;
	if (number == ELISH_COMMAND_IF) {
		memset(&elish->gate, 0, sizeof(elish->gate));
		elish->last_state = -EAGAIN;
		elish->query_not_before = jiffies + msecs_to_jiffies(min(query_delay_ms, 60000U));
		mod_delayed_work(system_freezable_wq, &elish->query_work,
				 msecs_to_jiffies(min(query_delay_ms, 60000U)));
		hid_info(hdev, "MCU hotplug monitor active; recovery poll=%u ms\n",
			 clamp(poll_interval_ms, 1000U, 60000U));
	} else if (elish->gate.attached) {
		/* The input interfaces may probe after the MCU query completed. */
		mod_delayed_work(system_freezable_wq, &elish->query_work, 0);
	}
	mutex_unlock(&elish->lock);
	return 0;

err_stop:
	hid_hw_stop(hdev);
err_put:
	hid_set_drvdata(hdev, NULL);
	elish_put(elish);
	kfree(iface);
	return ret;
}

static void elish_remove(struct hid_device *hdev)
{
	struct elish_interface *iface = hid_get_drvdata(hdev);
	struct elish_device *elish = iface->elish;
	unsigned int i;

	mutex_lock(&elish->lock);
	if (iface->number == ELISH_COMMAND_IF) {
		memset(&elish->gate, 0, sizeof(elish->gate));
		for (i = 0; i < 2; i++)
			if (elish->interfaces[i])
				elish_destroy_child(elish->interfaces[i]);
	} else if (iface->number < 2) {
		elish_destroy_child(iface);
	}
	elish->interfaces[iface->number] = NULL;
	mutex_unlock(&elish->lock);
	if (iface->number == ELISH_COMMAND_IF)
		cancel_delayed_work_sync(&elish->query_work);
	if (iface->number >= ELISH_COMMAND_IF)
		hid_hw_close(hdev);
	hid_hw_stop(hdev);
	elish_put(elish);
	kfree(iface);
}

static const struct hid_device_id elish_devices_table[] = {
	{ HID_DEVICE(BUS_USB, HID_GROUP_XIAOMI_ELISH,
		     USB_VENDOR_ID_XIAOMI_PAD, USB_DEVICE_ID_XIAOMI_ELISH_KEYBOARD) },
	{ }
};
MODULE_DEVICE_TABLE(hid, elish_devices_table);

static struct hid_driver elish_driver = {
	.name = "xiaomi-elish",
	.id_table = elish_devices_table,
	.probe = elish_probe,
	.remove = elish_remove,
	.raw_event = elish_raw_event,
};
module_hid_driver(elish_driver);

MODULE_DESCRIPTION("Xiaomi Elish MCU connection-gated keyboard");
MODULE_LICENSE("GPL");
