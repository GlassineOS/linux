// SPDX-License-Identifier: GPL-2.0-only
/*
 * Raises the lowest CPU frequency for a moment when a person touches the screen or
 * presses a key, so that the answer isn't worked out at the lowest clock until the
 * governor has seen the load.
 *
 * Off until freq_khz is set: /sys/module/cpufreq_input_boost/parameters/.
 */
#include <linux/cpufreq.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

static unsigned int freq_khz;
module_param(freq_khz, uint, 0644);
MODULE_PARM_DESC(freq_khz, "lowest frequency during the boost, 0: no boost");

static unsigned int ms = 300;
module_param(ms, uint, 0644);
MODULE_PARM_DESC(ms, "how long the boost lasts after the last input");

static DEFINE_MUTEX(lock);		/* policy, req */
static struct cpufreq_policy *policy;
static struct freq_qos_request req;
static unsigned long until;		/* jiffies */
/* jiffies: a touch reports far more often */
static unsigned long next_kick = INITIAL_JIFFIES;

static void boost_off(struct work_struct *work);
static DECLARE_DELAYED_WORK(off_work, boost_off);

static void boost_set(s32 khz)
{
	mutex_lock(&lock);
	if (policy)
		freq_qos_update_request(&req, khz);
	mutex_unlock(&lock);
}

static void boost_off(struct work_struct *work)
{
	unsigned long end = READ_ONCE(until);

	if (time_before(jiffies, end))
		mod_delayed_work(system_highpri_wq, &off_work, end - jiffies);
	else
		boost_set(FREQ_QOS_MIN_DEFAULT_VALUE);
}

static void boost_on(struct work_struct *work)
{
	unsigned int khz = READ_ONCE(freq_khz);

	if (!khz)
		return;
	boost_set(khz);
	mod_delayed_work(system_highpri_wq, &off_work, msecs_to_jiffies(READ_ONCE(ms)));
}
static DECLARE_WORK(on_work, boost_on);

static void boost_event(struct input_handle *handle, unsigned int type,
			unsigned int code, int value)
{
	if (!READ_ONCE(freq_khz) || (type != EV_ABS && type != EV_KEY))
		return;
	WRITE_ONCE(until, jiffies + msecs_to_jiffies(READ_ONCE(ms)));
	if (time_before(jiffies, READ_ONCE(next_kick)))
		return;
	WRITE_ONCE(next_kick, jiffies + msecs_to_jiffies(READ_ONCE(ms) / 2));
	queue_work(system_highpri_wq, &on_work);
}

static int boost_connect(struct input_handler *handler, struct input_dev *dev,
			 const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = "cpufreq-input-boost";

	ret = input_register_handle(handle);
	if (ret)
		goto free;
	ret = input_open_device(handle);
	if (ret)
		goto unregister;
	return 0;

unregister:
	input_unregister_handle(handle);
free:
	kfree(handle);
	return ret;
}

static void boost_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id boost_ids[] = {
	{	/* a touch screen or a pen */
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_KEYBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.keybit = { [BIT_WORD(BTN_TOUCH)] = BIT_MASK(BTN_TOUCH) },
	},
	{	/* keys, not switches such as a cover */
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) },
	},
	{ }
};

static struct input_handler boost_handler = {
	.event = boost_event,
	.connect = boost_connect,
	.disconnect = boost_disconnect,
	.name = "cpufreq-input-boost",
	.passive_observer = true,	/* never what keeps a device running */
	.id_table = boost_ids,
};

static int boost_policy(struct notifier_block *nb, unsigned long event, void *data)
{
	struct cpufreq_policy *p = data;

	mutex_lock(&lock);
	if (event == CPUFREQ_CREATE_POLICY && !policy) {
		if (freq_qos_add_request(&p->constraints, &req, FREQ_QOS_MIN,
					 FREQ_QOS_MIN_DEFAULT_VALUE) >= 0)
			policy = p;
	} else if (event == CPUFREQ_REMOVE_POLICY && policy == p) {
		freq_qos_remove_request(&req);
		policy = NULL;
	}
	mutex_unlock(&lock);
	return NOTIFY_OK;
}

static struct notifier_block boost_nb = { .notifier_call = boost_policy };

/* built in, before the drivers that make the policies: it hears of the first one */
static int __init boost_init(void)
{
	int ret;

	ret = cpufreq_register_notifier(&boost_nb, CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return ret;
	ret = input_register_handler(&boost_handler);
	if (ret)
		cpufreq_unregister_notifier(&boost_nb, CPUFREQ_POLICY_NOTIFIER);
	return ret;
}
subsys_initcall_sync(boost_init);

MODULE_DESCRIPTION("CPU frequency boost on input");
MODULE_LICENSE("GPL");
