#include "switch_input.h"

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(switch_input, LOG_LEVEL_INF);

#define SW_DEBOUNCE_MS 30
#define SW_REPEAT_INITIAL_MS 400
#define SW_REPEAT_PERIOD_MS 150
#define SW_LONG_PRESS_MS 1200

static const struct gpio_dt_spec sw_left = GPIO_DT_SPEC_GET(DT_ALIAS(sw_left), gpios);
static const struct gpio_dt_spec sw_right = GPIO_DT_SPEC_GET(DT_ALIAS(sw_right), gpios);
static const struct gpio_dt_spec sw_push = GPIO_DT_SPEC_GET(DT_ALIAS(sw_push), gpios);

static struct gpio_callback left_cb_data;
static struct gpio_callback right_cb_data;
static struct gpio_callback push_cb_data;

/*
 * Menu actions redraw the LCD, write flash and may sleep before a reboot, so
 * they run below the radio instead of on the system workqueue.
 */
#define UI_WQ_PRIO K_PRIO_PREEMPT(6)
static struct k_work_q ui_wq;
static K_THREAD_STACK_DEFINE(ui_wq_stack, 4096);

static switch_event_cb_t event_cb;
static struct k_work_delayable left_work;
static struct k_work_delayable right_work;
static struct k_work_delayable push_long_work;
static struct k_work_delayable push_deb_work;
static int64_t push_down_ms;
static bool push_long_fired;

static void left_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (gpio_pin_get_dt(&sw_left) > 0) {
		if (event_cb) {
			event_cb(SWITCH_EVT_LEFT);
		}
		k_work_reschedule_for_queue(&ui_wq, &left_work, K_MSEC(SW_REPEAT_PERIOD_MS));
	}
}

static void right_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (gpio_pin_get_dt(&sw_right) > 0) {
		if (event_cb) {
			event_cb(SWITCH_EVT_RIGHT);
		}
		k_work_reschedule_for_queue(&ui_wq, &right_work, K_MSEC(SW_REPEAT_PERIOD_MS));
	}
}

static void push_long_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (gpio_pin_get_dt(&sw_push) > 0 && !push_long_fired) {
		push_long_fired = true;
		if (event_cb) {
			event_cb(SWITCH_EVT_PUSH_LONG);
		}
	}
}

static void push_deb_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	int val = gpio_pin_get_dt(&sw_push);

	if (val > 0) {
		if (push_down_ms == 0) {
			push_down_ms = k_uptime_get();
			push_long_fired = false;
			k_work_reschedule_for_queue(&ui_wq, &push_long_work, K_MSEC(SW_LONG_PRESS_MS));
		}
	} else {
		k_work_cancel_delayable(&push_long_work);
		if (push_down_ms > 0) {
			int64_t held = k_uptime_get() - push_down_ms;

			push_down_ms = 0;
			if (!push_long_fired && held >= SW_DEBOUNCE_MS) {
				if (event_cb) {
					event_cb(SWITCH_EVT_PUSH_SHORT);
				}
			}
		}
	}
}

static void left_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	if (gpio_pin_get_dt(&sw_left) > 0) {
		k_work_reschedule_for_queue(&ui_wq, &left_work, K_MSEC(SW_DEBOUNCE_MS));
	} else {
		k_work_cancel_delayable(&left_work);
	}
}

static void right_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	if (gpio_pin_get_dt(&sw_right) > 0) {
		k_work_reschedule_for_queue(&ui_wq, &right_work, K_MSEC(SW_DEBOUNCE_MS));
	} else {
		k_work_cancel_delayable(&right_work);
	}
}

static void push_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);
	k_work_reschedule_for_queue(&ui_wq, &push_deb_work, K_MSEC(SW_DEBOUNCE_MS));
}

static int init_one_pin(const struct gpio_dt_spec *spec, struct gpio_callback *cb_data,
			gpio_callback_handler_t handler)
{
	int err;

	if (!gpio_is_ready_dt(spec)) {
		return -ENODEV;
	}
	err = gpio_pin_configure_dt(spec, GPIO_INPUT);
	if (err) {
		return err;
	}
	err = gpio_pin_interrupt_configure_dt(spec, GPIO_INT_EDGE_BOTH);
	if (err) {
		return err;
	}
	gpio_init_callback(cb_data, handler, BIT(spec->pin));
	gpio_add_callback(spec->port, cb_data);
	return 0;
}

int switch_input_init(switch_event_cb_t cb)
{
	event_cb = cb;
	k_work_queue_init(&ui_wq);
	k_work_queue_start(&ui_wq, ui_wq_stack, K_THREAD_STACK_SIZEOF(ui_wq_stack),
			   UI_WQ_PRIO, NULL);
	k_thread_name_set(k_work_queue_thread_get(&ui_wq), "ui");
	k_work_init_delayable(&left_work, left_work_handler);
	k_work_init_delayable(&right_work, right_work_handler);
	k_work_init_delayable(&push_long_work, push_long_handler);
	k_work_init_delayable(&push_deb_work, push_deb_handler);

	int err = init_one_pin(&sw_left, &left_cb_data, left_isr);

	if (err) {
		LOG_ERR("sw_left init failed: %d", err);
		return err;
	}
	err = init_one_pin(&sw_right, &right_cb_data, right_isr);
	if (err) {
		LOG_ERR("sw_right init failed: %d", err);
		return err;
	}
	err = init_one_pin(&sw_push, &push_cb_data, push_isr);
	if (err) {
		LOG_ERR("sw_push init failed: %d", err);
		return err;
	}

	LOG_INF("Wheel initialized (Left=GPIO%u, Right=GPIO%u, Push=GPIO%u)",
		sw_left.pin, sw_right.pin, sw_push.pin);
	return 0;
}

void switch_input_submit(struct k_work *work)
{
	k_work_submit_to_queue(&ui_wq, work);
}
