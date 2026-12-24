#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log_backend.h>
#include <zephyr/logging/log_backend_std.h>
#include <zephyr/logging/log_output.h>

static const struct device *const uart0_dev = DEVICE_DT_GET(DT_NODELABEL(uart0));
static uint8_t uart0_log_buf[128];
static uint32_t log_format_current = LOG_OUTPUT_TEXT;
static bool panic_mode;

static int char_out(uint8_t *data, size_t length, void *ctx)
{
	ARG_UNUSED(ctx);

	if (!device_is_ready(uart0_dev)) {
		return (int)length;
	}

	for (size_t i = 0; i < length; i++) {
		uart_poll_out(uart0_dev, data[i]);
	}
	return (int)length;
}

LOG_OUTPUT_DEFINE(log_output_uart0, char_out, uart0_log_buf, sizeof(uart0_log_buf));

static void process(const struct log_backend *const backend,
		    union log_msg_generic *msg)
{
	ARG_UNUSED(backend);

	if (!device_is_ready(uart0_dev)) {
		return;
	}

	uint32_t flags = log_backend_std_get_flags();

	log_output_msg_process(&log_output_uart0, &msg->log, flags);
}

static int format_set(const struct log_backend *const backend, uint32_t log_type)
{
	ARG_UNUSED(backend);
	log_format_current = log_type;
	return 0;
}

static void init(const struct log_backend *const backend)
{
	ARG_UNUSED(backend);
}

static void panic(const struct log_backend *const backend)
{
	ARG_UNUSED(backend);
	panic_mode = true;
	log_backend_std_panic(&log_output_uart0);
}

static void dropped(const struct log_backend *const backend, uint32_t cnt)
{
	ARG_UNUSED(backend);
	if (!panic_mode) {
		log_backend_std_dropped(&log_output_uart0, cnt);
	}
}

static const struct log_backend_api uart0_log_backend_api = {
	.process = process,
	.dropped = dropped,
	.panic = panic,
	.init = init,
	.format_set = format_set,
};

LOG_BACKEND_DEFINE(uart0_log_backend, uart0_log_backend_api, true);
