#include "uart_bridge.h"
#include "app_config.h"
#include "ble_uart.h"

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>

LOG_MODULE_REGISTER(uart_bridge, LOG_LEVEL_INF);

#define UART_BRIDGE_NODE DT_NODELABEL(uart0)
#define UART_RB_SIZE CONFIG_APP_UART_RB_SIZE
#define UART_BLE_CHUNK_MAX 240
#define UART_RX_IDLE_FLUSH_MS 8

static const struct device *const uart_dev = DEVICE_DT_GET(UART_BRIDGE_NODE);

RING_BUF_DECLARE(uart_rx_rb, UART_RB_SIZE);
RING_BUF_DECLARE(uart_tx_rb, UART_RB_SIZE);

static uart_bridge_rx_cb_t app_rx_cb;
static struct uart_bridge_stats stats;
static uint32_t rx_peak_used;
static uint32_t tx_peak_used;
static struct k_work_delayable rx_flush_work;

static void rx_flush_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	uint8_t buf[UART_BLE_CHUNK_MAX];
	uint32_t len;
	size_t chunk_max = ble_uart_max_payload();

	if (chunk_max == 0U || chunk_max > sizeof(buf)) {
		chunk_max = sizeof(buf);
	}

	while ((len = ring_buf_peek(&uart_rx_rb, buf, chunk_max)) > 0) {
		if (app_rx_cb) {
			int err = app_rx_cb(buf, len);

			if (err == -ENOMEM || err == -EAGAIN || err == -ENOBUFS) {
				k_work_reschedule(&rx_flush_work, K_MSEC(2));
				return;
			}
		}
		if (app_config_traffic_log_enabled()) {
			LOG_INF("UART0 RX -> BLE: %u B", len);
		}
		ring_buf_get(&uart_rx_rb, buf, len);
	}
}

static void uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	uart_irq_update(dev);
	while (uart_irq_is_pending(dev)) {
		if (uart_irq_rx_ready(dev)) {
			uint8_t buf[64];
			int recv_len = uart_fifo_read(dev, buf, sizeof(buf));

			if (recv_len > 0) {
				uint32_t put = ring_buf_put(&uart_rx_rb, buf, (uint32_t)recv_len);
				uint32_t used = ring_buf_size_get(&uart_rx_rb);

				if (used > rx_peak_used) {
					rx_peak_used = used;
				}
				stats.rx_bytes += put;
				if (put < (uint32_t)recv_len) {
					stats.rx_drops += ((uint32_t)recv_len - put);
				}

				if (used >= UART_BLE_CHUNK_MAX) {
					k_work_reschedule(&rx_flush_work, K_NO_WAIT);
				} else {
					k_work_reschedule(&rx_flush_work,
							  K_MSEC(UART_RX_IDLE_FLUSH_MS));
				}
			}
		}

		if (uart_irq_tx_ready(dev)) {
			uint8_t buf[64];
			uint32_t len = ring_buf_peek(&uart_tx_rb, buf, sizeof(buf));

			if (len > 0) {
				int sent = uart_fifo_fill(dev, buf, len);

				if (sent > 0) {
					ring_buf_get(&uart_tx_rb, buf, (uint32_t)sent);
					stats.tx_bytes += (uint32_t)sent;
				}
			}

			if (ring_buf_is_empty(&uart_tx_rb)) {
				uart_irq_tx_disable(dev);
			}
		}
	}
}

int uart_bridge_init(uint32_t baudrate, uart_bridge_rx_cb_t rx_cb)
{
	struct uart_config cfg;
	int err;

	if (!device_is_ready(uart_dev)) {
		LOG_ERR("Hardware UART0 device is not ready");
		return -ENODEV;
	}

	err = uart_config_get(uart_dev, &cfg);
	if (err == 0) {
		cfg.baudrate = baudrate;
		err = uart_configure(uart_dev, &cfg);
		if (err) {
			LOG_WRN("uart_configure(%u) returned %d, keeping DTS default",
				baudrate, err);
		}
	}

	app_rx_cb = rx_cb;
	k_work_init_delayable(&rx_flush_work, rx_flush_handler);

	uart_irq_callback_user_data_set(uart_dev, uart_isr, NULL);
	uart_irq_rx_enable(uart_dev);

	LOG_INF("UART0 bridge initialized at %u baud", baudrate);
	return 0;
}

int uart_bridge_set_baudrate(uint32_t baudrate)
{
	struct uart_config cfg;
	int err;

	if (!device_is_ready(uart_dev)) {
		return -ENODEV;
	}

	err = uart_config_get(uart_dev, &cfg);
	if (err) {
		return err;
	}

	cfg.baudrate = baudrate;
	err = uart_configure(uart_dev, &cfg);
	if (err) {
		LOG_ERR("uart_configure(%u) failed: %d", baudrate, err);
		return err;
	}

	LOG_INF("UART0 baud rate updated to %u", baudrate);
	return 0;
}

size_t uart_bridge_write(const uint8_t *data, size_t len)
{
	if (!data || len == 0) {
		return 0;
	}

	unsigned int key = irq_lock();
	uint32_t put = ring_buf_put(&uart_tx_rb, data, (uint32_t)len);
	uint32_t used = ring_buf_size_get(&uart_tx_rb);

	if (used > tx_peak_used) {
		tx_peak_used = used;
	}

	if (put < (uint32_t)len) {
		stats.tx_drops += ((uint32_t)len - put);
	}
	irq_unlock(key);

	if (put < (uint32_t)len) {
		LOG_WRN("UART0 TX ring buffer full, dropped %u bytes", (uint32_t)len - put);
	}

	if (put > 0) {
		if (app_config_traffic_log_enabled()) {
			LOG_INF("BLE -> UART0 TX: %u B", put);
		}
		uart_irq_tx_enable(uart_dev);
	}

	return put;
}

void uart_bridge_get_stats(struct uart_bridge_stats *out)
{
	if (out) {
		unsigned int key = irq_lock();
		uint32_t rx_cur = ring_buf_size_get(&uart_rx_rb);
		uint32_t tx_cur = ring_buf_size_get(&uart_tx_rb);
		uint32_t rx_max = (rx_peak_used > rx_cur) ? rx_peak_used : rx_cur;
		uint32_t tx_max = (tx_peak_used > tx_cur) ? tx_peak_used : tx_cur;

		rx_peak_used = rx_cur;
		tx_peak_used = tx_cur;

		*out = stats;
		irq_unlock(key);

		out->rx_buf_pct = (uint8_t)((rx_max * 100U) / UART_RB_SIZE);
		out->tx_buf_pct = (uint8_t)((tx_max * 100U) / UART_RB_SIZE);
	}
}
