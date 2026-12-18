#include "uart_bridge.h"
#include "app_config.h"
#include "ble_uart.h"

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>

#ifdef CONFIG_ESP_SPIRAM
#include <zephyr/multi_heap/shared_multi_heap.h>
#endif

LOG_MODULE_REGISTER(uart_bridge, LOG_LEVEL_INF);

#define UART_BRIDGE_NODE DT_NODELABEL(uart0)
#define UART_RB_SIZE CONFIG_APP_UART_RB_SIZE
#define UART_BLE_CHUNK_MAX 240
#define UART_RX_IDLE_FLUSH_MS 8

static const struct device *const uart_dev = DEVICE_DT_GET(UART_BRIDGE_NODE);

/* Fast internal SRAM ring buffers for ISR */
RING_BUF_DECLARE(uart_rx_rb, UART_RB_SIZE);
RING_BUF_DECLARE(uart_tx_rb, UART_RB_SIZE);

/* Deep PSRAM ring buffers for burst absorption */
static struct ring_buf psram_rx_rb;
static struct ring_buf psram_tx_rb;
static bool psram_rx_active;
static bool psram_tx_active;
static uint32_t psram_rb_cap;
#ifdef CONFIG_ESP_SPIRAM
static uint8_t psram_rx_buf[CONFIG_APP_UART_PSRAM_RB_SIZE]
	__attribute__((section(".ext_ram.bss")));
#endif

static K_MUTEX_DEFINE(psram_rx_lock);
static K_MUTEX_DEFINE(psram_tx_lock);

static struct k_spinlock stats_lock;
static uart_bridge_rx_cb_t app_rx_cb;
static struct uart_bridge_stats stats;
static uint32_t rx_peak_used;
static uint32_t tx_peak_used;
static struct k_work_delayable rx_flush_work;
static struct k_work tx_refill_work;
static struct k_work_q uart_wq;
K_THREAD_STACK_DEFINE(uart_wq_stack, 4096);

static void drain_sram_rx_to_psram(void)
{
	uint8_t tmp[256];

	while (true) {
		uint32_t n = ring_buf_get(&uart_rx_rb, tmp, sizeof(tmp));

		if (n == 0U) {
			break;
		}
		uint32_t put = ring_buf_put(&psram_rx_rb, tmp, n);

		if (put < n) {
			k_spinlock_key_t key = k_spin_lock(&stats_lock);

			stats.rx_drops += (n - put);
			k_spin_unlock(&stats_lock, key);
		}
	}

	uint32_t used = ring_buf_size_get(&psram_rx_rb);
	k_spinlock_key_t key = k_spin_lock(&stats_lock);

	if (used > rx_peak_used) {
		rx_peak_used = used;
	}
	k_spin_unlock(&stats_lock, key);
}

static void rx_flush_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	uint8_t buf[UART_BLE_CHUNK_MAX];
	uint32_t len;
	size_t chunk_max = ble_uart_max_payload();

	if (chunk_max == 0U || chunk_max > sizeof(buf)) {
		chunk_max = sizeof(buf);
	}

	if (psram_rx_active) {
		k_mutex_lock(&psram_rx_lock, K_FOREVER);
		drain_sram_rx_to_psram();
		while ((len = ring_buf_peek(&psram_rx_rb, buf, chunk_max)) > 0) {
			k_mutex_unlock(&psram_rx_lock);
			if (app_rx_cb) {
				int err = app_rx_cb(buf, len);

				if (err == -ENOMEM || err == -EAGAIN || err == -ENOBUFS) {
					k_work_reschedule_for_queue(&uart_wq, &rx_flush_work,
								    K_MSEC(2));
					return;
				}
				if (err == -ENOTCONN || err == -EACCES) {
					k_work_reschedule_for_queue(&uart_wq, &rx_flush_work,
								    K_MSEC(5));
					return;
				}
			}
			if (app_config_traffic_log_enabled()) {
				LOG_INF("UART0 RX -> BLE: %u B", len);
			}
			k_mutex_lock(&psram_rx_lock, K_FOREVER);
			ring_buf_get(&psram_rx_rb, buf, len);
			drain_sram_rx_to_psram();
		}
		k_mutex_unlock(&psram_rx_lock);
		return;
	}

	while ((len = ring_buf_peek(&uart_rx_rb, buf, chunk_max)) > 0) {
		if (app_rx_cb) {
			int err = app_rx_cb(buf, len);

			if (err == -ENOMEM || err == -EAGAIN || err == -ENOBUFS) {
				k_work_reschedule_for_queue(&uart_wq, &rx_flush_work, K_MSEC(2));
				return;
			}
			if (err == -ENOTCONN || err == -EACCES) {
				k_work_reschedule_for_queue(&uart_wq, &rx_flush_work, K_MSEC(5));
				return;
			}
		}
		if (app_config_traffic_log_enabled()) {
			LOG_INF("UART0 RX -> BLE: %u B", len);
		}
		ring_buf_get(&uart_rx_rb, buf, len);
	}
}

static void drain_psram_tx_to_sram(void)
{
	uint8_t tmp[256];
	bool moved = false;

	while (ring_buf_space_get(&uart_tx_rb) > 0U) {
		uint32_t space = ring_buf_space_get(&uart_tx_rb);
		uint32_t want = (space < sizeof(tmp)) ? space : sizeof(tmp);
		uint32_t got = ring_buf_get(&psram_tx_rb, tmp, want);

		if (got == 0U) {
			break;
		}
		ring_buf_put(&uart_tx_rb, tmp, got);
		moved = true;
	}

	if (moved) {
		uart_irq_tx_enable(uart_dev);
	}
}

static void tx_refill_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	if (!psram_tx_active) {
		return;
	}

	k_mutex_lock(&psram_tx_lock, K_FOREVER);
	drain_psram_tx_to_sram();
	k_mutex_unlock(&psram_tx_lock);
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
				k_spinlock_key_t key = k_spin_lock(&stats_lock);

				if (!psram_rx_active && used > rx_peak_used) {
					rx_peak_used = used;
				}
				stats.rx_bytes += put;
				if (put < (uint32_t)recv_len) {
					stats.rx_drops += ((uint32_t)recv_len - put);
				}
				k_spin_unlock(&stats_lock, key);

				if (used >= UART_BLE_CHUNK_MAX) {
					k_work_reschedule_for_queue(&uart_wq, &rx_flush_work,
								    K_NO_WAIT);
				} else {
					k_work_reschedule_for_queue(&uart_wq, &rx_flush_work,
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
					k_spinlock_key_t key = k_spin_lock(&stats_lock);

					stats.tx_bytes += (uint32_t)sent;
					k_spin_unlock(&stats_lock, key);
				}
			}

			if (psram_tx_active &&
			    ring_buf_size_get(&uart_tx_rb) < (UART_RB_SIZE / 2U)) {
				k_work_submit_to_queue(&uart_wq, &tx_refill_work);
			}

			if (ring_buf_is_empty(&uart_tx_rb)) {
				uart_irq_tx_disable(dev);
			}
		}
	}
}

static void init_psram_queues(void)
{
#ifdef CONFIG_ESP_SPIRAM
	uint32_t cap = sizeof(psram_rx_buf);

	ring_buf_init(&psram_rx_rb, cap, psram_rx_buf);
	psram_rx_active = (ring_buf_space_get(&psram_rx_rb) >= cap / 2U);

	if (psram_rx_active) {
		psram_rb_cap = cap;
		LOG_INF("UART0 PSRAM RX queue: %u B (space=%u, TX using %u B SRAM)",
			cap, ring_buf_space_get(&psram_rx_rb), UART_RB_SIZE);
	} else {
		LOG_WRN("PSRAM RX init failed (space=%u); using %u B SRAM queues",
			ring_buf_space_get(&psram_rx_rb), UART_RB_SIZE);
	}
#endif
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
	k_work_queue_init(&uart_wq);
	k_work_queue_start(&uart_wq, uart_wq_stack, K_THREAD_STACK_SIZEOF(uart_wq_stack),
			   K_PRIO_COOP(7), NULL);
	k_thread_name_set(k_work_queue_thread_get(&uart_wq), "uart_drain");
	k_work_init_delayable(&rx_flush_work, rx_flush_handler);
	k_work_init(&tx_refill_work, tx_refill_handler);
	init_psram_queues();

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

	if (psram_tx_active) {
		k_mutex_lock(&psram_tx_lock, K_FOREVER);
		uint32_t put = ring_buf_put(&psram_tx_rb, data, (uint32_t)len);
		uint32_t used = ring_buf_size_get(&psram_tx_rb);
		k_spinlock_key_t key = k_spin_lock(&stats_lock);

		if (used > tx_peak_used) {
			tx_peak_used = used;
		}
		if (put < (uint32_t)len) {
			stats.tx_drops += ((uint32_t)len - put);
		}
		k_spin_unlock(&stats_lock, key);
		drain_psram_tx_to_sram();
		k_mutex_unlock(&psram_tx_lock);

		if (put < (uint32_t)len) {
			LOG_WRN("UART0 PSRAM TX queue full, dropped %u bytes",
				(uint32_t)len - put);
		}
		if (put > 0 && app_config_traffic_log_enabled()) {
			LOG_INF("BLE -> UART0 TX: %u B", put);
		}
		return put;
	}

	k_spinlock_key_t key = k_spin_lock(&stats_lock);
	uint32_t put = ring_buf_put(&uart_tx_rb, data, (uint32_t)len);
	uint32_t used = ring_buf_size_get(&uart_tx_rb);

	if (used > tx_peak_used) {
		tx_peak_used = used;
	}

	if (put < (uint32_t)len) {
		stats.tx_drops += ((uint32_t)len - put);
	}
	k_spin_unlock(&stats_lock, key);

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
	if (!out) {
		return;
	}

	uint32_t rx_cur = 0;
	uint32_t tx_cur = 0;
	uint32_t rx_cap = psram_rx_active ? psram_rb_cap : UART_RB_SIZE;
	uint32_t tx_cap = psram_tx_active ? psram_rb_cap : UART_RB_SIZE;

	if (psram_rx_active) {
		k_mutex_lock(&psram_rx_lock, K_FOREVER);
		rx_cur = ring_buf_size_get(&psram_rx_rb);
		k_mutex_unlock(&psram_rx_lock);
	}
	if (psram_tx_active) {
		k_mutex_lock(&psram_tx_lock, K_FOREVER);
		tx_cur = ring_buf_size_get(&psram_tx_rb);
		k_mutex_unlock(&psram_tx_lock);
	}

	k_spinlock_key_t key = k_spin_lock(&stats_lock);

	if (!psram_rx_active) {
		rx_cur = ring_buf_size_get(&uart_rx_rb);
	}
	if (!psram_tx_active) {
		tx_cur = ring_buf_size_get(&uart_tx_rb);
	}

	uint32_t rx_max = (rx_peak_used > rx_cur) ? rx_peak_used : rx_cur;
	uint32_t tx_max = (tx_peak_used > tx_cur) ? tx_peak_used : tx_cur;

	rx_peak_used = rx_cur;
	tx_peak_used = tx_cur;

	*out = stats;
	k_spin_unlock(&stats_lock, key);

	out->rx_buf_pct = (uint8_t)(((uint64_t)rx_max * 100ULL) / rx_cap);
	out->tx_buf_pct = (uint8_t)(((uint64_t)tx_max * 100ULL) / tx_cap);
}

size_t uart_bridge_tx_space(void)
{
	if (psram_tx_active) {
		k_mutex_lock(&psram_tx_lock, K_FOREVER);
		uint32_t space = ring_buf_space_get(&psram_tx_rb);

		k_mutex_unlock(&psram_tx_lock);
		return (size_t)space;
	}

	k_spinlock_key_t key = k_spin_lock(&stats_lock);
	uint32_t space = ring_buf_space_get(&uart_tx_rb);

	k_spin_unlock(&stats_lock, key);
	return (size_t)space;
}
