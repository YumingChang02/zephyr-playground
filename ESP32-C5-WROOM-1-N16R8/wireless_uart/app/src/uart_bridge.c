#include "uart_bridge.h"
#include "app_config.h"
#include "app_mem.h"
#include "ble_uart.h"
#include "espnow_uart.h"

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>

#include <esp_clk_tree.h>
#include <hal/uart_ll.h>

#ifdef CONFIG_ESP_SPIRAM
#include <zephyr/multi_heap/shared_multi_heap.h>
#endif

LOG_MODULE_REGISTER(uart_bridge, LOG_LEVEL_INF);

#define UART_BRIDGE_NODE DT_ALIAS(wuart_uart)
#define UART_RB_SIZE CONFIG_APP_UART_RB_SIZE
#define UART_BLE_CHUNK_MAX 240
#define UART_RX_IDLE_FLUSH_MS 8
#define UART_RX_BUSY_RETRY_MS 2
#define UART_RX_NOLINK_RETRY_MS 5
#define UART_RTS_LEVEL 100 /* of 128 bytes */
/*
 * The free space the chip reports can lag behind what was just written, and
 * bytes written to a full TX FIFO vanish without an error. So refill only when
 * few bytes are left, and leave room for a second refill based on a stale count.
 */
#define UART_TX_REFILL_LEVEL CONFIG_UART_ESP32_TX_FIFO_THRESH
#define UART_TX_REFILL_MAX 48
BUILD_ASSERT(UART_TX_REFILL_LEVEL + 2 * UART_TX_REFILL_MAX <= SOC_UART_FIFO_LEN);

static const struct device *const uart_dev = DEVICE_DT_GET(UART_BRIDGE_NODE);

/* RX stays in fast internal SRAM; TX has no deadline and lives in PSRAM */
RING_BUF_DECLARE(uart_rx_rb, UART_RB_SIZE);
static APP_PSRAM_BSS uint8_t uart_tx_buf[UART_RB_SIZE];
static struct ring_buf uart_tx_rb = RING_BUF_INIT(uart_tx_buf, UART_RB_SIZE);

/* Deep PSRAM ring buffer for RX burst absorption */
static struct ring_buf psram_rx_rb;
static bool psram_rx_active;
static uint32_t psram_rb_cap;
#ifdef CONFIG_ESP_SPIRAM
static uint8_t psram_rx_buf[CONFIG_APP_UART_PSRAM_RB_SIZE]
	__attribute__((section(".ext_ram_noinit.uart_rx"))); /* clearing 8 MB would delay boot */
#endif

static K_MUTEX_DEFINE(psram_rx_lock);

static struct k_spinlock stats_lock;
static uint32_t filter_ns;
static bool flow_on;
static atomic_t rx_muted;
static uart_bridge_rx_cb_t app_rx_cb;
static struct uart_bridge_stats stats;
static uint32_t rx_peak_used;
static uint32_t tx_peak_used;
static struct k_work_delayable rx_flush_work;
/* Radio refused data: a retry is due, the ISR must not push it back */
static atomic_t rx_backlogged;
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

/* Hand one chunk to the radio; on backpressure schedule a retry and return false */
static bool forward_chunk(const uint8_t *buf, uint32_t len)
{
	int err = app_rx_cb ? app_rx_cb(buf, len) : 0;
	uint32_t retry_ms = 0;

	if (err == -ENOMEM || err == -EAGAIN || err == -ENOBUFS) {
		retry_ms = UART_RX_BUSY_RETRY_MS;
	} else if (err == -ENOTCONN || err == -EACCES) {
		retry_ms = UART_RX_NOLINK_RETRY_MS;
	}
	if (retry_ms != 0U) {
		atomic_set(&rx_backlogged, 1);
		k_work_reschedule_for_queue(&uart_wq, &rx_flush_work, K_MSEC(retry_ms));
		return false;
	}

	if (app_config_traffic_log_enabled()) {
		LOG_INF("UART1 RX -> radio: %u B", len);
	}
	return true;
}

static void rx_flush_handler(struct k_work *work)
{
	ARG_UNUSED(work);

	atomic_set(&rx_backlogged, 0);

	struct app_config_data cfg;
	uint8_t buf[UART_BLE_CHUNK_MAX];
	uint32_t len;

	app_config_get(&cfg);
	size_t chunk_max = (cfg.transport == APP_TRANSPORT_ESPNOW)
				   ? espnow_uart_max_payload()
				   : ble_uart_max_payload();

	if (chunk_max == 0U || chunk_max > sizeof(buf)) {
		chunk_max = sizeof(buf);
	}

	if (psram_rx_active) {
		k_mutex_lock(&psram_rx_lock, K_FOREVER);
		drain_sram_rx_to_psram();
		while ((len = ring_buf_peek(&psram_rx_rb, buf, chunk_max)) > 0) {
			k_mutex_unlock(&psram_rx_lock);
			if (!forward_chunk(buf, len)) {
				return;
			}
			k_mutex_lock(&psram_rx_lock, K_FOREVER);
			ring_buf_get(&psram_rx_rb, buf, len);
			drain_sram_rx_to_psram();
		}
		k_mutex_unlock(&psram_rx_lock);
		return;
	}

	while ((len = ring_buf_peek(&uart_rx_rb, buf, chunk_max)) > 0) {
		if (!forward_chunk(buf, len)) {
			return;
		}
		ring_buf_get(&uart_rx_rb, buf, len);
	}
}

static void uart_isr_errors(const struct device *dev)
{
	/* Also clears the flags, which otherwise keep the IRQ pending */
	int line_err = uart_err_check(dev);

	if (line_err <= 0) {
		return;
	}

	k_spinlock_key_t key = k_spin_lock(&stats_lock);

	if (line_err & UART_ERROR_OVERRUN) {
		stats.rx_overruns++;
	}
	if (line_err & (UART_ERROR_FRAMING | UART_ERROR_PARITY | UART_BREAK)) {
		stats.rx_line_errs++;
	}
	k_spin_unlock(&stats_lock, key);
}

/* At most one refill per interrupt, see UART_TX_REFILL_MAX */
static void uart_isr_tx(const struct device *dev)
{
	uint8_t buf[UART_TX_REFILL_MAX];

	if (!uart_irq_tx_ready(dev) ||
	    uart_ll_get_txfifo_len(UART_LL_GET_HW(1)) < SOC_UART_FIFO_LEN - UART_TX_REFILL_LEVEL) {
		return;
	}

	uint32_t len = ring_buf_peek(&uart_tx_rb, buf, sizeof(buf));

	if (len > 0U) {
		int sent = uart_fifo_fill(dev, buf, len);

		if (sent > 0) {
			ring_buf_get(&uart_tx_rb, buf, (uint32_t)sent);
			k_spinlock_key_t key = k_spin_lock(&stats_lock);

			stats.tx_bytes += (uint32_t)sent;
			k_spin_unlock(&stats_lock, key);
		}
	}

	if (ring_buf_is_empty(&uart_tx_rb)) {
		uart_irq_tx_disable(dev);
	}
}

static void uart_isr_rx(const struct device *dev)
{
	uint8_t buf[64];
	int recv_len = uart_fifo_read(dev, buf, sizeof(buf));

	if (recv_len <= 0 || atomic_get(&rx_muted)) {
		return;
	}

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

	if (atomic_get(&rx_backlogged)) {
		/* No-op while the retry is already pending */
		k_work_schedule_for_queue(&uart_wq, &rx_flush_work, K_MSEC(UART_RX_BUSY_RETRY_MS));
	} else if (used >= UART_BLE_CHUNK_MAX) {
		k_work_reschedule_for_queue(&uart_wq, &rx_flush_work, K_NO_WAIT);
	} else {
		k_work_reschedule_for_queue(&uart_wq, &rx_flush_work,
					    K_MSEC(UART_RX_IDLE_FLUSH_MS));
	}
}

static void uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);

	uart_irq_update(dev);
	uart_isr_errors(dev);
	uart_isr_tx(dev);
	while (uart_irq_rx_ready(dev)) {
		uart_isr_rx(dev);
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
		LOG_INF("UART1 PSRAM RX queue: %u B (space=%u, TX using %u B SRAM)",
			cap, ring_buf_space_get(&psram_rx_rb), UART_RB_SIZE);
	} else {
		LOG_WRN("PSRAM RX init failed (space=%u); using %u B SRAM queues",
			ring_buf_space_get(&psram_rx_rb), UART_RB_SIZE);
	}
#endif
}

/* The driver asks the peer to stop at 10 bytes, long before the FIFO is read */
static int apply_config(struct uart_config *cfg)
{
	cfg->flow_ctrl = flow_on ? UART_CFG_FLOW_CTRL_RTS_CTS : UART_CFG_FLOW_CTRL_NONE;

	int err = uart_configure(uart_dev, cfg);

	if (err == 0 && flow_on) {
		unsigned int key = irq_lock();

		uart_ll_set_hw_flow_ctrl(UART_LL_GET_HW(1), UART_HW_FLOWCTRL_CTS_RTS,
					 UART_RTS_LEVEL);
		irq_unlock(key);
	}
	return err;
}

int uart_bridge_init(uint32_t baudrate, bool flow_ctrl, uart_bridge_rx_cb_t rx_cb)
{
	struct uart_config cfg;
	int err;

	if (!device_is_ready(uart_dev)) {
		LOG_ERR("Hardware UART1 device is not ready");
		return -ENODEV;
	}

	err = uart_config_get(uart_dev, &cfg);
	if (err == 0) {
		cfg.baudrate = baudrate;
		flow_on = flow_ctrl;
		err = apply_config(&cfg);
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
	init_psram_queues();

	uart_irq_callback_user_data_set(uart_dev, uart_isr, NULL);
	uart_irq_err_enable(uart_dev);
	uart_irq_rx_enable(uart_dev);

	LOG_INF("UART1 bridge initialized at %u baud", baudrate);
	return 0;
}

/* Set the glitch filter length, which the chip counts in cycles of the UART clock */
static void apply_filter(void)
{
	uart_dev_t *hw = UART_LL_GET_HW(1);
	uint32_t sclk_hz = 0;

	esp_clk_tree_src_get_freq_hz((soc_module_clk_t)UART_SCLK_DEFAULT,
				     ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &sclk_hz);

	unsigned int key = irq_lock();

	uart_ll_set_glitch_filt_thrd(hw, filter_ns, sclk_hz);
	uart_ll_enable_glitch_filt(hw, filter_ns > 0U);
	irq_unlock(key);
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
	err = apply_config(&cfg);
	if (err) {
		LOG_ERR("uart_configure(%u) failed: %d", baudrate, err);
		return err;
	}

	/* The baud rate can change the clock divider the filter counts in */
	apply_filter();
	LOG_INF("UART1 baud rate updated to %u", baudrate);
	return 0;
}

void uart_bridge_mute_rx(bool mute)
{
	atomic_set(&rx_muted, mute ? 1 : 0);
}

int uart_bridge_set_flow_ctrl(bool enable)
{
	struct uart_config cfg;
	int err = uart_config_get(uart_dev, &cfg);

	if (err) {
		return err;
	}
	flow_on = enable;
	err = apply_config(&cfg);
	apply_filter();
	return err;
}

void uart_bridge_set_loopback(bool enable)
{
	unsigned int key = irq_lock();

	uart_ll_set_loop_back(UART_LL_GET_HW(1), enable);
	irq_unlock(key);
}

bool uart_bridge_get_loopback(void)
{
	return UART_LL_GET_HW(1)->conf0_sync.loopback != 0U;
}

int uart_bridge_set_filter(uint32_t ns)
{
	if (ns > UART_BRIDGE_FILTER_MAX_NS) {
		return -EINVAL;
	}
	filter_ns = ns;
	apply_filter();
	return 0;
}

uint32_t uart_bridge_get_filter(void)
{
	return filter_ns;
}

size_t uart_bridge_write(const uint8_t *data, size_t len)
{
	if (!data || len == 0) {
		return 0;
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
		LOG_WRN("UART1 TX ring buffer full, dropped %u bytes", (uint32_t)len - put);
	}

	if (put > 0) {
		if (app_config_traffic_log_enabled()) {
			LOG_INF("Radio -> UART1 TX: %u B", put);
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

	if (psram_rx_active) {
		k_mutex_lock(&psram_rx_lock, K_FOREVER);
		rx_cur = ring_buf_size_get(&psram_rx_rb);
		k_mutex_unlock(&psram_rx_lock);
	}
	k_spinlock_key_t key = k_spin_lock(&stats_lock);

	if (!psram_rx_active) {
		rx_cur = ring_buf_size_get(&uart_rx_rb);
	}
	tx_cur = ring_buf_size_get(&uart_tx_rb);

	uint32_t rx_max = (rx_peak_used > rx_cur) ? rx_peak_used : rx_cur;
	uint32_t tx_max = (tx_peak_used > tx_cur) ? tx_peak_used : tx_cur;

	rx_peak_used = rx_cur;
	tx_peak_used = tx_cur;

	*out = stats;
	k_spin_unlock(&stats_lock, key);

	out->rx_buf_pct = (uint8_t)(((uint64_t)rx_max * 100ULL) / rx_cap);
	out->tx_buf_pct = (uint8_t)(((uint64_t)tx_max * 100ULL) / UART_RB_SIZE);
}

size_t uart_bridge_tx_space(void)
{
	k_spinlock_key_t key = k_spin_lock(&stats_lock);
	uint32_t space = ring_buf_space_get(&uart_tx_rb);

	k_spin_unlock(&stats_lock, key);
	return (size_t)space;
}
