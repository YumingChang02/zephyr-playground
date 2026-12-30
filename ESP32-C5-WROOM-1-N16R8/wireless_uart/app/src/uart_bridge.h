#ifndef UART_BRIDGE_H_
#define UART_BRIDGE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef int (*uart_bridge_rx_cb_t)(const uint8_t *data, size_t len);

struct uart_bridge_stats {
	uint32_t rx_bytes;
	uint32_t tx_bytes;
	uint32_t rx_drops;
	uint32_t tx_drops;
	uint32_t rx_overruns; /* times the hardware RX FIFO overflowed, losing bytes */
	uint32_t rx_line_errs; /* framing/break/parity errors: noise, wiring or wrong baud */
	uint8_t rx_buf_pct;
	uint8_t tx_buf_pct;
};

/**
 * @brief Initialize hardware UART1 (GPIO 11/12) for wireless bridging.
 *
 * @param baudrate UART baud rate (e.g. 115200).
 * @param flow_ctrl Use RTS/CTS (off unless the target drives CTS).
 * @param rx_cb Callback invoked from system workqueue when RX data is ready to send over BLE.
 * @return 0 on success, negative errno on failure.
 */
int uart_bridge_init(uint32_t baudrate, bool flow_ctrl, uart_bridge_rx_cb_t rx_cb);

/**
 * @brief Dynamically update hardware UART1 baud rate at runtime.
 */
int uart_bridge_set_baudrate(uint32_t baudrate);

/**
 * @brief Connect UART1 TX to RX inside the chip, ignoring the RX pin (link tests).
 */
void uart_bridge_set_loopback(bool enable);
bool uart_bridge_get_loopback(void);

/** Longest UART1 RX filter: must stay well under one bit (500 ns at 2 Mbaud). */
#define UART_BRIDGE_FILTER_MAX_NS 300U

/**
 * @brief Ignore pulses on UART1 RX shorter than this many ns; 0 turns the filter off.
 */
int uart_bridge_set_filter(uint32_t ns);
uint32_t uart_bridge_get_filter(void);

/**
 * @brief Drop everything received while on: the RX pin is noise when H1 power switches.
 */
void uart_bridge_mute_rx(bool mute);

/**
 * @brief Use RTS/CTS. Without a partner driving CTS nothing is sent.
 */
int uart_bridge_set_flow_ctrl(bool enable);

/**
 * @brief Queue bytes received from BLE to be transmitted on hardware UART1.
 *
 * @param data Pointer to payload bytes.
 * @param len Number of bytes to transmit.
 * @return Number of bytes queued.
 */
size_t uart_bridge_write(const uint8_t *data, size_t len);

/**
 * @brief Get UART bridge traffic statistics.
 */
void uart_bridge_get_stats(struct uart_bridge_stats *out);

/**
 * @brief Return available free space (bytes) in the hardware UART1 TX queue.
 */
size_t uart_bridge_tx_space(void);

#endif /* UART_BRIDGE_H_ */
