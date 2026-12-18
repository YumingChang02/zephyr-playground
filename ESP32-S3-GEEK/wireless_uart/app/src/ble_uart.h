#ifndef BLE_UART_H_
#define BLE_UART_H_

#include "app_config.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*ble_uart_rx_cb_t)(const uint8_t *data, size_t len);

struct ble_uart_status {
	enum app_ble_role role;
	bool connected;
	bool ready;
	bool pairing_open;
	bool has_bond;
	char peer_addr[30];
	char bonded_addr[30];
	uint16_t mtu;
	uint16_t pkt_size;
	uint8_t pkt_tier;
	uint8_t fec_tier;
	uint8_t fec_n;
	uint8_t retry_pct;
};

/**
 * @brief Initialize BLE stack, Just Works SMP, and start Central or Peripheral role.
 */
int ble_uart_init(enum app_ble_role role, const char *device_name, ble_uart_rx_cb_t rx_cb);

/**
 * @brief Send UART payload bytes over BLE to the connected peer.
 * @return 0 on success, negative errno on failure.
 */
int ble_uart_send(const uint8_t *data, size_t len);

/**
 * @brief Open the timed Just Works pairing window.
 */
void ble_uart_start_pairing(void);

/**
 * @brief Clear all stored BLE bonds and disconnect any active peer.
 */
int ble_uart_clear_bonds(void);

/**
 * @brief Snapshot current BLE connection and bonding status.
 */
void ble_uart_get_status(struct ble_uart_status *out);

/**
 * @brief Return the maximum safe ATT payload size (MTU - 3) for the active link.
 */
size_t ble_uart_max_payload(void);

/**
 * @brief Set the active ARQ in-flight TX window size (1..8 packets).
 */
int ble_uart_set_tx_win(uint8_t win);

/**
 * @brief Get the current ARQ in-flight TX window size.
 */
uint8_t ble_uart_get_tx_win(void);

/**
 * @brief Set retry percentage thresholds for BLE connection-interval adaptation.
 */
int ble_uart_set_adapt_thresholds(uint8_t hi_pct, uint8_t lo_pct);

/**
 * @brief Get current retry percentage thresholds for BLE connection-interval adaptation.
 */
void ble_uart_get_adapt_thresholds(uint8_t *hi_pct, uint8_t *lo_pct);

/**
 * @brief Get cumulative BLE DATA packet and retransmission counts for the current link.
 */
void ble_uart_get_pkt_counts(uint32_t *tx_pkts, uint32_t *retx_pkts);

/**
 * @brief Periodically adapt BLE FEC and packet-size tier using fast (tighten) and slow (recover) EMA loss.
 */
void ble_uart_adapt_step(uint8_t fast_loss_pct, uint8_t slow_loss_pct);

#endif /* BLE_UART_H_ */
