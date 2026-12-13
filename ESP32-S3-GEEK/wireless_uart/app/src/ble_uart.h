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

#endif /* BLE_UART_H_ */
