#ifndef ESPNOW_UART_H_
#define ESPNOW_UART_H_

#include "ble_uart.h"

/**
 * @brief Initialize Wi-Fi STA + ESP-NOW and start peer discovery.
 */
int espnow_uart_init(enum app_ble_role role, const char *device_name, ble_uart_rx_cb_t rx_cb);

/**
 * @brief Send UART payload bytes over ESP-NOW with ARQ + optional XOR FEC.
 */
int espnow_uart_send(const uint8_t *data, size_t len);

/**
 * @brief Return the maximum safe ESP-NOW payload size for the current tier.
 */
size_t espnow_uart_max_payload(void);

/**
 * @brief Open 60s ESP-NOW peer discovery/re-pairing window.
 */
void espnow_uart_start_pairing(void);

/**
 * @brief Clear current ESP-NOW peer and restart discovery.
 */
int espnow_uart_clear_bonds(void);

/**
 * @brief Snapshot current ESP-NOW connection and adaptation status.
 */
void espnow_uart_get_status(struct ble_uart_status *out);

/**
 * @brief Set the active ARQ in-flight TX window size (1..12 packets).
 */
int espnow_uart_set_tx_win(uint8_t win);

/**
 * @brief Get the current ARQ in-flight TX window size.
 */
uint8_t espnow_uart_get_tx_win(void);

/**
 * @brief Set retry percentage thresholds for ESP-NOW adaptation.
 */
int espnow_uart_set_adapt_thresholds(uint8_t hi_pct, uint8_t lo_pct);

/**
 * @brief Get current retry percentage thresholds.
 */
void espnow_uart_get_adapt_thresholds(uint8_t *hi_pct, uint8_t *lo_pct);

/**
 * @brief Get cumulative ESP-NOW DATA packet and retransmission counts.
 */
void espnow_uart_get_pkt_counts(uint32_t *tx_pkts, uint32_t *retx_pkts);

/**
 * @brief Periodically adapt ESP-NOW FEC and packet-size tier.
 */
void espnow_uart_adapt_step(uint8_t fast_loss_pct, uint8_t slow_loss_pct);

/**
 * @brief Set and apply the active ESP-NOW Wi-Fi channel (1..13).
 */
int espnow_uart_set_channel(uint8_t channel);

/**
 * @brief Get the active ESP-NOW Wi-Fi channel.
 */
uint8_t espnow_uart_get_channel(void);

/**
 * @brief Pin the send rate, or let signal strength and losses choose it (auto).
 */
void espnow_uart_set_rate(enum app_enow_rate mode);

/**
 * @brief Pin the transmit power (2..20 dBm), or 0: full power to connect, then what the peer needs.
 */
void espnow_uart_set_power(uint8_t dbm);

/**
 * @brief Estimate how strongly the peer hears this board, in dBm; 0 = unknown.
 */
int espnow_uart_get_peer_rssi(void);

/**
 * @brief Get the highest transmit power in quarter dBm, as the radio reports it; 0 = unknown.
 */
uint8_t espnow_uart_get_power_qdbm(void);

/**
 * @brief Submit 6-digit PIN during encrypted ESP-NOW pairing.
 */
int espnow_uart_submit_passkey(uint32_t passkey);

/**
 * @brief Cancel active ESP-NOW PIN entry.
 */
void espnow_uart_cancel_passkey(void);

#endif /* ESPNOW_UART_H_ */
