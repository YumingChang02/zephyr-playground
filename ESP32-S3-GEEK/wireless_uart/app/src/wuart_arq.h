#ifndef WUART_ARQ_H_
#define WUART_ARQ_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/kernel.h>

#define WUART_PKT_MAGIC 0xA5U
#define WUART_PKT_DATA 0x01U
#define WUART_PKT_ACK 0x02U
#define WUART_PKT_FEC 0x03U
#define WUART_PKT_OOB 0x04U /* like DATA, but not part of the UART stream */
#define WUART_FLAG_ACK 0x80U
#define WUART_HDR_SIZE 8U
#define WUART_ARQ_PKT_MAX 1470U /* ESP-NOW v2; BLE stays at its own limit */
#define WUART_ARQ_INFLIGHT_MAX 6000U /* highest max_inflight a transport may ask for */
#define WUART_PKT_TIERS 4U
/* Large buffers live in PSRAM when there is some. Not zeroed at boot */
#ifdef CONFIG_ESP_SPIRAM
#define WUART_PSRAM_BSS __attribute__((section(".ext_ram.bss")))
#else
#define WUART_PSRAM_BSS
#endif
#define WUART_TX_WIN_MAX 12U
#define WUART_TX_WIN_DEFAULT 12U

struct wuart_arq_ops {
	int (*raw_send)(const uint8_t *data, size_t len);
	bool (*is_ready)(void);
	size_t (*max_raw_frame)(void);
	uint32_t (*retx_timeout_ms)(void);
	void (*on_give_up)(void); /* must restart the link and call wuart_arq_reset() */
	/* Optional: the oldest packet keeps failing; called every few resends */
	void (*on_stall)(void);
	void (*on_rx_data)(const uint8_t *data, size_t len);
	/* Optional: move to a slower (or faster) radio rate; false if not appropriate */
	bool (*rate_step)(bool slower);
	const uint16_t *pkt_sizes; /* payload of each packet-size tier, largest first */
	uint32_t max_inflight;     /* un-ACKed bytes allowed; 0 = only tx_win limits */
	uint8_t max_fec_tier; /* highest tiers the adaptation may use */
	uint8_t max_pkt_tier;
	const char *tag;
	/* wuart_arq_reset() may wait for a send in progress (raw_send never needs wq) */
	bool reset_waits;
	struct k_work_q *wq; /* runs ACK, retransmit, FEC-flush and requeue work */
};

void wuart_arq_init(const struct wuart_arq_ops *ops);
void wuart_arq_reset(void);
void wuart_arq_on_ready(void);

/*
 * Resuming after a restart, so that nothing is delivered twice: before resetting, note
 * how far the peer's packets were delivered; before the new session opens, tell ARQ how
 * far the peer got with ours. Without that, everything un-ACKed is sent again.
 */
bool wuart_arq_get_delivered(uint16_t *next_seq); /* false = nothing in this session */
void wuart_arq_resume(bool known, uint16_t peer_next_seq);
void wuart_arq_on_rx_frame(const uint8_t *raw, size_t raw_len);
int wuart_arq_send(const uint8_t *data, size_t len);

/*
 * Out-of-band messages share the reliable, ordered window with UART data but reach
 * the peer's OOB callback instead of its UART. Unlike UART data they are dropped,
 * not requeued, when the link restarts. The callback runs in the radio receive
 * path and must not block.
 */
typedef void (*wuart_arq_oob_cb_t)(const uint8_t *data, size_t len);
void wuart_arq_set_oob_cb(wuart_arq_oob_cb_t cb);
int wuart_arq_send_oob(const uint8_t *data, size_t len);
size_t wuart_arq_max_payload(void);

int wuart_arq_set_tx_win(uint8_t win);
uint8_t wuart_arq_get_tx_win(void);
int wuart_arq_set_adapt_thresholds(uint8_t hi_pct, uint8_t lo_pct);
void wuart_arq_get_adapt_thresholds(uint8_t *hi_pct, uint8_t *lo_pct);
void wuart_arq_get_pkt_counts(uint32_t *tx_pkts, uint32_t *retx_pkts);
void wuart_arq_adapt_step(uint8_t fast_loss_pct, uint8_t slow_loss_pct);
void wuart_arq_fill_status(uint8_t *pkt_tier, uint16_t *pkt_size,
			   uint8_t *fec_tier, uint8_t *fec_n, uint8_t *retry_pct);

uint16_t wuart_arq_crc16(uint8_t type, uint16_t seq, uint16_t ack_seq,
			 const uint8_t *payload, size_t len);
size_t wuart_arq_build_pkt(uint8_t *out, uint8_t type, uint16_t seq,
			   uint16_t ack_seq, const uint8_t *payload, size_t len);

#endif /* WUART_ARQ_H_ */
