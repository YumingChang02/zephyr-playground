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
#define WUART_FLAG_ACK 0x80U
#define WUART_HDR_SIZE 8U
#define WUART_ARQ_PKT_MAX 250U
#define WUART_TX_WIN_MAX 12U
#define WUART_TX_WIN_DEFAULT 12U

struct wuart_arq_ops {
	int (*raw_send)(const uint8_t *data, size_t len);
	bool (*is_ready)(void);
	size_t (*max_raw_frame)(void);
	uint32_t (*retx_timeout_ms)(void);
	void (*on_give_up)(void);
	void (*on_rx_data)(const uint8_t *data, size_t len);
	const char *tag;
	struct k_work_q *wq; /* runs ACK, retransmit, FEC-flush and requeue work */
};

void wuart_arq_init(const struct wuart_arq_ops *ops);
void wuart_arq_reset(void);
void wuart_arq_on_ready(void);
void wuart_arq_on_rx_frame(const uint8_t *raw, size_t raw_len);
int wuart_arq_send(const uint8_t *data, size_t len);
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
