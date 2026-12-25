#ifndef WUART_OTA_H_
#define WUART_OTA_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * Update the peer board over the radio link. The sender transmits its own running
 * firmware, so flash the board on the PC over USB and then push from there.
 */

struct wuart_ota_status {
	bool sending;
	bool receiving;
	bool on_trial; /* running new firmware that is not confirmed yet */
	uint8_t pct;
	const char *result; /* outcome of the last push or reception */
	const char *version;
	uint32_t crc; /* of the running image, 0 until computed */
	bool peer_known;
	bool peer_on_trial;
	char peer_version[20];
	uint32_t peer_crc;
};

/** @param allowed Whether the peer may update this board right now. */
void wuart_ota_init(bool (*allowed)(void));

/** Send the running firmware to the peer (runs in the background). */
int wuart_ota_push(void);
void wuart_ota_abort(void);

/** Ask the peer for its firmware version; the answer appears in the status. */
void wuart_ota_query_peer(void);
void wuart_ota_get_status(struct wuart_ota_status *out);

/**
 * Call once a second. Keeps newly installed firmware if the radio link comes up, or
 * reboots into the previous one if it does not.
 */
void wuart_ota_poll(bool link_ready);

#endif /* WUART_OTA_H_ */
