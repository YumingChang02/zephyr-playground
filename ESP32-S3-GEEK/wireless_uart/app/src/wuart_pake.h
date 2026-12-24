#ifndef WUART_PAKE_H_
#define WUART_PAKE_H_

#include <stdbool.h>
#include <stdint.h>

/*
 * EC J-PAKE (P-256/SHA-256) keyed by the 6-digit pairing PIN.
 *
 * A recorded exchange cannot be used to test PIN guesses offline; an active
 * attacker gets a single guess per run. Only one run can be active at a time.
 */
#define WUART_PAKE_SHARE_SIZE (65U + 65U + 32U)
#define WUART_PAKE_TAG_SIZE 16U
#define WUART_PAKE_LMK_SIZE 16U

struct wuart_pake_result {
	uint8_t tag_client[WUART_PAKE_TAG_SIZE];
	uint8_t tag_server[WUART_PAKE_TAG_SIZE];
	uint8_t lmk[WUART_PAKE_LMK_SIZE];
};

/** @brief Start a run and produce both round-one shares. */
int wuart_pake_start(bool client, uint32_t pin,
		     uint8_t r1a[WUART_PAKE_SHARE_SIZE],
		     uint8_t r1b[WUART_PAKE_SHARE_SIZE]);

/** @brief Verify the peer's round-one shares and produce our round-two share. */
int wuart_pake_round2(const uint8_t peer_r1a[WUART_PAKE_SHARE_SIZE],
		      const uint8_t peer_r1b[WUART_PAKE_SHARE_SIZE],
		      uint8_t r2[WUART_PAKE_SHARE_SIZE]);

/**
 * @brief Verify the peer's round-two share and derive confirmation tags + LMK.
 *
 * Success does not prove the PINs match; the tags must be compared for that.
 */
int wuart_pake_finish(const uint8_t peer_r2[WUART_PAKE_SHARE_SIZE],
		      const uint8_t client_mac[6], const uint8_t server_mac[6],
		      uint32_t session, struct wuart_pake_result *out);

/** @brief Drop any run in progress and wipe its state. */
void wuart_pake_abort(void);

/** @brief Constant-time tag comparison. */
bool wuart_pake_tag_equal(const uint8_t *a, const uint8_t *b);

/** @brief Cryptographically random 32-bit value. */
int wuart_pake_rand32(uint32_t *out);

#endif /* WUART_PAKE_H_ */
