#include "wuart_pake.h"

#include <errno.h>
#include <psa/crypto.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>

LOG_MODULE_REGISTER(wuart_pake, LOG_LEVEL_INF);

#define POINT_SIZE 65U
#define PROOF_SIZE 32U
#define PIN_DIGITS 6U

static psa_pake_operation_t op;

static int to_errno(psa_status_t st, const char *what)
{
	if (st == PSA_SUCCESS) {
		return 0;
	}
	LOG_WRN("PAKE %s failed: %d", what, (int)st);
	wuart_pake_abort();
	return -EIO;
}

static void wipe(void *buf, size_t len)
{
	volatile uint8_t *p = buf;

	while (len-- > 0U) {
		*p++ = 0U;
	}
}

static psa_status_t output_share(uint8_t *out)
{
	uint8_t proof[PROOF_SIZE];
	size_t n = 0;
	psa_status_t st;

	st = psa_pake_output(&op, PSA_PAKE_STEP_KEY_SHARE, out, POINT_SIZE, &n);
	if (st != PSA_SUCCESS || n != POINT_SIZE) {
		return st != PSA_SUCCESS ? st : PSA_ERROR_GENERIC_ERROR;
	}
	st = psa_pake_output(&op, PSA_PAKE_STEP_ZK_PUBLIC, out + POINT_SIZE, POINT_SIZE, &n);
	if (st != PSA_SUCCESS || n != POINT_SIZE) {
		return st != PSA_SUCCESS ? st : PSA_ERROR_GENERIC_ERROR;
	}
	/* The proof is a scalar whose leading zero bytes are stripped */
	st = psa_pake_output(&op, PSA_PAKE_STEP_ZK_PROOF, proof, sizeof(proof), &n);
	if (st != PSA_SUCCESS) {
		return st;
	}
	memset(out + 2U * POINT_SIZE, 0, PROOF_SIZE);
	memcpy(out + 2U * POINT_SIZE + (PROOF_SIZE - n), proof, n);
	return PSA_SUCCESS;
}

static psa_status_t input_share(const uint8_t *in)
{
	psa_status_t st = psa_pake_input(&op, PSA_PAKE_STEP_KEY_SHARE, in, POINT_SIZE);

	if (st == PSA_SUCCESS) {
		st = psa_pake_input(&op, PSA_PAKE_STEP_ZK_PUBLIC, in + POINT_SIZE, POINT_SIZE);
	}
	if (st == PSA_SUCCESS) {
		st = psa_pake_input(&op, PSA_PAKE_STEP_ZK_PROOF, in + 2U * POINT_SIZE,
				    PROOF_SIZE);
	}
	return st;
}

int wuart_pake_start(bool client, uint32_t pin,
		     uint8_t r1a[WUART_PAKE_SHARE_SIZE],
		     uint8_t r1b[WUART_PAKE_SHARE_SIZE])
{
	static const uint8_t id_client[] = {'c', 'l', 'i', 'e', 'n', 't'};
	static const uint8_t id_server[] = {'s', 'e', 'r', 'v', 'e', 'r'};
	psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
	psa_pake_cipher_suite_t suite = PSA_PAKE_CIPHER_SUITE_INIT;
	psa_key_id_t key = PSA_KEY_ID_NULL;
	uint8_t digits[PIN_DIGITS];
	psa_status_t st;

	wuart_pake_abort();

	for (int i = (int)PIN_DIGITS - 1; i >= 0; i--) {
		digits[i] = (uint8_t)('0' + pin % 10U);
		pin /= 10U;
	}

	st = psa_crypto_init();
	if (st != PSA_SUCCESS) {
		return to_errno(st, "init");
	}

	psa_set_key_type(&attr, PSA_KEY_TYPE_PASSWORD);
	psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_DERIVE);
	psa_set_key_algorithm(&attr, PSA_ALG_JPAKE(PSA_ALG_SHA_256));
	st = psa_import_key(&attr, digits, sizeof(digits), &key);
	wipe(digits, sizeof(digits));
	if (st != PSA_SUCCESS) {
		return to_errno(st, "PIN import");
	}

	psa_pake_cs_set_algorithm(&suite, PSA_ALG_JPAKE(PSA_ALG_SHA_256));
	psa_pake_cs_set_primitive(&suite, PSA_PAKE_PRIMITIVE(PSA_PAKE_PRIMITIVE_TYPE_ECC,
							     PSA_ECC_FAMILY_SECP_R1, 256));

	st = psa_pake_setup(&op, key, &suite);
	(void)psa_destroy_key(key); /* setup keeps its own copy */
	if (st == PSA_SUCCESS) {
		st = psa_pake_set_user(&op, client ? id_client : id_server, sizeof(id_client));
	}
	if (st == PSA_SUCCESS) {
		st = psa_pake_set_peer(&op, client ? id_server : id_client, sizeof(id_client));
	}
	if (st == PSA_SUCCESS) {
		st = output_share(r1a);
	}
	if (st == PSA_SUCCESS) {
		st = output_share(r1b);
	}
	return to_errno(st, "round 1");
}

int wuart_pake_round2(const uint8_t peer_r1a[WUART_PAKE_SHARE_SIZE],
		      const uint8_t peer_r1b[WUART_PAKE_SHARE_SIZE],
		      uint8_t r2[WUART_PAKE_SHARE_SIZE])
{
	psa_status_t st = input_share(peer_r1a);

	if (st == PSA_SUCCESS) {
		st = input_share(peer_r1b);
	}
	if (st == PSA_SUCCESS) {
		st = output_share(r2);
	}
	return to_errno(st, "round 2");
}

/* SHA-256(secret | label | client_mac | server_mac | session), truncated to 16 bytes */
static psa_status_t derive16(const uint8_t secret[32], uint8_t label,
			     const uint8_t client_mac[6], const uint8_t server_mac[6],
			     uint32_t session, uint8_t out[16])
{
	uint8_t msg[32 + 1 + 6 + 6 + 4];
	uint8_t digest[32];
	size_t n = 0;
	psa_status_t st;

	memcpy(&msg[0], secret, 32);
	msg[32] = label;
	memcpy(&msg[33], client_mac, 6);
	memcpy(&msg[39], server_mac, 6);
	sys_put_le32(session, &msg[45]);
	st = psa_hash_compute(PSA_ALG_SHA_256, msg, sizeof(msg), digest, sizeof(digest), &n);
	if (st == PSA_SUCCESS) {
		memcpy(out, digest, 16);
	}
	wipe(msg, sizeof(msg));
	wipe(digest, sizeof(digest));
	return st;
}

int wuart_pake_finish(const uint8_t peer_r2[WUART_PAKE_SHARE_SIZE],
		      const uint8_t client_mac[6], const uint8_t server_mac[6],
		      uint32_t session, struct wuart_pake_result *out)
{
	psa_key_attributes_t attr = PSA_KEY_ATTRIBUTES_INIT;
	psa_key_derivation_operation_t kdf = PSA_KEY_DERIVATION_OPERATION_INIT;
	psa_key_id_t key = PSA_KEY_ID_NULL;
	uint8_t secret[32];
	psa_status_t st = input_share(peer_r2);

	if (st == PSA_SUCCESS) {
		psa_set_key_type(&attr, PSA_KEY_TYPE_DERIVE);
		psa_set_key_usage_flags(&attr, PSA_KEY_USAGE_DERIVE);
		psa_set_key_algorithm(&attr, PSA_ALG_TLS12_ECJPAKE_TO_PMS);
		st = psa_pake_get_shared_key(&op, &attr, &key);
	}
	if (st == PSA_SUCCESS) {
		st = psa_key_derivation_setup(&kdf, PSA_ALG_TLS12_ECJPAKE_TO_PMS);
	}
	if (st == PSA_SUCCESS) {
		st = psa_key_derivation_set_capacity(&kdf, sizeof(secret));
	}
	if (st == PSA_SUCCESS) {
		st = psa_key_derivation_input_key(&kdf, PSA_KEY_DERIVATION_INPUT_SECRET, key);
	}
	if (st == PSA_SUCCESS) {
		st = psa_key_derivation_output_bytes(&kdf, secret, sizeof(secret));
	}
	(void)psa_key_derivation_abort(&kdf);
	(void)psa_destroy_key(key);

	if (st == PSA_SUCCESS) {
		st = derive16(secret, 'C', client_mac, server_mac, session, out->tag_client);
	}
	if (st == PSA_SUCCESS) {
		st = derive16(secret, 'S', client_mac, server_mac, session, out->tag_server);
	}
	if (st == PSA_SUCCESS) {
		st = derive16(secret, 'K', client_mac, server_mac, session, out->lmk);
	}
	wipe(secret, sizeof(secret));
	return to_errno(st, "finish");
}

void wuart_pake_abort(void)
{
	(void)psa_pake_abort(&op);
}

bool wuart_pake_tag_equal(const uint8_t *a, const uint8_t *b)
{
	uint8_t diff = 0U;

	for (size_t i = 0; i < WUART_PAKE_TAG_SIZE; i++) {
		diff |= a[i] ^ b[i];
	}
	return diff == 0U;
}

int wuart_pake_rand32(uint32_t *out)
{
	psa_status_t st = psa_crypto_init();

	if (st == PSA_SUCCESS) {
		st = psa_generate_random((uint8_t *)out, sizeof(*out));
	}
	return st == PSA_SUCCESS ? 0 : -EIO;
}
