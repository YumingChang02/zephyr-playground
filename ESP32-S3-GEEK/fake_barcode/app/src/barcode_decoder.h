#ifndef BARCODE_DECODER_H
#define BARCODE_DECODER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * Decode a QR code or 1D barcode from raw PNG or JPEG image bytes.
 *
 * @param img_bytes Raw PNG or JPEG file bytes.
 * @param img_len   Length of img_bytes.
 * @param fmt_out   Output buffer for format name (e.g. "qr_code", "code_128").
 * @param fmt_len   Size of fmt_out.
 * @param data_out  Output buffer for decoded payload string.
 * @param data_len  Size of data_out.
 * @param err_out   Output buffer for human-readable error on failure.
 * @param err_len   Size of err_out.
 * @return true on success, false on failure.
 */
bool barcode_decode_image(const uint8_t *img_bytes, size_t img_len,
			  char *fmt_out, size_t fmt_len,
			  char *data_out, size_t data_len,
			  char *err_out, size_t err_len);

#endif /* BARCODE_DECODER_H */
