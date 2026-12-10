#ifndef BARCODE1D_H
#define BARCODE1D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * Decode a 1D barcode (Code 128, EAN-13, UPC-A, EAN-8, Code 39) from an
 * 8-bit grayscale image buffer.
 *
 * @param gray      Grayscale pixel buffer (row-major, 1 byte per pixel).
 * @param w         Image width in pixels.
 * @param h         Image height in pixels.
 * @param fmt_out   Output buffer for format name (e.g. "code_128", "ean_13").
 * @param fmt_len   Size of fmt_out.
 * @param data_out  Output buffer for decoded ASCII string.
 * @param data_len  Size of data_out.
 * @return true if a valid barcode was decoded, false otherwise.
 */
bool barcode1d_decode(const uint8_t *gray, int w, int h,
		      char *fmt_out, size_t fmt_len,
		      char *data_out, size_t data_len);

#endif /* BARCODE1D_H */
