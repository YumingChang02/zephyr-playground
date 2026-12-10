#include "barcode_decoder.h"
#include "barcode1d.h"
#include "psram_alloc.h"
#include "quirc/quirc.h"
#include "stb_image.h"

#include <stdio.h>
#include <string.h>
#include <zephyr/kernel.h>

#define MAX_QR_DIM 640

static bool try_quirc_decode(const uint8_t *gray, int w, int h,
			     char *fmt_out, size_t fmt_len,
			     char *data_out, size_t data_len)
{
	/* Downscale if larger than MAX_QR_DIM so quirc fits comfortably in PSRAM */
	int qw = w;
	int qh = h;

	if (qw > MAX_QR_DIM || qh > MAX_QR_DIM) {
		if (qw >= qh) {
			qh = (qh * MAX_QR_DIM) / qw;
			qw = MAX_QR_DIM;
		} else {
			qw = (qw * MAX_QR_DIM) / qh;
			qh = MAX_QR_DIM;
		}
	}
	if (qw < 21 || qh < 21) {
		return false;
	}

	struct quirc *q = quirc_new();

	if (!q) {
		return false;
	}

	if (quirc_resize(q, qw, qh) < 0) {
		quirc_destroy(q);
		return false;
	}

	uint8_t *dst = quirc_begin(q, NULL, NULL);

	if (qw == w && qh == h) {
		memcpy(dst, gray, (size_t)w * (size_t)h);
	} else {
		for (int y = 0; y < qh; y++) {
			int sy = (y * h) / qh;

			for (int x = 0; x < qw; x++) {
				int sx = (x * w) / qw;

				dst[y * qw + x] = gray[sy * w + sx];
			}
		}
	}
	quirc_end(q);

	int count = quirc_count(q);
	bool found = false;

	for (int i = 0; i < count; i++) {
		struct quirc_code code;
		struct quirc_data qdata;

		quirc_extract(q, i, &code);
		if (quirc_decode(&code, &qdata) == QUIRC_SUCCESS && qdata.payload_len > 0) {
			size_t copy_len = (size_t)qdata.payload_len;

			if (copy_len >= data_len) {
				copy_len = data_len - 1;
			}
			memcpy(data_out, qdata.payload, copy_len);
			data_out[copy_len] = '\0';
			snprintf(fmt_out, fmt_len, "qr_code");
			found = true;
			break;
		}
	}

	quirc_destroy(q);
	return found;
}

bool barcode_decode_image(const uint8_t *img_bytes, size_t img_len,
			  char *fmt_out, size_t fmt_len,
			  char *data_out, size_t data_len,
			  char *err_out, size_t err_len)
{
	if (!img_bytes || img_len == 0) {
		snprintf(err_out, err_len, "Empty image payload");
		return false;
	}

	printk("[Decode] Starting stbi_load_from_memory (%zu bytes)...\n", img_len);
	int64_t t0 = k_uptime_get();
	int w = 0, h = 0, comp = 0;
	uint8_t *gray = stbi_load_from_memory(img_bytes, (int)img_len, &w, &h, &comp, 1);
	int64_t t1 = k_uptime_get();

	if (!gray) {
		printk("[Decode] stbi failed in %lld ms: %s\n",
		       t1 - t0, stbi_failure_reason() ? stbi_failure_reason() : "unsupported");
		snprintf(err_out, err_len, "ESP32 image decode failed (%s)",
			 stbi_failure_reason() ? stbi_failure_reason() : "unsupported format");
		return false;
	}

	printk("[Decode] Image %dx%d (ch=%d) decoded to grayscale in %lld ms\n",
	       w, h, comp, t1 - t0);

	printk("[Decode] Running QR (quirc) decoder...\n");
	int64_t t2 = k_uptime_get();
	bool ok = try_quirc_decode(gray, w, h, fmt_out, fmt_len, data_out, data_len);
	int64_t t3 = k_uptime_get();
	printk("[Decode] QR decoder finished in %lld ms (ok=%d)\n", t3 - t2, ok ? 1 : 0);

	if (!ok) {
		printk("[Decode] Running 1D barcode decoder...\n");
		int64_t t4 = k_uptime_get();
		ok = barcode1d_decode(gray, w, h, fmt_out, fmt_len, data_out, data_len);
		int64_t t5 = k_uptime_get();
		printk("[Decode] 1D decoder finished in %lld ms (ok=%d)\n", t5 - t4, ok ? 1 : 0);
	}

	stbi_image_free(gray);

	if (!ok) {
		snprintf(err_out, err_len, "No QR or 1D barcode found in %dx%d image", w, h);
	}
	return ok;
}
