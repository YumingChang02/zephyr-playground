#include "barcode1d.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_SCANLINE_LEN 2048
#define MAX_RUNS         1024

/* --------------------------------------------------------------------------
 * Scanline binarization & run-length encoding
 * -------------------------------------------------------------------------- */

static int extract_runs(const uint8_t *line, int len,
			uint16_t *runs, uint8_t *first_is_bar)
{
	if (len <= 0 || len > MAX_SCANLINE_LEN) {
		return 0;
	}

	/* Local adaptive threshold using a sliding window of width 2*win+1 */
	static uint8_t bin[MAX_SCANLINE_LEN];
	int win = len / 12;

	if (win < 16) {
		win = 16;
	}
	if (win > 64) {
		win = 64;
	}

	for (int i = 0; i < len; i++) {
		int lo = (i - win > 0) ? (i - win) : 0;
		int hi = (i + win < len - 1) ? (i + win) : (len - 1);
		uint8_t mn = 255, mx = 0;

		for (int j = lo; j <= hi; j++) {
			uint8_t v = line[j];

			if (v < mn) {
				mn = v;
			}
			if (v > mx) {
				mx = v;
			}
		}

		if (mx - mn < 20) {
			/* Low contrast region: treat as white/background */
			bin[i] = 0;
		} else {
			uint8_t thresh = (uint8_t)(((uint16_t)mn + (uint16_t)mx) / 2U);

			bin[i] = (line[i] < thresh) ? 1 : 0;
		}
	}

	int nruns = 0;
	uint8_t cur = bin[0];
	uint16_t count = 1;
	*first_is_bar = cur;

	for (int i = 1; i < len; i++) {
		if (bin[i] == cur) {
			count++;
		} else {
			if (nruns >= MAX_RUNS) {
				return nruns;
			}
			runs[nruns++] = count;
			cur = bin[i];
			count = 1;
		}
	}
	if (nruns < MAX_RUNS) {
		runs[nruns++] = count;
	}
	return nruns;
}

/* --------------------------------------------------------------------------
 * EAN-13 / UPC-A / EAN-8 Decoder
 * -------------------------------------------------------------------------- */

static const uint8_t ean_L[10][4] = {
	{3, 2, 1, 1}, {2, 2, 2, 1}, {2, 1, 2, 2}, {1, 4, 1, 1}, {1, 1, 3, 2},
	{1, 2, 3, 1}, {1, 1, 1, 4}, {1, 3, 1, 2}, {1, 2, 1, 3}, {3, 1, 1, 2},
};

static const uint8_t ean_G[10][4] = {
	{1, 1, 2, 3}, {1, 2, 2, 2}, {2, 2, 1, 2}, {1, 1, 4, 1}, {2, 3, 1, 1},
	{1, 3, 2, 1}, {4, 1, 1, 1}, {2, 1, 3, 1}, {3, 1, 2, 1}, {2, 1, 1, 3},
};

static const uint8_t ean13_parity[10] = {
	0x00, /* 0: LLLLLL */
	0x0B, /* 1: LLGLGG (bits from MSB 5..0: 001011) */
	0x0D, /* 2: LLGGLG (001101) */
	0x0E, /* 3: LLGGGL (001110) */
	0x13, /* 4: LGLLGG (010011) */
	0x19, /* 5: LGGLLG (011001) */
	0x1C, /* 6: LGGGLL (011100) */
	0x15, /* 7: LGLGLG (010101) */
	0x16, /* 8: LGLGGL (010110) */
	0x1A, /* 9: LGGLGL (011010) */
};

static int match_ean_digit(const uint16_t *r, int *is_g)
{
	uint32_t total = r[0] + r[1] + r[2] + r[3];

	if (total < 4) {
		return -1;
	}

	int best_d = -1;
	int best_err = INT_MAX;
	int best_g = 0;

	for (int d = 0; d < 10; d++) {
		int err_l = 0;
		int err_g = 0;

		for (int k = 0; k < 4; k++) {
			int expected_l = (int)(ean_L[d][k] * total);
			int expected_g = (int)(ean_G[d][k] * total);
			int actual = (int)(r[k] * 7U);

			err_l += abs(actual - expected_l);
			err_g += abs(actual - expected_g);
		}
		if (err_l < best_err) {
			best_err = err_l;
			best_d = d;
			best_g = 0;
		}
		if (err_g < best_err) {
			best_err = err_g;
			best_d = d;
			best_g = 1;
		}
	}

	/* Error threshold: average < ~0.65 modules total */
	if (best_err > (int)(total * 3U)) {
		return -1;
	}
	if (is_g) {
		*is_g = best_g;
	}
	return best_d;
}

static bool check_guard_111(const uint16_t *r, uint32_t mod_x2)
{
	for (int k = 0; k < 3; k++) {
		int diff = abs((int)(r[k] * 2U) - (int)mod_x2);

		if (diff > (int)mod_x2) {
			return false;
		}
	}
	return true;
}

static bool check_center_11111(const uint16_t *r, uint32_t mod_x2)
{
	for (int k = 0; k < 5; k++) {
		int diff = abs((int)(r[k] * 2U) - (int)mod_x2);

		if (diff > (int)mod_x2) {
			return false;
		}
	}
	return true;
}

static bool try_ean13(const uint16_t *runs, int nruns, uint8_t first_is_bar,
		      char *fmt_out, size_t fmt_len,
		      char *data_out, size_t data_len)
{
	/* EAN-13 needs 59 runs: 3 + 24 + 5 + 24 + 3, starting with a bar */
	for (int i = 0; i + 59 <= nruns; i++) {
		uint8_t is_bar = ((i & 1) == 0) ? first_is_bar : !first_is_bar;

		if (!is_bar) {
			continue;
		}

		uint32_t mod_x2 = ((uint32_t)(runs[i] + runs[i + 1] + runs[i + 2]) * 2U) / 3U;

		if (mod_x2 < 2) {
			continue;
		}
		if (!check_guard_111(&runs[i], mod_x2)) {
			continue;
		}
		if (!check_center_11111(&runs[i + 27], mod_x2)) {
			continue;
		}
		if (!check_guard_111(&runs[i + 56], mod_x2)) {
			continue;
		}

		int digits[12];
		int par_mask = 0;
		bool ok = true;

		for (int d = 0; d < 6; d++) {
			int is_g = 0;
			int val = match_ean_digit(&runs[i + 3 + d * 4], &is_g);

			if (val < 0) {
				ok = false;
				break;
			}
			digits[d] = val;
			par_mask = (par_mask << 1) | is_g;
		}
		if (!ok) {
			continue;
		}

		int first_digit = -1;

		for (int p = 0; p < 10; p++) {
			if (ean13_parity[p] == par_mask) {
				first_digit = p;
				break;
			}
		}
		if (first_digit < 0) {
			continue;
		}

		for (int d = 0; d < 6; d++) {
			int is_g = 0;
			int val = match_ean_digit(&runs[i + 32 + d * 4], &is_g);

			/* Right side is always R (which has same run lengths as L, i.e. is_g == 0) */
			if (val < 0 || is_g != 0) {
				ok = false;
				break;
			}
			digits[6 + d] = val;
		}
		if (!ok) {
			continue;
		}

		/* Checksum verification */
		int full[13];

		full[0] = first_digit;
		for (int d = 0; d < 12; d++) {
			full[d + 1] = digits[d];
		}

		int sum = 0;

		for (int d = 0; d < 12; d++) {
			sum += full[d] * ((d & 1) ? 3 : 1);
		}
		int chk = (10 - (sum % 10)) % 10;

		if (chk != full[12]) {
			continue;
		}

		if (first_digit == 0) {
			snprintf(fmt_out, fmt_len, "upc_a");
			if (data_len >= 13) {
				for (int d = 0; d < 12; d++) {
					data_out[d] = (char)('0' + full[d + 1]);
				}
				data_out[12] = '\0';
				return true;
			}
		} else {
			snprintf(fmt_out, fmt_len, "ean_13");
			if (data_len >= 14) {
				for (int d = 0; d < 13; d++) {
					data_out[d] = (char)('0' + full[d]);
				}
				data_out[13] = '\0';
				return true;
			}
		}
	}
	return false;
}

static bool try_ean8(const uint16_t *runs, int nruns, uint8_t first_is_bar,
		     char *fmt_out, size_t fmt_len,
		     char *data_out, size_t data_len)
{
	/* EAN-8 needs 43 runs: 3 + 16 + 5 + 16 + 3 */
	for (int i = 0; i + 43 <= nruns; i++) {
		uint8_t is_bar = ((i & 1) == 0) ? first_is_bar : !first_is_bar;

		if (!is_bar) {
			continue;
		}

		uint32_t mod_x2 = ((uint32_t)(runs[i] + runs[i + 1] + runs[i + 2]) * 2U) / 3U;

		if (mod_x2 < 2) {
			continue;
		}
		if (!check_guard_111(&runs[i], mod_x2) ||
		    !check_center_11111(&runs[i + 19], mod_x2) ||
		    !check_guard_111(&runs[i + 40], mod_x2)) {
			continue;
		}

		int full[8];
		bool ok = true;

		for (int d = 0; d < 4; d++) {
			int is_g = 0;
			int val = match_ean_digit(&runs[i + 3 + d * 4], &is_g);

			if (val < 0 || is_g != 0) {
				ok = false;
				break;
			}
			full[d] = val;
		}
		if (!ok) {
			continue;
		}
		for (int d = 0; d < 4; d++) {
			int is_g = 0;
			int val = match_ean_digit(&runs[i + 24 + d * 4], &is_g);

			if (val < 0 || is_g != 0) {
				ok = false;
				break;
			}
			full[4 + d] = val;
		}
		if (!ok) {
			continue;
		}

		int sum = 0;

		for (int d = 0; d < 7; d++) {
			sum += full[d] * ((d & 1) ? 1 : 3);
		}
		int chk = (10 - (sum % 10)) % 10;

		if (chk != full[7]) {
			continue;
		}

		snprintf(fmt_out, fmt_len, "ean_8");
		if (data_len >= 9) {
			for (int d = 0; d < 8; d++) {
				data_out[d] = (char)('0' + full[d]);
			}
			data_out[8] = '\0';
			return true;
		}
	}
	return false;
}

/* --------------------------------------------------------------------------
 * Code 128 Decoder
 * -------------------------------------------------------------------------- */

static const uint8_t code128_pat[106][6] = {
	{2,1,2,2,2,2}, {2,2,2,1,2,2}, {2,2,2,2,2,1}, {1,2,1,2,2,3}, {1,2,1,3,2,2},
	{1,3,1,2,2,2}, {1,2,2,2,1,3}, {1,2,2,3,1,2}, {1,3,2,2,1,2}, {2,2,1,2,1,3},
	{2,2,1,3,1,2}, {2,3,1,2,1,2}, {1,1,2,2,3,2}, {1,2,2,1,3,2}, {1,2,2,2,3,1},
	{1,1,3,2,2,2}, {1,2,3,1,2,2}, {1,2,3,2,2,1}, {2,2,3,2,1,1}, {2,2,1,1,3,2},
	{2,2,1,2,3,1}, {2,1,3,2,1,2}, {2,2,3,1,1,2}, {3,1,2,1,3,1}, {3,1,1,2,2,2},
	{3,2,1,1,2,2}, {3,2,1,2,2,1}, {3,1,2,2,1,2}, {3,2,2,1,1,2}, {3,2,2,2,1,1},
	{2,1,2,1,2,3}, {2,1,2,3,2,1}, {2,3,2,1,2,1}, {1,1,1,3,2,3}, {1,3,1,1,2,3},
	{1,3,1,3,2,1}, {1,1,2,3,1,3}, {1,3,2,1,1,3}, {1,3,2,3,1,1}, {2,1,1,3,1,3},
	{2,3,1,1,1,3}, {2,3,1,3,1,1}, {1,1,2,1,3,3}, {1,1,2,3,3,1}, {1,3,2,1,3,1},
	{1,1,3,1,2,3}, {1,1,3,3,2,1}, {1,3,3,1,2,1}, {3,1,3,1,2,1}, {2,1,1,3,3,1},
	{2,3,1,1,3,1}, {2,1,3,1,1,3}, {2,1,3,3,1,1}, {2,1,3,1,3,1}, {3,1,1,1,2,3},
	{3,1,1,3,2,1}, {3,3,1,1,2,1}, {3,1,2,1,1,3}, {3,1,2,3,1,1}, {3,3,2,1,1,1},
	{3,1,4,1,1,1}, {2,2,1,4,1,1}, {4,3,1,1,1,1}, {1,1,1,2,2,4}, {1,1,1,4,2,2},
	{1,2,1,1,2,4}, {1,2,1,4,2,1}, {1,4,1,1,2,2}, {1,4,1,2,2,1}, {1,1,2,2,1,4},
	{1,1,2,4,1,2}, {1,2,2,1,1,4}, {1,2,2,4,1,1}, {1,4,2,1,1,2}, {1,4,2,2,1,1},
	{2,4,1,2,1,1}, {2,2,1,1,1,4}, {4,1,3,1,1,1}, {2,4,1,1,1,2}, {1,3,4,1,1,1},
	{1,1,1,2,4,2}, {1,2,1,1,4,2}, {1,2,1,2,4,1}, {1,1,4,2,1,2}, {1,2,4,1,1,2},
	{1,2,4,2,1,1}, {4,1,1,2,1,2}, {4,2,1,1,1,2}, {4,2,1,2,1,1}, {2,1,2,1,4,1},
	{2,1,4,1,2,1}, {4,1,2,1,2,1}, {1,1,1,1,4,3}, {1,1,1,3,4,1}, {1,3,1,1,4,1},
	{1,1,4,1,1,3}, {1,1,4,3,1,1}, {4,1,1,1,1,3}, {4,1,1,3,1,1}, {1,1,3,1,4,1},
	{1,1,4,1,3,1}, {3,1,1,1,4,1}, {4,1,1,1,3,1}, {2,1,1,4,1,2}, {2,1,1,2,1,4},
	{2,1,1,2,3,2},
};

static const uint8_t code128_stop[7] = {2, 3, 3, 1, 1, 1, 2};

static int match_code128_sym(const uint16_t *r)
{
	uint32_t total = 0;

	for (int k = 0; k < 6; k++) {
		total += r[k];
	}
	if (total < 6) {
		return -1;
	}

	int best_sym = -1;
	int best_err = INT_MAX;

	for (int s = 0; s < 106; s++) {
		int err = 0;

		for (int k = 0; k < 6; k++) {
			int expected = (int)(code128_pat[s][k] * total);
			int actual = (int)(r[k] * 11U);

			err += abs(actual - expected);
		}
		if (err < best_err) {
			best_err = err;
			best_sym = s;
		}
	}

	if (best_err > (int)(total * 5U)) {
		return -1;
	}
	return best_sym;
}

static bool match_code128_stop(const uint16_t *r)
{
	uint32_t total = 0;

	for (int k = 0; k < 7; k++) {
		total += r[k];
	}
	if (total < 7) {
		return false;
	}

	int err = 0;

	for (int k = 0; k < 7; k++) {
		int expected = (int)(code128_stop[k] * total);
		int actual = (int)(r[k] * 13U);

		err += abs(actual - expected);
	}
	return err <= (int)(total * 3U);
}

static bool try_code128(const uint16_t *runs, int nruns, uint8_t first_is_bar,
			char *fmt_out, size_t fmt_len,
			char *data_out, size_t data_len)
{
	for (int i = 0; i + 19 <= nruns; i++) {
		uint8_t is_bar = ((i & 1) == 0) ? first_is_bar : !first_is_bar;

		if (!is_bar) {
			continue;
		}

		int start_sym = match_code128_sym(&runs[i]);

		if (start_sym < 103 || start_sym > 105) {
			continue;
		}

		uint8_t syms[128];
		int nsyms = 0;

		syms[nsyms++] = (uint8_t)start_sym;
		int pos = i + 6;
		bool found_stop = false;

		while (pos + 7 <= nruns && nsyms < 127) {
			if (nsyms >= 3 && match_code128_stop(&runs[pos])) {
				uint32_t stop_tot = runs[pos] + runs[pos + 1] + runs[pos + 2] +
						    runs[pos + 3] + runs[pos + 4] + runs[pos + 5] +
						    runs[pos + 6];
				bool has_quiet = (pos + 7 == nruns) ||
						 ((uint32_t)runs[pos + 7] * 13U >= stop_tot * 4U);
				if (has_quiet) {
					found_stop = true;
					break;
				}
			}
			if (pos + 6 > nruns) {
				break;
			}
			int s = match_code128_sym(&runs[pos]);

			if (s < 0 || s >= 103) {
				break;
			}
			syms[nsyms++] = (uint8_t)s;
			pos += 6;
		}

		/* Need at least Start + 1 data + Check = 3 symbols */
		if (!found_stop || nsyms < 3) {
			continue;
		}

		/* Verify weighted modulo-103 checksum */
		uint32_t sum = syms[0];

		for (int k = 1; k < nsyms - 1; k++) {
			sum += (uint32_t)k * syms[k];
		}
		if ((sum % 103U) != syms[nsyms - 1]) {
			continue;
		}

		/* Decode symbols into ASCII */
		int set = (start_sym == 103) ? 0 : (start_sym == 104) ? 1 : 2; /* 0=A,1=B,2=C */
		bool shift_once = false;
		size_t out_idx = 0;

		for (int k = 1; k < nsyms - 1; k++) {
			uint8_t s = syms[k];
			int cur_set = set;

			if (shift_once) {
				cur_set = (set == 0) ? 1 : 0;
				shift_once = false;
			}

			if (cur_set == 2) {
				if (s < 100) {
					if (out_idx + 2 < data_len) {
						data_out[out_idx++] = (char)('0' + (s / 10));
						data_out[out_idx++] = (char)('0' + (s % 10));
					}
				} else if (s == 100) {
					set = 1;
				} else if (s == 101) {
					set = 0;
				}
			} else {
				if (s == 98) {
					shift_once = true;
				} else if (s == 99) {
					set = 2;
				} else if (s == 100 && cur_set == 0) {
					set = 1;
				} else if (s == 101 && cur_set == 1) {
					set = 0;
				} else if (s < 96) {
					char ch = 0;

					if (cur_set == 1) {
						ch = (char)(s + 32);
					} else {
						ch = (s < 64) ? (char)(s + 32) : (char)(s - 64);
					}
					if (ch >= 32 && ch <= 126 && out_idx + 1 < data_len) {
						data_out[out_idx++] = ch;
					}
				}
			}
		}

		if (out_idx == 0) {
			continue;
		}
		data_out[out_idx] = '\0';
		snprintf(fmt_out, fmt_len, "code_128");
		return true;
	}
	return false;
}

/* --------------------------------------------------------------------------
 * Code 39 Decoder
 * -------------------------------------------------------------------------- */

struct c39_entry {
	char ch;
	uint16_t mask; /* 9 bits, MSB=run[0], 1=wide, 0=narrow */
};

static const struct c39_entry code39_tbl[] = {
	{'0', 0x034}, {'1', 0x121}, {'2', 0x061}, {'3', 0x160}, {'4', 0x031},
	{'5', 0x130}, {'6', 0x070}, {'7', 0x025}, {'8', 0x124}, {'9', 0x064},
	{'A', 0x109}, {'B', 0x049}, {'C', 0x148}, {'D', 0x019}, {'E', 0x118},
	{'F', 0x058}, {'G', 0x00D}, {'H', 0x10C}, {'I', 0x04C}, {'J', 0x01C},
	{'K', 0x103}, {'L', 0x043}, {'M', 0x142}, {'N', 0x013}, {'O', 0x112},
	{'P', 0x052}, {'Q', 0x007}, {'R', 0x106}, {'S', 0x046}, {'T', 0x016},
	{'U', 0x181}, {'V', 0x0C1}, {'W', 0x1C0}, {'X', 0x091}, {'Y', 0x190},
	{'Z', 0x0D0}, {'-', 0x085}, {'.', 0x184}, {' ', 0x0C4}, {'$', 0x0A8},
	{'/', 0x0A2}, {'+', 0x08A}, {'%', 0x02A}, {'*', 0x094},
};

static char match_code39_char(const uint16_t *r)
{
	uint16_t mn = UINT16_MAX, mx = 0;

	for (int k = 0; k < 9; k++) {
		if (r[k] < mn) {
			mn = r[k];
		}
		if (r[k] > mx) {
			mx = r[k];
		}
	}
	if (mn == 0 || mx < (uint16_t)(mn * 3U / 2U)) {
		return 0;
	}

	uint16_t thresh = (uint16_t)(((uint32_t)mn + (uint32_t)mx) / 2U);
	uint16_t mask = 0;
	int wide_cnt = 0;

	for (int k = 0; k < 9; k++) {
		mask <<= 1;
		if (r[k] > thresh) {
			mask |= 1U;
			wide_cnt++;
		}
	}
	if (wide_cnt != 3) {
		return 0;
	}

	for (size_t i = 0; i < sizeof(code39_tbl) / sizeof(code39_tbl[0]); i++) {
		if (code39_tbl[i].mask == mask) {
			return code39_tbl[i].ch;
		}
	}
	return 0;
}

static bool try_code39(const uint16_t *runs, int nruns, uint8_t first_is_bar,
		       char *fmt_out, size_t fmt_len,
		       char *data_out, size_t data_len)
{
	for (int i = 0; i + 29 <= nruns; i++) {
		uint8_t is_bar = ((i & 1) == 0) ? first_is_bar : !first_is_bar;

		if (!is_bar) {
			continue;
		}

		if (match_code39_char(&runs[i]) != '*') {
			continue;
		}

		size_t out_idx = 0;
		int pos = i + 10; /* 9 runs + 1 inter-char narrow space */
		bool found_end = false;

		while (pos + 9 <= nruns) {
			char ch = match_code39_char(&runs[pos]);

			if (ch == 0) {
				break;
			}
			if (ch == '*') {
				found_end = true;
				break;
			}
			if (out_idx + 1 < data_len) {
				data_out[out_idx++] = ch;
			}
			pos += 10;
		}

		if (found_end && out_idx > 0) {
			data_out[out_idx] = '\0';
			snprintf(fmt_out, fmt_len, "code_39");
			return true;
		}
	}
	return false;
}

/* --------------------------------------------------------------------------
 * Public scanline driver (horizontal + vertical, forward + reverse)
 * -------------------------------------------------------------------------- */

static bool try_all_decoders(uint16_t *runs, int nruns, uint8_t first_is_bar,
			     char *fmt_out, size_t fmt_len,
			     char *data_out, size_t data_len)
{
	if (nruns < 20) {
		return false;
	}

	if (try_code128(runs, nruns, first_is_bar, fmt_out, fmt_len, data_out, data_len)) {
		return true;
	}
	if (try_ean13(runs, nruns, first_is_bar, fmt_out, fmt_len, data_out, data_len)) {
		return true;
	}
	if (try_ean8(runs, nruns, first_is_bar, fmt_out, fmt_len, data_out, data_len)) {
		return true;
	}
	if (try_code39(runs, nruns, first_is_bar, fmt_out, fmt_len, data_out, data_len)) {
		return true;
	}

	/* Try reversed scanline (upside-down 180-degree barcode) */
	for (int l = 0, r = nruns - 1; l < r; l++, r--) {
		uint16_t tmp = runs[l];

		runs[l] = runs[r];
		runs[r] = tmp;
	}
	uint8_t rev_first = (nruns & 1) ? first_is_bar : !first_is_bar;

	if (try_code128(runs, nruns, rev_first, fmt_out, fmt_len, data_out, data_len)) {
		return true;
	}
	if (try_ean13(runs, nruns, rev_first, fmt_out, fmt_len, data_out, data_len)) {
		return true;
	}
	if (try_ean8(runs, nruns, rev_first, fmt_out, fmt_len, data_out, data_len)) {
		return true;
	}
	if (try_code39(runs, nruns, rev_first, fmt_out, fmt_len, data_out, data_len)) {
		return true;
	}

	return false;
}

bool barcode1d_decode(const uint8_t *gray, int w, int h,
		      char *fmt_out, size_t fmt_len,
		      char *data_out, size_t data_len)
{
	if (!gray || w < 32 || h < 8) {
		return false;
	}

	static uint8_t line_buf[MAX_SCANLINE_LEN];
	static uint16_t runs[MAX_RUNS];

	/* 1. Horizontal scanlines */
	if (w <= MAX_SCANLINE_LEN) {
		const int num_lines = 19;

		for (int s = 0; s < num_lines; s++) {
			int y = (h * (s + 2)) / (num_lines + 3);
			uint8_t first_is_bar = 0;
			int nruns = extract_runs(&gray[y * w], w, runs, &first_is_bar);

			if (try_all_decoders(runs, nruns, first_is_bar,
					     fmt_out, fmt_len, data_out, data_len)) {
				return true;
			}
		}
	}

	/* 2. Vertical scanlines (for 90-degree rotated barcodes) */
	if (h <= MAX_SCANLINE_LEN) {
		const int num_lines = 15;

		for (int s = 0; s < num_lines; s++) {
			int x = (w * (s + 2)) / (num_lines + 3);

			for (int y = 0; y < h; y++) {
				line_buf[y] = gray[y * w + x];
			}

			uint8_t first_is_bar = 0;
			int nruns = extract_runs(line_buf, h, runs, &first_is_bar);

			if (try_all_decoders(runs, nruns, first_is_bar,
					     fmt_out, fmt_len, data_out, data_len)) {
				return true;
			}
		}
	}

	return false;
}
