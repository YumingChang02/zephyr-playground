#include "net_calendar.h"
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/sntp.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/tls_credentials.h>
#include <zephyr/net/http/client.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

LOG_MODULE_REGISTER(net_cal, LOG_LEVEL_INF);

static const char *const wday_names[] = {
	"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"
};

static void fill_day_headers(cal_schedule_t *sched, time_t base_epoch)
{
	for (int d = 0; d < CAL_TOTAL_DAYS; d++) {
		time_t t = base_epoch + (time_t)d * 86400;
		struct tm tm_d;
		gmtime_r(&t, &tm_d);
		snprintf(sched->days[d].date_str, sizeof(sched->days[d].date_str),
			 "%04d-%02d-%02d", tm_d.tm_year + 1900, tm_d.tm_mon + 1, tm_d.tm_mday);
		snprintf(sched->days[d].wday_str, sizeof(sched->days[d].wday_str),
			 "%s", wday_names[tm_d.tm_wday % 7]);
	}
}

static void utf8_trim_incomplete(char *s)
{
	size_t len = strlen(s);
	if (len == 0) {
		return;
	}
	size_t i = len;
	while (i > 0 && ((uint8_t)s[i - 1] & 0xC0) == 0x80) {
		i--;
	}
	if (i == 0) {
		s[0] = '\0';
		return;
	}
	uint8_t lead = (uint8_t)s[i - 1];
	size_t expected = 1;
	if ((lead & 0x80) == 0) {
		expected = 1;
	} else if ((lead & 0xE0) == 0xC0) {
		expected = 2;
	} else if ((lead & 0xF0) == 0xE0) {
		expected = 3;
	} else if ((lead & 0xF8) == 0xF0) {
		expected = 4;
	} else {
		s[i - 1] = '\0';
		return;
	}
	if ((len - (i - 1)) < expected) {
		s[i - 1] = '\0';
	}
}

static void add_event(cal_day_t *day, uint16_t s, uint16_t e, cal_source_t src,
		      bool all_day, const char *title)
{
	if (day->event_count >= CAL_MAX_EVENTS_DAY) {
		return;
	}
	cal_event_t *ev = &day->events[day->event_count++];
	ev->start_min = s;
	ev->end_min = e;
	ev->source = src;
	ev->all_day = all_day;
	snprintf(ev->title, sizeof(ev->title), "%s", title);
	utf8_trim_incomplete(ev->title);
}

static void sort_day_events(cal_day_t *day)
{
	for (int i = 0; i < day->event_count - 1; i++) {
		for (int j = i + 1; j < day->event_count; j++) {
			if (day->events[j].start_min < day->events[i].start_min) {
				cal_event_t tmp = day->events[i];
				day->events[i] = day->events[j];
				day->events[j] = tmp;
			}
		}
	}
}

void cal_load_sample_data(cal_schedule_t *sched, const struct tm *now_tm)
{
	memset(sched, 0, sizeof(*sched));
	sched->synced_from_net = false;
	sched->now_tm = *now_tm;

	struct tm tmp = *now_tm;
	time_t base_epoch = mktime(&tmp);
	if (base_epoch <= 0) {
		memset(&sched->now_tm, 0, sizeof(sched->now_tm));
		sched->now_tm.tm_year = 2026 - 1900;
		sched->now_tm.tm_mon = 11;
		sched->now_tm.tm_mday = 7;
		sched->now_tm.tm_hour = 15;
		sched->now_tm.tm_min = 30;
		sched->now_tm.tm_wday = 1;
		base_epoch = 1796657400;
	}
	fill_day_headers(sched, base_epoch);

	/* Days 0..6 (24h timeline panel) */
	add_event(&sched->days[0], 540, 600, CAL_SRC_EXCHANGE, false, "Standup");
	add_event(&sched->days[0], 630, 720, CAL_SRC_EXCHANGE, false, "FW Design Review");
	add_event(&sched->days[0], 840, 930, CAL_SRC_GOOGLE, false, "Dentist Appt");
	add_event(&sched->days[0], 1020, 1080, CAL_SRC_EXCHANGE, false, "1:1 Sync");

	add_event(&sched->days[1], 570, 660, CAL_SRC_EXCHANGE, false, "Sprint Plan");
	add_event(&sched->days[1], 750, 810, CAL_SRC_GOOGLE, false, "Lunch w/ Alex");
	add_event(&sched->days[1], 1110, 1200, CAL_SRC_GOOGLE, false, "Gym");

	add_event(&sched->days[2], 600, 720, CAL_SRC_EXCHANGE, false, "Arch Sync");
	add_event(&sched->days[2], 900, 990, CAL_SRC_EXCHANGE, false, "Vendor Call");

	add_event(&sched->days[3], 540, 600, CAL_SRC_EXCHANGE, false, "Release Triage");
	add_event(&sched->days[3], 840, 900, CAL_SRC_GOOGLE, false, "Car Service");
	add_event(&sched->days[3], 1080, 1170, CAL_SRC_EXCHANGE, false, "Demo Prep");

	add_event(&sched->days[4], 600, 690, CAL_SRC_EXCHANGE, false, "All-Hands");
	add_event(&sched->days[4], 960, 1050, CAL_SRC_GOOGLE, false, "School Pickup");

	add_event(&sched->days[5], 600, 780, CAL_SRC_GOOGLE, false, "Hiking Trip");
	add_event(&sched->days[6], 900, 1080, CAL_SRC_GOOGLE, false, "Family Dinner");

	/* Days 7..13 (Next Week panel, no time scale) */
	add_event(&sched->days[7], 540, 600, CAL_SRC_EXCHANGE, false, "Q4 Planning");
	add_event(&sched->days[7], 840, 900, CAL_SRC_GOOGLE, false, "Vet Visit");
	add_event(&sched->days[8], 600, 660, CAL_SRC_EXCHANGE, false, "Board Sync");
	add_event(&sched->days[9], 660, 720, CAL_SRC_EXCHANGE, false, "Security Audit");
	add_event(&sched->days[10], 780, 840, CAL_SRC_GOOGLE, false, "Flight Check-in");
	add_event(&sched->days[11], 0, 1440, CAL_SRC_EXCHANGE, true, "Company Offsite");
	add_event(&sched->days[12], 600, 720, CAL_SRC_GOOGLE, false, "Weekend Market");
	add_event(&sched->days[13], 900, 1020, CAL_SRC_GOOGLE, false, "Meal Prep");
}

#if IS_ENABLED(CONFIG_APP_ENABLE_NETWORK)

/* 256 KB ICS download buffer placed in 4 MB PSRAM */
#define ICS_BUF_CAP (256 * 1024)
#ifdef CONFIG_ESP_SPIRAM
__attribute__((section(".ext_ram.bss")))
#endif
static char ics_buf[ICS_BUF_CAP];

static K_SEM_DEFINE(wifi_connected_sem, 0, 1);
static K_SEM_DEFINE(ipv4_ready_sem, 0, 1);
static struct net_mgmt_event_callback wifi_cb;
static struct net_mgmt_event_callback ipv4_cb;

static void wifi_mgmt_handler(struct net_mgmt_event_callback *cb,
			      uint64_t mgmt_event, struct net_if *iface)
{
	ARG_UNUSED(cb);
	ARG_UNUSED(iface);
	if (mgmt_event == NET_EVENT_WIFI_CONNECT_RESULT) {
		k_sem_give(&wifi_connected_sem);
	} else if (mgmt_event == NET_EVENT_IPV4_ADDR_ADD) {
		k_sem_give(&ipv4_ready_sem);
	}
}

static int connect_wifi(void)
{
	if (strlen(CONFIG_APP_WIFI_SSID) == 0) {
		LOG_WRN("APP_WIFI_SSID is empty; skipping network sync");
		return -EINVAL;
	}

	struct net_if *iface = net_if_get_default();
	if (!iface) {
		return -ENODEV;
	}

	net_mgmt_init_event_callback(&wifi_cb, wifi_mgmt_handler,
				     NET_EVENT_WIFI_CONNECT_RESULT);
	net_mgmt_add_event_callback(&wifi_cb);

	net_mgmt_init_event_callback(&ipv4_cb, wifi_mgmt_handler,
				     NET_EVENT_IPV4_ADDR_ADD);
	net_mgmt_add_event_callback(&ipv4_cb);

	struct wifi_connect_req_params params = {
		.ssid = (const uint8_t *)CONFIG_APP_WIFI_SSID,
		.ssid_length = strlen(CONFIG_APP_WIFI_SSID),
		.psk = (const uint8_t *)CONFIG_APP_WIFI_PSK,
		.psk_length = strlen(CONFIG_APP_WIFI_PSK),
		.channel = CONFIG_APP_WIFI_CHANNEL == 0 ? WIFI_CHANNEL_ANY : CONFIG_APP_WIFI_CHANNEL,
		.security = strlen(CONFIG_APP_WIFI_PSK) > 0 ? WIFI_SECURITY_TYPE_PSK : WIFI_SECURITY_TYPE_NONE,
		.band = WIFI_FREQ_BAND_2_4_GHZ,
		.mfp = WIFI_MFP_OPTIONAL,
	};

	LOG_INF("Connecting to Wi-Fi SSID: %s", CONFIG_APP_WIFI_SSID);
	int ret = net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &params, sizeof(params));
	if (ret) {
		return ret;
	}

	if (k_sem_take(&wifi_connected_sem, K_SECONDS(15)) != 0 ||
	    k_sem_take(&ipv4_ready_sem, K_SECONDS(15)) != 0) {
		LOG_ERR("Wi-Fi / DHCP timeout");
		net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);
		net_if_down(iface);
		return -ETIMEDOUT;
	}

	LOG_INF("Wi-Fi connected and IPv4 ready");
	return 0;
}

static void disconnect_wifi(void)
{
	struct net_if *iface = net_if_get_default();
	if (!iface) {
		return;
	}
	net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);
	net_if_down(iface);
	LOG_INF("Wi-Fi disconnected to save power");
}

static int sync_sntp_time(struct tm *out_tm)
{
	static const char *const ntp_servers[] = {
		"time.google.com", "time.cloudflare.com", "pool.ntp.org"
	};
	struct sntp_time sntp_t;
	int ret = -ETIMEDOUT;

	for (size_t i = 0; i < ARRAY_SIZE(ntp_servers); i++) {
		ret = sntp_simple(ntp_servers[i], 3000, &sntp_t);
		if (ret == 0) {
			time_t local_epoch = (time_t)sntp_t.seconds +
					     (time_t)CONFIG_APP_TZ_OFFSET_MINUTES * 60;
			gmtime_r(&local_epoch, out_tm);
			LOG_INF("SNTP (%s) local time: %04d-%02d-%02d %02d:%02d",
				ntp_servers[i],
				out_tm->tm_year + 1900, out_tm->tm_mon + 1, out_tm->tm_mday,
				out_tm->tm_hour, out_tm->tm_min);
			return 0;
		}
	}
	LOG_WRN("SNTP sync failed on all servers (%d)", ret);
	return ret;
}

static bool parse_http_date_header(const char *hdr_block, struct tm *out_local_tm)
{
	const char *d = strstr(hdr_block, "\r\nDate:");
	if (!d) {
		d = strstr(hdr_block, "\r\ndate:");
	}
	if (!d) {
		return false;
	}
	d += 7;
	while (*d == ' ') d++;

	/* Format: "Tue, 08 Dec 2026 13:55:00 GMT" */
	char mon_str[4] = {0};
	int dy = 0, yr = 0, hr = 0, mn = 0, sc = 0;
	if (sscanf(d, "%*3s, %d %3s %d %d:%d:%d", &dy, mon_str, &yr, &hr, &mn, &sc) != 6) {
		return false;
	}
	static const char *const months = "JanFebMarAprMayJunJulAugSepOctNovDec";
	const char *mpos = strstr(months, mon_str);
	if (!mpos) {
		return false;
	}
	int mo = (int)((mpos - months) / 3);
	struct tm utc_tm = {
		.tm_year = yr - 1900,
		.tm_mon = mo,
		.tm_mday = dy,
		.tm_hour = hr,
		.tm_min = mn,
		.tm_sec = sc,
	};
	time_t local_ep = mktime(&utc_tm) + (time_t)CONFIG_APP_TZ_OFFSET_MINUTES * 60;
	gmtime_r(&local_ep, out_local_tm);
	LOG_INF("HTTP Date local time: %04d-%02d-%02d %02d:%02d",
		out_local_tm->tm_year + 1900, out_local_tm->tm_mon + 1,
		out_local_tm->tm_mday, out_local_tm->tm_hour, out_local_tm->tm_min);
	return true;
}

static int fetch_url(const char *url, char *resp_buf, size_t resp_cap,
		     size_t *out_len, struct tm *fallback_local_tm)
{
	bool use_tls = false;
	const char *host_start = NULL;
	char port[8] = "80";

	if (strncmp(url, "https://", 8) == 0) {
		use_tls = true;
		host_start = url + 8;
		strcpy(port, "443");
	} else if (strncmp(url, "http://", 7) == 0) {
		host_start = url + 7;
	} else {
		LOG_ERR("Unsupported URL scheme: %s", url);
		return -EINVAL;
	}

	const char *path_start = strchr(host_start, '/');
	const char *path = path_start ? path_start : "/";

	char host[128] = {0};
	size_t host_len = path_start ? (size_t)(path_start - host_start) : strlen(host_start);
	if (host_len == 0 || host_len >= sizeof(host)) {
		return -EINVAL;
	}
	memcpy(host, host_start, host_len);

	char *colon = strchr(host, ':');
	if (colon) {
		*colon = '\0';
		snprintf(port, sizeof(port), "%s", colon + 1);
	}

	LOG_INF("Fetching %s:%s (tls=%d)", host, port, use_tls);

	struct zsock_addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_STREAM };
	struct zsock_addrinfo *res = NULL;
	int ret = zsock_getaddrinfo(host, port, &hints, &res);
	if (ret != 0 || !res) {
		LOG_ERR("DNS failed for %s (%d)", host, ret);
		return -EHOSTUNREACH;
	}

	int proto = use_tls ? IPPROTO_TLS_1_2 : res->ai_protocol;
	int sock = zsock_socket(res->ai_family, res->ai_socktype, proto);
	if (sock < 0) {
		LOG_ERR("Socket create failed (%d)", errno);
		zsock_freeaddrinfo(res);
		return -errno;
	}

	struct timeval tv = { .tv_sec = 15, .tv_usec = 0 };
	zsock_setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	zsock_setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

	if (use_tls) {
		int verify = TLS_PEER_VERIFY_NONE;
		zsock_setsockopt(sock, SOL_TLS, TLS_PEER_VERIFY, &verify, sizeof(verify));
		zsock_setsockopt(sock, SOL_TLS, TLS_HOSTNAME, host, strlen(host));
	}

	LOG_INF("Connecting to %s:%s...", host, port);
	ret = zsock_connect(sock, res->ai_addr, res->ai_addrlen);
	zsock_freeaddrinfo(res);
	if (ret < 0) {
		LOG_ERR("Connect failed to %s:%s (errno=%d)", host, port, errno);
		zsock_close(sock);
		return -errno;
	}

	LOG_INF("Connected! Sending HTTP GET...");
	char req_hdr[512];
	int req_len = snprintf(req_hdr, sizeof(req_hdr),
			       "GET %s HTTP/1.0\r\n"
			       "Host: %s\r\n"
			       "User-Agent: ESP32-EPaper-Cal/1.0\r\n"
			       "Connection: close\r\n\r\n",
			       path, host);
	if (req_len <= 0 || req_len >= (int)sizeof(req_hdr)) {
		zsock_close(sock);
		return -EINVAL;
	}

	LOG_INF("HTTP GET (%d bytes), calling zsock_send...", req_len);
	int sent = 0;
	while (sent < req_len) {
		int n = zsock_send(sock, req_hdr + sent, req_len - sent, 0);
		if (n <= 0) {
			LOG_ERR("HTTP send failed (errno=%d)", errno);
			zsock_close(sock);
			return -EIO;
		}
		sent += n;
	}
	LOG_INF("zsock_send done (%d bytes), reading response...", sent);

	/* Read full HTTP response via stack buffer into PSRAM */
	size_t total = 0;
	char rx_tmp[1024];
	while (total + 1 < resp_cap) {
		struct zsock_pollfd pfd = { .fd = sock, .events = ZSOCK_POLLIN };
		int pret = zsock_poll(&pfd, 1, 8000);
		if (pret == 0) {
			LOG_WRN("zsock_poll timeout after %zu bytes", total);
			break;
		}
		if (pret < 0) {
			LOG_ERR("zsock_poll error %d (errno=%d)", pret, errno);
			break;
		}
		if (total == 0) {
			LOG_INF("zsock_poll=%d revents=0x%x, calling zsock_recv...", pret, pfd.revents);
		}
		size_t chunk = MIN(sizeof(rx_tmp), resp_cap - 1 - total);
		int n = zsock_recv(sock, rx_tmp, chunk, 0);
		if (total == 0) {
			LOG_INF("First zsock_recv returned %d (errno=%d)", n, errno);
		}
		if (n < 0) {
			if (errno == EAGAIN || errno == EWOULDBLOCK) {
				LOG_WRN("HTTP recv timeout after %zu bytes", total);
			} else {
				LOG_ERR("HTTP recv error (errno=%d) after %zu bytes", errno, total);
			}
			break;
		}
		if (n == 0) {
			break; /* EOF */
		}
		memcpy(resp_buf + total, rx_tmp, (size_t)n);
		total += (size_t)n;
	}
	resp_buf[total] = '\0';
	zsock_close(sock);

	if (total == 0) {
		LOG_ERR("Empty HTTP response");
		return -EIO;
	}

	int status = 0;
	sscanf(resp_buf, "HTTP/%*s %d", &status);
	char *body = strstr(resp_buf, "\r\n\r\n");
	if (!body) {
		LOG_ERR("Malformed HTTP response (status=%d, total=%zu)", status, total);
		return -EIO;
	}
	*body = '\0';
	if (fallback_local_tm) {
		parse_http_date_header(resp_buf, fallback_local_tm);
	}
	body += 4;
	size_t body_len = total - (size_t)(body - resp_buf);
	memmove(resp_buf, body, body_len);
	resp_buf[body_len] = '\0';

	LOG_INF("HTTP GET done: status=%d body=%zu bytes", status, body_len);
	if (out_len) {
		*out_len = body_len;
	}
	return (status >= 200 && status < 300) ? 0 : -EIO;
}

/* ---- RFC 5545 iCalendar (.ics) Parser ---- */

static void unfold_ics(char *buf, size_t *len)
{
	/* RFC 5545: CRLF followed by space or tab is a line fold */
	char *r = buf;
	char *w = buf;
	char *end = buf + *len;
	while (r < end) {
		if (r + 2 < end && r[0] == '\r' && r[1] == '\n' && (r[2] == ' ' || r[2] == '\t')) {
			r += 3;
		} else if (r + 1 < end && r[0] == '\n' && (r[1] == ' ' || r[1] == '\t')) {
			r += 2;
		} else {
			*w++ = *r++;
		}
	}
	*w = '\0';
	*len = (size_t)(w - buf);
}

static bool parse_ics_dt(const char *val, time_t *out_local_ep, bool *out_all_day)
{
	/* Formats: YYYYMMDD or YYYYMMDDTHHMMSS[Z] */
	int yr, mo, dy, hr = 0, mn = 0, sc = 0;
	if (sscanf(val, "%4d%2d%2d", &yr, &mo, &dy) != 3) {
		return false;
	}
	struct tm t = {
		.tm_year = yr - 1900,
		.tm_mon = mo - 1,
		.tm_mday = dy,
	};

	const char *tpos = strchr(val, 'T');
	if (!tpos) {
		*out_local_ep = mktime(&t);
		*out_all_day = true;
		return true;
	}

	sscanf(tpos + 1, "%2d%2d%2d", &hr, &mn, &sc);
	t.tm_hour = hr;
	t.tm_min = mn;
	t.tm_sec = sc;
	time_t ep = mktime(&t);
	if (strchr(val, 'Z') != NULL) {
		ep += (time_t)CONFIG_APP_TZ_OFFSET_MINUTES * 60;
	}
	*out_local_ep = ep;
	*out_all_day = false;
	return true;
}

static const char *skip_ws_and_zw(const char *s)
{
	while (*s) {
		const uint8_t *u = (const uint8_t *)s;
		if (u[0] == ' ' || u[0] == '\t') {
			s += 1;
		} else if (u[0] == 0xC2 && u[1] == 0xA0) {
			/* NBSP (U+00A0) */
			s += 2;
		} else if (u[0] == 0xE2 && u[1] == 0x80 && (u[2] >= 0x8B && u[2] <= 0x8F)) {
			/* ZWSP / ZWNJ / ZWJ / LRM / RLM (U+200B..U+200F) */
			s += 3;
		} else if (u[0] == 0xEF && u[1] == 0xBB && u[2] == 0xBF) {
			/* UTF-8 BOM (U+FEFF) */
			s += 3;
		} else {
			break;
		}
	}
	return s;
}

static void unescape_ics_text(const char *src, char *dst, size_t dst_sz)
{
	src = skip_ws_and_zw(src);
	if (*src == '[') {
		const char *rb = strchr(src + 1, ']');
		if (rb != NULL) {
			const char *after = skip_ws_and_zw(rb + 1);
			if (*after != '\0') {
				src = after;
			}
		}
	}

	size_t w = 0;
	while (*src && w + 1 < dst_sz) {
		const uint8_t *u = (const uint8_t *)src;
		if (u[0] == 0xE2 && u[1] == 0x80 && (u[2] >= 0x8B && u[2] <= 0x8F)) {
			src += 3;
			continue;
		}
		if (src[0] == '\\' && src[1] != '\0') {
			if (src[1] == 'n' || src[1] == 'N') {
				dst[w++] = ' ';
			} else {
				dst[w++] = src[1];
			}
			src += 2;
		} else {
			dst[w++] = *src++;
		}
	}
	dst[w] = '\0';
}

static void place_event_in_window(cal_schedule_t *sched, time_t local_midnight,
				  time_t ev_start, time_t ev_end, cal_source_t src,
				  bool all_day, const char *summary)
{
	time_t win_end = local_midnight + CAL_TOTAL_DAYS * 86400;
	if (ev_end <= local_midnight || ev_start >= win_end) {
		return;
	}
	if (ev_start < local_midnight) {
		ev_start = local_midnight;
	}
	int day_idx = (int)((ev_start - local_midnight) / 86400);
	if (day_idx < 0 || day_idx >= CAL_TOTAL_DAYS) {
		return;
	}
	uint16_t s_min = (uint16_t)(((ev_start - local_midnight) % 86400) / 60);
	uint16_t e_min = all_day ? 1440 : (uint16_t)(((ev_end - local_midnight) % 86400) / 60);
	if (!all_day && ev_end > local_midnight + (day_idx + 1) * 86400) {
		e_min = 1440;
	}
	if (e_min <= s_min) {
		e_min = MIN(s_min + 30, 1440);
	}
	add_event(&sched->days[day_idx], s_min, e_min, src, all_day, summary);
}

static void parse_ics_into_schedule(char *buf, size_t len, cal_schedule_t *sched,
				    time_t local_midnight, cal_source_t src)
{
	unfold_ics(buf, &len);

	bool in_event = false;
	time_t dt_start = 0, dt_end = 0;
	bool has_start = false, has_end = false, all_day = false;
	char summary[CAL_TITLE_LEN] = "Event";
	char rrule[96] = {0};

	char *saveptr = NULL;
	char *line = strtok_r(buf, "\r\n", &saveptr);
	int added = 0;

	while (line) {
		if (strcmp(line, "BEGIN:VEVENT") == 0) {
			in_event = true;
			has_start = false;
			has_end = false;
			all_day = false;
			dt_start = 0;
			dt_end = 0;
			strcpy(summary, "Event");
			rrule[0] = '\0';
		} else if (strcmp(line, "END:VEVENT") == 0 && in_event) {
			in_event = false;
			if (has_start) {
				if (!has_end) {
					dt_end = dt_start + (all_day ? 86400 : 3600);
				}
				time_t dur = dt_end - dt_start;

				/* Handle basic DAILY / WEEKLY RRULE within our 14-day window */
				int step_days = 0;
				if (strstr(rrule, "FREQ=WEEKLY")) step_days = 7;
				else if (strstr(rrule, "FREQ=DAILY")) step_days = 1;

				if (step_days > 0 && dt_start < local_midnight + CAL_TOTAL_DAYS * 86400) {
					time_t until_ep = local_midnight + CAL_TOTAL_DAYS * 86400;
					const char *u = strstr(rrule, "UNTIL=");
					if (u) {
						bool dummy = false;
						parse_ics_dt(u + 6, &until_ep, &dummy);
					}
					time_t cur = dt_start;
					if (cur < local_midnight) {
						time_t diff_days = (local_midnight - cur) / 86400;
						cur += (diff_days / step_days) * step_days * 86400;
					}
					for (int k = 0; k < 20 && cur < until_ep &&
							cur < local_midnight + CAL_TOTAL_DAYS * 86400; k++) {
						if (cur + dur > local_midnight) {
							place_event_in_window(sched, local_midnight, cur,
									      cur + dur, src, all_day, summary);
							added++;
						}
						cur += (time_t)step_days * 86400;
					}
				} else {
					place_event_in_window(sched, local_midnight, dt_start,
							      dt_end, src, all_day, summary);
					added++;
				}
			}
		} else if (in_event) {
			if (strncmp(line, "DTSTART", 7) == 0) {
				char *colon = strchr(line, ':');
				if (colon) {
					has_start = parse_ics_dt(colon + 1, &dt_start, &all_day);
				}
			} else if (strncmp(line, "DTEND", 5) == 0) {
				char *colon = strchr(line, ':');
				if (colon) {
					bool dummy = false;
					has_end = parse_ics_dt(colon + 1, &dt_end, &dummy);
				}
			} else if (strncmp(line, "SUMMARY", 7) == 0) {
				char *colon = strchr(line, ':');
				if (colon) {
					unescape_ics_text(colon + 1, summary, sizeof(summary));
				}
			} else if (strncmp(line, "RRULE:", 6) == 0) {
				snprintf(rrule, sizeof(rrule), "%s", line + 6);
			}
		}
		line = strtok_r(NULL, "\r\n", &saveptr);
	}

	LOG_INF("Parsed %d events from %s ICS", added,
		src == CAL_SRC_GOOGLE ? "Google" : "Exchange");
}

#endif /* CONFIG_APP_ENABLE_NETWORK */

int cal_sync_network(cal_schedule_t *sched)
{
	struct tm now_tm = {
		.tm_year = 2026 - 1900,
		.tm_mon = 11,
		.tm_mday = 7,
		.tm_hour = 15,
		.tm_min = 30,
		.tm_wday = 1,
	};

#if IS_ENABLED(CONFIG_APP_ENABLE_NETWORK)
	if (connect_wifi() == 0) {
		bool time_ok = (sync_sntp_time(&now_tm) == 0);

		bool has_g = strlen(CONFIG_APP_GOOGLE_ICS_URL) > 0;
		bool has_e = strlen(CONFIG_APP_EXCHANGE_ICS_URL) > 0;
		if (!has_g && !has_e) {
			disconnect_wifi();
			cal_load_sample_data(sched, &now_tm);
			LOG_WRN("No ICS URLs configured; showing sample schedule");
			return 0;
		}

		size_t g_len = 0, e_len = 0;
		struct tm http_tm = now_tm;
		bool got_g = has_g && (fetch_url(CONFIG_APP_GOOGLE_ICS_URL, ics_buf,
						 ICS_BUF_CAP, &g_len, time_ok ? NULL : &http_tm) == 0);
		if (!time_ok && got_g) {
			now_tm = http_tm;
			time_ok = true;
		}

		cal_load_sample_data(sched, &now_tm);
		struct tm loc_mid = now_tm;
		loc_mid.tm_hour = 0;
		loc_mid.tm_min = 0;
		loc_mid.tm_sec = 0;
		time_t local_midnight = mktime(&loc_mid);

		for (int d = 0; d < CAL_TOTAL_DAYS; d++) {
			sched->days[d].event_count = 0;
			memset(sched->days[d].events, 0, sizeof(sched->days[d].events));
		}

		bool any_ok = false;
		if (got_g) {
			parse_ics_into_schedule(ics_buf, g_len, sched, local_midnight, CAL_SRC_GOOGLE);
			any_ok = true;
		}
		if (has_e && fetch_url(CONFIG_APP_EXCHANGE_ICS_URL, ics_buf,
				       ICS_BUF_CAP, &e_len, time_ok ? NULL : &http_tm) == 0) {
			if (!time_ok) {
				now_tm = http_tm;
				cal_load_sample_data(sched, &now_tm);
			}
			parse_ics_into_schedule(ics_buf, e_len, sched, local_midnight, CAL_SRC_EXCHANGE);
			any_ok = true;
		}

		if (any_ok) {
			disconnect_wifi();
			for (int d = 0; d < CAL_TOTAL_DAYS; d++) {
				sort_day_events(&sched->days[d]);
			}
			sched->synced_from_net = true;
			return 0;
		}

		disconnect_wifi();
		cal_load_sample_data(sched, &now_tm);
		return -EIO;
	}
#endif

	cal_load_sample_data(sched, &now_tm);
	return -ENOTCONN;
}
