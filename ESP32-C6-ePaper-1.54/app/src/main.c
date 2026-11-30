/*
 * ESP32-C6-ePaper-1.54 QR Code Generator & Deep Sleep App
 *
 * Flow:
 * 1. Wake up from Deep Sleep on PWR Button (GPIO 2).
 * 2. Start Wi-Fi SoftAP ("ESP32-ePaper-QR", IP: 192.168.4.1) with DHCP server.
 * 3. Serve a responsive mobile web interface:
 *    - Input text form.
 *    - Preview & Confirmation dialog ("make user confirm input text before applying display qr").
 *    - Upon confirmation, POST /print_qr initiates rendering.
 * 4. Generate QR code matrix and render to EPD 1.54" (200x200 SSD1681).
 * 5. Safely put EPD into deep sleep and power-gate off via TCA9554 EXIO0.
 * 6. Configure GPIO 2 wake-up source and enter deep sleep mode.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/dhcpv4_server.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/poweroff.h>
#include <esp_sleep.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>

#include "epd1in54.h"
#include "qrcodegen.h"

#define socket(f, t, p)             zsock_socket(f, t, p)
#define bind(s, a, l)               zsock_bind(s, a, l)
#define listen(s, b)                zsock_listen(s, b)
#define accept(s, a, l)             zsock_accept(s, a, l)
#define send(s, b, l, f)            zsock_send(s, b, l, f)
#define recv(s, b, l, f)            zsock_recv(s, b, l, f)
#define close(s)                    zsock_close(s)
#define recvfrom(s, b, l, f, a, al) zsock_recvfrom(s, b, l, f, a, al)
#define sendto(s, b, l, f, a, al)   zsock_sendto(s, b, l, f, a, al)
#define setsockopt(s, l, o, v, len) zsock_setsockopt(s, l, o, v, len)

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define AP_SSID         "ESP32-ePaper-QR"
#define AP_IP_STR       "192.168.4.1"
#define AP_NETMASK_STR  "255.255.255.0"
#define HTTP_PORT       80
#define INACTIVITY_TIMEOUT_SEC 180 /* 3 minutes inactivity timeout */
#define WAKEUP_PIN      GPIO_NUM_2  /* Onboard PWR button */

#define LED_NODE DT_ALIAS(user_led)
#if DT_NODE_HAS_STATUS(LED_NODE, okay)
static const struct gpio_dt_spec user_led = GPIO_DT_SPEC_GET(LED_NODE, gpios);
#define HAS_USER_LED 1
#else
#define HAS_USER_LED 0
#endif

enum led_state {
	LED_OFF,
	LED_BLINKING_FAST, /* Wi-Fi preparing / AP waiting */
	LED_SOLID_ON,      /* Wi-Fi station connected */
};

static enum led_state current_led_state = LED_OFF;
static struct k_work_delayable led_work;

static void led_work_handler(struct k_work *work)
{
#if HAS_USER_LED
	if (!gpio_is_ready_dt(&user_led)) {
		return;
	}

	switch (current_led_state) {
	case LED_BLINKING_FAST:
		gpio_pin_toggle_dt(&user_led);
		k_work_reschedule(&led_work, K_MSEC(250));
		break;
	case LED_SOLID_ON:
		gpio_pin_set_dt(&user_led, 1);
		break;
	case LED_OFF:
	default:
		gpio_pin_set_dt(&user_led, 0);
		break;
	}
#endif
}

static void led_set_state(enum led_state state)
{
	current_led_state = state;
#if HAS_USER_LED
	if (state == LED_SOLID_ON) {
		k_work_cancel_delayable(&led_work);
		gpio_pin_set_dt(&user_led, 1);
	} else if (state == LED_OFF) {
		k_work_cancel_delayable(&led_work);
		gpio_pin_set_dt(&user_led, 0);
	} else if (state == LED_BLINKING_FAST) {
		k_work_reschedule(&led_work, K_NO_WAIT);
	}
#endif
}

static void led_init(void)
{
#if HAS_USER_LED
	if (gpio_is_ready_dt(&user_led)) {
		gpio_pin_configure_dt(&user_led, GPIO_OUTPUT_INACTIVE);
		k_work_init_delayable(&led_work, led_work_handler);
	} else {
		LOG_WRN("User LED GPIO device not ready");
	}
#endif
}

/* Battery Monitoring via ADC (GPIO 0 / ADC Channel 0) */
#define ZEPHYR_USER_NODE DT_PATH(zephyr_user)
#if DT_NODE_HAS_PROP(ZEPHYR_USER_NODE, io_channels)
static const struct adc_dt_spec bat_adc_channel = ADC_DT_SPEC_GET_BY_IDX(ZEPHYR_USER_NODE, 0);
#define HAS_BAT_ADC 1
#else
#define HAS_BAT_ADC 0
#endif

static int read_battery_status(int *out_mv, int *out_percent)
{
#if HAS_BAT_ADC
	if (!adc_is_ready_dt(&bat_adc_channel)) {
		LOG_WRN("Battery ADC device not ready");
		return -ENODEV;
	}

	int err = adc_channel_setup_dt(&bat_adc_channel);
	if (err < 0) {
		LOG_ERR("Failed to setup ADC channel: %d", err);
		return err;
	}

	uint16_t sample_buffer = 0;
	struct adc_sequence sequence = {
		.buffer = &sample_buffer,
		.buffer_size = sizeof(sample_buffer),
	};
	(void)adc_sequence_init_dt(&bat_adc_channel, &sequence);

	err = adc_read_dt(&bat_adc_channel, &sequence);
	if (err < 0) {
		LOG_ERR("ADC read failed: %d", err);
		return err;
	}

	int32_t val_mv = sample_buffer;
	err = adc_raw_to_millivolts_dt(&bat_adc_channel, &val_mv);
	if (err < 0) {
		/* Fallback calculation with 12-bit ADC and ~2500mV max with 12dB atten */
		val_mv = (int32_t)(((uint32_t)sample_buffer * 2500) / 4095);
	}

	/* Official Waveshare formula: VbatVoltage = Calibrated_mV * 2 */
	int vbat_mv = (int)(val_mv * 2);

	/* Official Waveshare battery level curve: VOLT_FULL = 4.12V (4120mV), VOLT_EMPTY = 3.0V (3000mV) */
	const int VOLT_FULL = 4120;
	const int VOLT_EMPTY = 3000;
	int percent = 0;
	if (vbat_mv >= VOLT_FULL) {
		percent = 100;
	} else if (vbat_mv <= VOLT_EMPTY) {
		percent = 0;
	} else {
		percent = ((vbat_mv - VOLT_EMPTY) * 100) / (VOLT_FULL - VOLT_EMPTY);
	}

	LOG_INF("Battery ADC raw: %u, pin_mv: %d, vbat_mv: %d, percent: %d%%",
		sample_buffer, (int)val_mv, vbat_mv, percent);

	if (out_mv) *out_mv = vbat_mv;
	if (out_percent) *out_percent = percent;
	return 0;
#else
	if (out_mv) *out_mv = 0;
	if (out_percent) *out_percent = 0;
	return -ENOTSUP;
#endif
}

static struct net_if *ap_iface;
static struct wifi_connect_req_params ap_config;
static struct net_mgmt_event_callback wifi_mgmt_cb;
static struct k_sem qr_received_sem;
static char pending_qr_text[512];

#define MACSTR "%02X:%02X:%02X:%02X:%02X:%02X"

static void wifi_mgmt_event_handler(struct net_mgmt_event_callback *cb,
				    uint64_t mgmt_event,
				    struct net_if *iface)
{
	switch (mgmt_event) {
	case NET_EVENT_WIFI_AP_ENABLE_RESULT:
		LOG_INF("[SoftAP] AP Mode enabled successfully. SSID: '%s', IP: %s",
			AP_SSID, AP_IP_STR);
		break;
	case NET_EVENT_WIFI_AP_DISABLE_RESULT:
		LOG_INF("[SoftAP] AP Mode disabled.");
		break;
	case NET_EVENT_WIFI_AP_STA_CONNECTED: {
		struct wifi_ap_sta_info *sta_info = (struct wifi_ap_sta_info *)cb->info;
		if (sta_info) {
			LOG_INF("[SoftAP] >>> Station Connected: " MACSTR " (Link: %d, TWT: %d)",
				sta_info->mac[0], sta_info->mac[1], sta_info->mac[2],
				sta_info->mac[3], sta_info->mac[4], sta_info->mac[5],
				sta_info->link_mode, sta_info->twt_capable);
		} else {
			LOG_INF("[SoftAP] >>> Station Connected to AP!");
		}
		led_set_state(LED_SOLID_ON);
		break;
	}
	case NET_EVENT_WIFI_AP_STA_DISCONNECTED: {
		struct wifi_ap_sta_info *sta_info = (struct wifi_ap_sta_info *)cb->info;
		if (sta_info) {
			LOG_INF("[SoftAP] <<< Station Disconnected: " MACSTR,
				sta_info->mac[0], sta_info->mac[1], sta_info->mac[2],
				sta_info->mac[3], sta_info->mac[4], sta_info->mac[5]);
		} else {
			LOG_INF("[SoftAP] <<< Station Disconnected from AP.");
		}
		led_set_state(LED_BLINKING_FAST);
		break;
	}
	default:
		break;
	}
}

/* URL Decode utility */
static void urldecode(char *dst, const char *src)
{
	char a, b;
	while (*src) {
		if ((*src == '%') &&
		    ((a = src[1]) && (b = src[2])) &&
		    (isxdigit((int)a) && isxdigit((int)b))) {
			if (a >= 'a') a -= 'a' - 'A';
			if (a >= 'A') a -= ('A' - 10);
			else a -= '0';
			if (b >= 'a') b -= 'a' - 'A';
			if (b >= 'A') b -= ('A' - 10);
			else b -= '0';
			*dst++ = (char)(16 * a + b);
			src += 3;
		} else if (*src == '+') {
			*dst++ = ' ';
			src++;
		} else {
			*dst++ = *src++;
		}
	}
	*dst = '\0';
}

/* HTML Webpage with confirmation step & battery indicator */
static const char HTML_PART1[] =
"<!DOCTYPE html><html><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width, initial-scale=1.0'>"
"<title>ePaper QR Writer</title>"
"<style>"
"body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;margin:0;padding:20px;background:#f0f2f5;color:#333;display:flex;justify-content:center;}"
".card{background:#fff;border-radius:12px;padding:24px;box-shadow:0 4px 12px rgba(0,0,0,0.1);max-width:400px;width:100%;}"
"h2{margin-top:0;color:#1a73e8;text-align:center;}"
"p{font-size:14px;color:#666;line-height:1.4;text-align:center;}"
".bat-badge{display:flex;align-items:center;justify-content:center;gap:6px;background:#e8f0fe;border-radius:20px;padding:6px 12px;margin:10px auto 16px;width:fit-content;font-size:13px;font-weight:600;color:#1a73e8;}"
"textarea{width:100%;box-sizing:border-box;height:100px;padding:12px;border:1px solid #ccc;border-radius:8px;font-size:15px;resize:vertical;outline:none;}"
"textarea:focus{border-color:#1a73e8;box-shadow:0 0 0 2px rgba(26,115,232,0.2);}"
".btn{width:100%;background:#1a73e8;color:#fff;border:none;padding:14px;border-radius:8px;font-size:16px;font-weight:600;cursor:pointer;margin-top:16px;}"
".btn:active{background:#1557b0;}"
".modal{display:none;position:fixed;top:0;left:0;width:100%;height:100%;background:rgba(0,0,0,0.6);align-items:center;justify-content:center;z-index:99;}"
".modal-card{background:#fff;border-radius:12px;padding:24px;margin:20px;max-width:360px;width:100%;box-shadow:0 8px 24px rgba(0,0,0,0.2);}"
".preview-box{background:#f8f9fa;border:1px dashed #bbb;border-radius:6px;padding:12px;margin:12px 0;word-break:break-all;font-family:monospace;max-height:120px;overflow-y:auto;font-size:13px;}"
".btn-row{display:flex;gap:10px;margin-top:16px;}"
".btn-cancel{background:#e0e0e0;color:#333;}"
".btn-confirm{background:#28a745;color:#fff;}"
"</style></head><body>"
"<div class='card'>"
"<h2>ESP32-C6 ePaper QR</h2>";

static const char HTML_PART2[] =
"<p>Enter text or URL to print on the 1.54&quot; e-Paper display. Device enters deep sleep after printing.</p>"
"<textarea id='qrText' placeholder='https://example.com or any text...'></textarea>"
"<button class='btn' onclick='openConfirm()'>Review &amp; Print QR</button>"
"</div>"
"<div id='modal' class='modal'>"
"<div class='modal-card'>"
"<h3 style='margin-top:0'>Confirm Content</h3>"
"<p style='text-align:left'>Please verify your text carefully:</p>"
"<div id='preview' class='preview-box'></div>"
"<div class='btn-row'>"
"<button class='btn btn-cancel' onclick='closeConfirm()'>Edit</button>"
"<button class='btn btn-confirm' onclick='submitQR()'>Confirm &amp; Print</button>"
"</div></div></div>"
"<script>"
"function openConfirm(){"
" var t=document.getElementById('qrText').value.trim();"
" if(!t){alert('Please enter text first.');return;}"
" document.getElementById('preview').innerText=t;"
" document.getElementById('modal').style.display='flex';"
"}"
"function closeConfirm(){document.getElementById('modal').style.display='none';}"
"function submitQR(){"
" var t=document.getElementById('qrText').value;"
" var xhr=new XMLHttpRequest();"
" xhr.open('POST','/print_qr',true);"
" xhr.setRequestHeader('Content-Type','application/x-www-form-urlencoded');"
" xhr.onreadystatechange=function(){"
"  if(xhr.readyState===4){"
"   document.body.innerHTML='<div class=\"card\"><h2>Generating QR...</h2><p>Display updated! Device is now going to sleep to preserve battery.</p></div>';"
"  }"
" };"
" xhr.send('text='+encodeURIComponent(t));"
"}"
"</script></body></html>";

static const char SUCCESS_RESP[] =
"HTTP/1.1 200 OK\r\n"
"Content-Type: text/plain\r\n"
"Connection: close\r\n\r\n"
"OK";

static int send_all(int sock, const void *buf, size_t len)
{
	const char *p = (const char *)buf;
	while (len > 0) {
		int sent = send(sock, p, len, 0);
		if (sent <= 0) {
			if (errno == EAGAIN || errno == EWOULDBLOCK) {
				k_msleep(1);
				continue;
			}
			return -1;
		}
		p += sent;
		len -= sent;
	}
	return 0;
}

static void handle_http_client(int client_fd)
{
	char buffer[1024];
	int received = recv(client_fd, buffer, sizeof(buffer) - 1, 0);
	if (received <= 0) {
		close(client_fd);
		return;
	}
	buffer[received] = '\0';

	/* Log first line of HTTP request */
	char *eol = strstr(buffer, "\r\n");
	if (eol) *eol = '\0';
	LOG_INF("[HTTP] %s", buffer);
	if (eol) *eol = '\r';

	if (strncmp(buffer, "POST /print_qr", 14) == 0) {
		char *body = strstr(buffer, "\r\n\r\n");
		if (body) {
			body += 4;
			char *text_param = strstr(body, "text=");
			if (text_param) {
				text_param += 5;
				urldecode(pending_qr_text, text_param);
				LOG_INF("Received confirmed QR text: '%s'", pending_qr_text);
				send_all(client_fd, SUCCESS_RESP, strlen(SUCCESS_RESP));
				k_msleep(100);
				close(client_fd);
				k_sem_give(&qr_received_sem);
				return;
			}
		}
		send_all(client_fd, SUCCESS_RESP, strlen(SUCCESS_RESP));
	} else if (strncmp(buffer, "GET ", 4) == 0) {
		/* Windows NCSI connecttest check: return HTTP 200 with "Microsoft Connect Test" or redirect */
		if (strstr(buffer, "connecttest.txt")) {
			LOG_INF("Handling Windows NCSI probe");
			const char redir[] =
				"HTTP/1.1 302 Found\r\n"
				"Location: http://192.168.4.1/\r\n"
				"Content-Length: 0\r\n"
				"Connection: close\r\n\r\n";
			send_all(client_fd, redir, strlen(redir));
			close(client_fd);
			return;
		}

		/* Captive Portal redirect: if host requested isn't 192.168.4.1, redirect to http://192.168.4.1/ */
		char *host_hdr = strstr(buffer, "Host: ");
		if (host_hdr) {
			host_hdr += 6;
			char req_host[64];
			int hi = 0;
			while (host_hdr[hi] && host_hdr[hi] != '\r' && host_hdr[hi] != '\n' && host_hdr[hi] != ':' && hi < sizeof(req_host) - 1) {
				req_host[hi] = host_hdr[hi];
				hi++;
			}
			req_host[hi] = '\0';
			if (strcmp(req_host, AP_IP_STR) != 0 && strcmp(req_host, "localhost") != 0) {
				LOG_INF("Redirecting captive probe '%s' to http://%s/", req_host, AP_IP_STR);
				const char redir[] =
					"HTTP/1.1 302 Found\r\n"
					"Location: http://192.168.4.1/\r\n"
					"Content-Length: 0\r\n"
					"Connection: close\r\n\r\n";
				send_all(client_fd, redir, strlen(redir));
				close(client_fd);
				return;
			}
		}

		/* Read current battery voltage and percent */
		int vbat_mv = 0;
		int bat_pct = 0;
		char bat_html[128];
		if (read_battery_status(&vbat_mv, &bat_pct) == 0) {
			snprintf(bat_html, sizeof(bat_html),
				 "<div class='bat-badge'>&#x1F50B; Battery: %d.%02dV (%d%%)</div>",
				 vbat_mv / 1000, (vbat_mv % 1000) / 10, bat_pct);
		} else {
			snprintf(bat_html, sizeof(bat_html),
				 "<div class='bat-badge'>&#x1F50B; Battery: USB / N/A</div>");
		}

		/* Serve dynamic HTML on all GET requests (Captive Portal support) */
		int len = (sizeof(HTML_PART1) - 1) + strlen(bat_html) + (sizeof(HTML_PART2) - 1);
		char header[128];
		snprintf(header, sizeof(header),
			 "HTTP/1.1 200 OK\r\n"
			 "Content-Type: text/html\r\n"
			 "Content-Length: %d\r\n"
			 "Connection: close\r\n\r\n", len);
		send_all(client_fd, header, strlen(header));
		send_all(client_fd, HTML_PART1, sizeof(HTML_PART1) - 1);
		send_all(client_fd, bat_html, strlen(bat_html));
		send_all(client_fd, HTML_PART2, sizeof(HTML_PART2) - 1);
	} else {
		const char *not_found = "HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n";
		send_all(client_fd, not_found, strlen(not_found));
	}

	close(client_fd);
}

static void http_server_task(void *p1, void *p2, void *p3)
{
	int server_fd;
	struct sockaddr_in bind_addr;

	server_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
	if (server_fd < 0) {
		LOG_ERR("Failed to create socket: %d", errno);
		return;
	}

	int opt = 1;
	setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

	bind_addr.sin_family = AF_INET;
	bind_addr.sin_port = htons(HTTP_PORT);
	bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);

	if (bind(server_fd, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
		LOG_ERR("Failed to bind socket: %d", errno);
		close(server_fd);
		return;
	}

	if (listen(server_fd, 4) < 0) {
		LOG_ERR("Failed to listen on socket: %d", errno);
		close(server_fd);
		return;
	}

	LOG_INF("HTTP Server listening on port %d...", HTTP_PORT);

	while (1) {
		struct sockaddr_in client_addr;
		socklen_t client_addr_len = sizeof(client_addr);
		int client_fd = accept(server_fd, (struct sockaddr *)&client_addr, &client_addr_len);
		if (client_fd < 0) {
			LOG_ERR("Failed to accept client connection: %d", errno);
			continue;
		}
		handle_http_client(client_fd);
	}
}

static void dns_server_task(void *p1, void *p2, void *p3)
{
	int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if (sock < 0) {
		LOG_ERR("DNS socket failed: %d", errno);
		return;
	}

	struct sockaddr_in bind_addr = {
		.sin_family = AF_INET,
		.sin_port = htons(53),
		.sin_addr.s_addr = htonl(INADDR_ANY),
	};

	if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
		LOG_ERR("DNS bind failed: %d", errno);
		close(sock);
		return;
	}

	LOG_INF("Captive Portal DNS Server listening on port 53 (redirecting all domains to %s)...", AP_IP_STR);

	struct in_addr ap_ip;
	net_addr_pton(AF_INET, AP_IP_STR, &ap_ip);

	uint8_t buf[256];
	while (1) {
		struct sockaddr_in client_addr;
		socklen_t addr_len = sizeof(client_addr);
		int n = recvfrom(sock, buf, sizeof(buf), 0, (struct sockaddr *)&client_addr, &addr_len);
		if (n < 12) continue; // Minimum DNS query header

		/* Modify query header to create response: QR=1 (response), AA=1, RA=1 */
		buf[2] = 0x81;
		buf[3] = 0x80;
		/* Ancount = 1 */
		buf[6] = 0x00;
		buf[7] = 0x01;

		/* Locate end of question section */
		int q_end = 12;
		while (q_end < n && buf[q_end] != 0) {
			q_end += 1 + buf[q_end];
		}
		q_end += 5; // Skip null byte, QTYPE (2 bytes), and QCLASS (2 bytes)
		if (q_end > n) continue;

		int resp_len = q_end;
		/* Append answer: pointer to question name (0xc00c) */
		buf[resp_len++] = 0xc0;
		buf[resp_len++] = 0x0c;
		/* Type A (0x0001) */
		buf[resp_len++] = 0x00;
		buf[resp_len++] = 0x01;
		/* Class IN (0x0001) */
		buf[resp_len++] = 0x00;
		buf[resp_len++] = 0x01;
		/* TTL = 60s (0x0000003c) */
		buf[resp_len++] = 0x00;
		buf[resp_len++] = 0x00;
		buf[resp_len++] = 0x00;
		buf[resp_len++] = 0x3c;
		/* Data length = 4 */
		buf[resp_len++] = 0x00;
		buf[resp_len++] = 0x04;
		/* IPv4 Address */
		memcpy(&buf[resp_len], &ap_ip.s_addr, 4);
		resp_len += 4;

		sendto(sock, buf, resp_len, 0, (struct sockaddr *)&client_addr, addr_len);
	}
}

K_THREAD_DEFINE(dns_thread, 2048, dns_server_task, NULL, NULL, NULL, 7, 0, 0);
K_THREAD_DEFINE(http_thread, 4096, http_server_task, NULL, NULL, NULL, 7, 0, 0);

static int start_softap(void)
{
	ap_iface = net_if_get_default();
	if (!ap_iface) {
		LOG_ERR("No network interface available");
		return -ENODEV;
	}

	struct in_addr ip_addr, netmask_addr;
	if (net_addr_pton(AF_INET, AP_IP_STR, &ip_addr) < 0 ||
	    net_addr_pton(AF_INET, AP_NETMASK_STR, &netmask_addr) < 0) {
		LOG_ERR("Invalid IP / Netmask strings");
		return -EINVAL;
	}

	net_if_ipv4_set_gw(ap_iface, &ip_addr);
	if (net_if_ipv4_addr_add(ap_iface, &ip_addr, NET_ADDR_MANUAL, 0) == NULL) {
		LOG_ERR("Failed to set IP address");
	}
	if (!net_if_ipv4_set_netmask_by_addr(ap_iface, &ip_addr, &netmask_addr)) {
		LOG_ERR("Failed to set netmask");
	}

	/* Starting IPv4 address for DHCP pool (192.168.4.10) */
	struct in_addr pool_start = ip_addr;
	pool_start.s_addr = htonl(ntohl(ip_addr.s_addr) + 9);

	if (net_dhcpv4_server_start(ap_iface, &pool_start) != 0) {
		LOG_ERR("DHCP server failed to start");
		return -EIO;
	}
	LOG_INF("DHCP server started on %s", AP_IP_STR);

	ap_config.ssid = (const uint8_t *)AP_SSID;
	ap_config.ssid_length = strlen(AP_SSID);
	ap_config.psk = NULL;
	ap_config.psk_length = 0;
	ap_config.security = WIFI_SECURITY_TYPE_NONE;
	ap_config.channel = 1; /* Fixed Channel 1: Windows fails to negotiate when set to ANY/0 */
	ap_config.band = WIFI_FREQ_BAND_2_4_GHZ;

	/* Register Wi-Fi AP events callback */
	net_mgmt_init_event_callback(&wifi_mgmt_cb, wifi_mgmt_event_handler,
				     NET_EVENT_WIFI_AP_ENABLE_RESULT |
				     NET_EVENT_WIFI_AP_DISABLE_RESULT |
				     NET_EVENT_WIFI_AP_STA_CONNECTED |
				     NET_EVENT_WIFI_AP_STA_DISCONNECTED);
	net_mgmt_add_event_callback(&wifi_mgmt_cb);

	int ret = net_mgmt(NET_REQUEST_WIFI_AP_ENABLE, ap_iface, &ap_config,
			   sizeof(struct wifi_connect_req_params));
	if (ret) {
		LOG_ERR("Failed to enable SoftAP: %d", ret);
		return ret;
	}

	LOG_INF("SoftAP '%s' started! Connect mobile device to http://%s", AP_SSID, AP_IP_STR);
	return 0;
}

static void render_qr_to_epd(const char *text)
{
	uint8_t qrcode[qrcodegen_BUFFER_LEN_MAX];
	uint8_t tempBuffer[qrcodegen_BUFFER_LEN_MAX];

	bool ok = qrcodegen_encodeText(text, tempBuffer, qrcode,
				       qrcodegen_Ecc_LOW,
				       qrcodegen_VERSION_MIN, 10,
				       qrcodegen_Mask_AUTO, true);
	if (!ok) {
		LOG_ERR("Failed to encode QR code for text: %s", text);
		return;
	}

	int qr_size = qrcodegen_getSize(qrcode);
	LOG_INF("Generated QR Code size: %d x %d modules", qr_size, qr_size);

	/* Determine module pixel scaling (e.g. 1.54" is 200x200) */
	int scale = (EPD_WIDTH - 20) / qr_size;
	if (scale < 1) scale = 1;

	int total_qr_px = qr_size * scale;
	int offset_x = (EPD_WIDTH - total_qr_px) / 2;
	int offset_y = (EPD_HEIGHT - total_qr_px) / 2;

	epd_clear_white();

	/* Draw QR modules into EPD buffer */
	for (int y = 0; y < qr_size; y++) {
		for (int x = 0; x < qr_size; x++) {
			bool black = qrcodegen_getModule(qrcode, x, y);
			if (black) {
				for (int dy = 0; dy < scale; dy++) {
					for (int dx = 0; dx < scale; dx++) {
						epd_draw_pixel(offset_x + x * scale + dx,
							       offset_y + y * scale + dy,
							       true);
					}
				}
			}
		}
	}

	LOG_INF("Refreshing E-Paper display...");
	epd_display_frame();
	LOG_INF("E-Paper display update complete.");
}

static void enter_deep_sleep(void)
{
	led_set_state(LED_OFF);

	LOG_INF("Putting EPD into deep sleep and cutting power rail...");
	epd_deep_sleep();
	epd_power_off();

	LOG_INF("Configuring Wakeup Source on PWR button (GPIO %d LOW)...", WAKEUP_PIN);
	esp_sleep_enable_ext1_wakeup(1ULL << WAKEUP_PIN, ESP_EXT1_WAKEUP_ANY_LOW);

	LOG_INF("Entering Deep Sleep now. Press PWR button to wake up.");
	k_msleep(100);

	sys_poweroff();
}

int main(void)
{
	k_sem_init(&qr_received_sem, 0, 1);

	esp_sleep_wakeup_cause_t wakeup_cause = esp_sleep_get_wakeup_cause();
	LOG_INF("=== ESP32-C6-ePaper-1.54 QR System Started ===");
	LOG_INF("Wakeup cause: %d", wakeup_cause);

	/* Initialize User Status LED */
	led_init();
	led_set_state(LED_BLINKING_FAST); /* Wi-Fi preparing / AP starting */

	/* Initialize EPD hardware */
	if (epd_init() < 0) {
		LOG_ERR("Failed to initialize EPD");
	}

	/* Start SoftAP & DHCP */
	if (start_softap() < 0) {
		LOG_ERR("Failed to initialize SoftAP");
	}

	/* Wait for user to confirm input and submit QR from web UI */
	LOG_INF("Waiting for QR input from mobile client (timeout: %d s)...", INACTIVITY_TIMEOUT_SEC);
	if (k_sem_take(&qr_received_sem, K_SECONDS(INACTIVITY_TIMEOUT_SEC)) != 0) {
		LOG_WRN("Inactivity timeout (%d s) reached without input. Entering deep sleep to save battery.",
			INACTIVITY_TIMEOUT_SEC);
	} else {
		/* Render confirmed QR code to screen */
		render_qr_to_epd(pending_qr_text);
	}

	/* Fall to sleep mode again */
	enter_deep_sleep();

	return 0;
}
