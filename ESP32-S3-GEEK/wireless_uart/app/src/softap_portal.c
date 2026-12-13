#include "softap_portal.h"
#include "app_config.h"
#include "ble_uart.h"
#include "uart_bridge.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/dhcpv4_server.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_ip.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/socket.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/sys/reboot.h>

LOG_MODULE_REGISTER(softap_portal, LOG_LEVEL_INF);

#define AP_IP_STR "192.168.4.1"
#define AP_NETMASK_STR "255.255.255.0"
#define HTTP_PORT 80

static struct net_if *ap_iface;
static struct net_mgmt_event_callback wifi_mgmt_cb;
static struct wifi_connect_req_params ap_config;
static bool portal_active;
static int server_sock = -1;
static K_SEM_DEFINE(portal_start_sem, 0, 1);
static struct k_work_delayable portal_timeout_work;
static struct k_work reboot_work;

static void reboot_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	LOG_INF("Rebooting to apply new configuration...");
	k_sleep(K_MSEC(300));
	sys_reboot(SYS_REBOOT_COLD);
}

static void portal_timeout_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	if (portal_active) {
		LOG_INF("SoftAP inactivity timeout reached, stopping portal");
		softap_portal_stop();
	}
}

static void reset_inactivity_timer(void)
{
	if (CONFIG_APP_SOFTAP_TIMEOUT_SEC > 0 && portal_active) {
		k_work_reschedule(&portal_timeout_work,
				  K_SECONDS(CONFIG_APP_SOFTAP_TIMEOUT_SEC));
	}
}

static void wifi_mgmt_event_handler(struct net_mgmt_event_callback *cb,
				    uint64_t mgmt_event, struct net_if *iface)
{
	ARG_UNUSED(cb);
	ARG_UNUSED(iface);

	switch (mgmt_event) {
	case NET_EVENT_WIFI_AP_ENABLE_RESULT:
		LOG_INF("SoftAP enabled: SSID='%s' http://%s/",
			CONFIG_APP_SOFTAP_SSID, AP_IP_STR);
		break;
	case NET_EVENT_WIFI_AP_DISABLE_RESULT:
		LOG_INF("SoftAP disabled");
		break;
	case NET_EVENT_WIFI_AP_STA_CONNECTED:
		LOG_INF("Station connected to SoftAP");
		reset_inactivity_timer();
		break;
	case NET_EVENT_WIFI_AP_STA_DISCONNECTED:
		LOG_INF("Station disconnected from SoftAP");
		break;
	default:
		break;
	}
}

static void send_all(int client, const char *buf, size_t len)
{
	size_t sent = 0;

	while (sent < len) {
		ssize_t n = zsock_send(client, buf + sent, len - sent, 0);

		if (n <= 0) {
			break;
		}
		sent += (size_t)n;
	}
}

static void send_http_response(int client, const char *status, const char *content_type,
			       const char *body)
{
	char hdr[256];
	size_t body_len = strlen(body);
	int hdr_len = snprintf(hdr, sizeof(hdr),
			       "HTTP/1.1 %s\r\n"
			       "Content-Type: %s\r\n"
			       "Content-Length: %zu\r\n"
			       "Connection: close\r\n\r\n",
			       status, content_type, body_len);

	if (hdr_len > 0) {
		send_all(client, hdr, (size_t)hdr_len);
	}
	if (body_len > 0) {
		send_all(client, body, body_len);
	}
}

static void url_decode_inplace(char *s)
{
	char *dst = s;

	while (*s) {
		if (*s == '+') {
			*dst++ = ' ';
			s++;
		} else if (*s == '%' && s[1] && s[2]) {
			char hex[3] = {s[1], s[2], '\0'};
			*dst++ = (char)strtol(hex, NULL, 16);
			s += 3;
		} else {
			*dst++ = *s++;
		}
	}
	*dst = '\0';
}

static bool extract_form_field(const char *body, const char *key, char *out, size_t out_sz)
{
	size_t klen = strlen(key);
	const char *p = body;

	while (p && *p) {
		if (strncmp(p, key, klen) == 0 && p[klen] == '=') {
			const char *val = p + klen + 1;
			const char *amp = strchr(val, '&');
			size_t len = amp ? (size_t)(amp - val) : strlen(val);

			if (len >= out_sz) {
				len = out_sz - 1;
			}
			memcpy(out, val, len);
			out[len] = '\0';
			url_decode_inplace(out);
			return true;
		}
		p = strchr(p, '&');
		if (p) {
			p++;
		}
	}
	return false;
}

static void handle_get_index(int client)
{
	struct app_config_data cfg;
	struct ble_uart_status ble;
	struct uart_bridge_stats ustats;
	static char html[4096];

	app_config_get(&cfg);
	ble_uart_get_status(&ble);
	uart_bridge_get_stats(&ustats);

	snprintf(html, sizeof(html),
		 "<!DOCTYPE html><html><head><meta charset='utf-8'>"
		 "<meta name='viewport' content='width=device-width,initial-scale=1'>"
		 "<title>ESP32-S3 Wireless UART</title>"
		 "<style>:root{color-scheme:dark}body{font-family:system-ui,sans-serif;max-width:520px;margin:20px auto;padding:0 16px;background:#111;color:#eee}"
		 ".card{background:#1d1f24;padding:16px;border-radius:10px;margin-bottom:16px;border:1px solid #333}"
		 "label{display:block;margin-top:10px;font-size:14px;color:#bbb}"
		 "input,select,option{width:100%%;padding:8px;margin-top:4px;box-sizing:border-box;background:#2a2d35;color:#fff;border:1px solid #444;border-radius:6px}"
		 "button{margin-top:12px;padding:10px 14px;border:0;border-radius:6px;cursor:pointer;font-weight:600;color:#fff}"
		 ".primary{background:#2563eb}.warn{background:#d97706}.danger{background:#dc2626}.muted{background:#4b5563}"
		 ".row{display:flex;gap:8px;flex-wrap:wrap}</style></head><body>"
		 "<h2>ESP32-S3 Wireless UART</h2>"
		 "<div class='card'><b>Status</b><br>"
		 "Role: <b>%s</b> | BLE: <b>%s</b> (MTU %u)<br>"
		 "Peer: <code>%s</code><br>"
		 "Bonded: <code>%s</code> | Pairing: <b>%s</b><br>"
		 "UART0 RX: %u B | TX: %u B | Drops: %u/%u<br>"
		 "Packet Logs: <b>%s</b></div>"
		 "<div class='card'><form method='POST' action='/save'>"
		 "<label>BLE Role<select name='role'>"
		 "<option value='0'%s>Peripheral (Advertise NUS)</option>"
		 "<option value='1'%s>Central (Scan &amp; Connect)</option></select></label>"
		 "<label>BLE Device Name<input name='name' maxlength='31' value='%s'></label>"
		 "<label>UART0 Baud Rate (bps)<input type='number' name='baud' list='baud-presets' "
		 "min='1200' max='2000000' value='%u'></label>"
		 "<datalist id='baud-presets'>"
		 "<option value='9600'><option value='19200'><option value='38400'>"
		 "<option value='57600'><option value='115200'><option value='230400'>"
		 "<option value='460800'><option value='921600'></datalist>"
		 "<div class='row'>"
		 "<button class='primary' type='submit'>Save &amp; Reboot</button>"
		 "<button class='warn' type='submit' formaction='/baud'>Apply Baud Now</button>"
		 "</div></form></div>"
		 "<div class='card'><b>Actions</b><div class='row'>"
		 "<form method='POST' action='/pair'><button class='warn'>Open Pairing (60s)</button></form>"
		 "<form method='POST' action='/unpair'><button class='danger'>Clear Bonds</button></form>"
		 "<form method='POST' action='/tlog'><button class='muted'>%s Packet Logs</button></form>"
		 "<form method='POST' action='/stop'><button class='muted'>Stop SoftAP</button></form>"
		 "</div></div></body></html>",
		 cfg.role == APP_BLE_ROLE_CENTRAL ? "Central" : "Peripheral",
		 ble.connected ? (ble.ready ? "Ready" : "Connected") : "Disconnected",
		 ble.mtu, ble.peer_addr, ble.bonded_addr,
		 ble.pairing_open ? "OPEN" : "Closed",
		 ustats.rx_bytes, ustats.tx_bytes, ustats.rx_drops, ustats.tx_drops,
		 cfg.traffic_log ? "Verbose (ON)" : "Quiet (OFF)",
		 cfg.role == APP_BLE_ROLE_PERIPHERAL ? " selected" : "",
		 cfg.role == APP_BLE_ROLE_CENTRAL ? " selected" : "",
		 cfg.device_name,
		 cfg.uart_baudrate,
		 cfg.traffic_log ? "Disable" : "Enable");

	send_http_response(client, "200 OK", "text/html", html);
}

static bool starts_with_ci(const char *s, const char *prefix)
{
	while (*prefix) {
		if (tolower((unsigned char)*s) != tolower((unsigned char)*prefix)) {
			return false;
		}
		s++;
		prefix++;
	}
	return true;
}

static size_t parse_content_length(const char *headers, size_t hdr_len)
{
	const char *p = headers;
	const char *end = headers + hdr_len;

	while (p < end) {
		const char *line_end = memchr(p, '\n', (size_t)(end - p));
		size_t line_len = line_end ? (size_t)(line_end - p) : (size_t)(end - p);

		if (line_len > 15 && starts_with_ci(p, "Content-Length:")) {
			return (size_t)strtoul(p + 15, NULL, 10);
		}
		if (!line_end) {
			break;
		}
		p = line_end + 1;
	}
	return 0;
}

static int recv_http_request(int client, char *req, size_t req_sz)
{
	size_t total = 0;
	size_t expected_total = 0;
	bool headers_done = false;

	while (total < req_sz - 1) {
		struct zsock_pollfd pfd = {
			.fd = client,
			.events = ZSOCK_POLLIN,
		};
		int poll_rc = zsock_poll(&pfd, 1, 500);

		if (poll_rc <= 0) {
			break;
		}

		int n = zsock_recv(client, req + total, req_sz - 1 - total, 0);

		if (n <= 0) {
			break;
		}
		total += (size_t)n;
		req[total] = '\0';

		if (!headers_done) {
			char *hdr_end = strstr(req, "\r\n\r\n");

			if (hdr_end) {
				size_t hdr_len = (size_t)(hdr_end + 4 - req);
				size_t content_len = parse_content_length(req, hdr_len);

				headers_done = true;
				expected_total = hdr_len + content_len;
				if (expected_total > req_sz - 1) {
					expected_total = req_sz - 1;
				}
			}
		}

		if (headers_done && total >= expected_total) {
			break;
		}
	}

	req[total] = '\0';
	return (int)total;
}

static void handle_http_client(int client)
{
	char req[2048];
	int len = recv_http_request(client, req, sizeof(req));

	if (len <= 0) {
		return;
	}
	reset_inactivity_timer();

	char *body = strstr(req, "\r\n\r\n");
	if (body) {
		body += 4;
	} else {
		body = "";
	}

	if (strncmp(req, "GET / ", 6) == 0 || strncmp(req, "GET /index", 10) == 0) {
		handle_get_index(client);
	} else if (strncmp(req, "POST /save ", 11) == 0) {
		struct app_config_data cfg;
		char field[40];

		app_config_get(&cfg);
		if (extract_form_field(body, "role", field, sizeof(field))) {
			cfg.role = (atoi(field) == APP_BLE_ROLE_CENTRAL)
					   ? APP_BLE_ROLE_CENTRAL
					   : APP_BLE_ROLE_PERIPHERAL;
		}
		if (extract_form_field(body, "name", field, sizeof(field)) && field[0] != '\0') {
			strncpy(cfg.device_name, field, sizeof(cfg.device_name));
			cfg.device_name[sizeof(cfg.device_name) - 1] = '\0';
		}
		if (extract_form_field(body, "baud", field, sizeof(field))) {
			uint32_t baud = (uint32_t)strtoul(field, NULL, 10);

			if (baud >= 1200 && baud <= 2000000) {
				cfg.uart_baudrate = baud;
			}
		}

		app_config_save(&cfg);
		send_http_response(client, "200 OK", "text/html",
				   "<html><body style='font-family:sans-serif;background:#111;color:#eee'>"
				   "<h3>Saved! Rebooting device...</h3></body></html>");
		k_work_submit(&reboot_work);
	} else if (strncmp(req, "POST /baud ", 11) == 0) {
		struct app_config_data cfg;
		char field[40];

		app_config_get(&cfg);
		if (extract_form_field(body, "baud", field, sizeof(field))) {
			uint32_t baud = (uint32_t)strtoul(field, NULL, 10);

			if (baud >= 1200 && baud <= 2000000) {
				cfg.uart_baudrate = baud;
				uart_bridge_set_baudrate(baud);
				app_config_save(&cfg);
			}
		}
		send_http_response(client, "303 See Other", "text/html",
				   "<meta http-equiv='refresh' content='0;url=/'>");
	} else if (strncmp(req, "POST /pair ", 11) == 0) {
		ble_uart_start_pairing();
		send_http_response(client, "303 See Other", "text/html",
				   "<meta http-equiv='refresh' content='0;url=/'>");
	} else if (strncmp(req, "POST /unpair ", 13) == 0) {
		ble_uart_clear_bonds();
		send_http_response(client, "303 See Other", "text/html",
				   "<meta http-equiv='refresh' content='0;url=/'>");
	} else if (strncmp(req, "POST /tlog ", 11) == 0) {
		app_config_set_traffic_log(!app_config_traffic_log_enabled());
		send_http_response(client, "303 See Other", "text/html",
				   "<meta http-equiv='refresh' content='0;url=/'>");
	} else if (strncmp(req, "POST /stop ", 11) == 0) {
		send_http_response(client, "200 OK", "text/html",
				   "<html><body style='font-family:sans-serif;background:#111;color:#eee'>"
				   "<h3>SoftAP stopped. BLE UART active.</h3></body></html>");
		softap_portal_stop();
	} else {
		send_http_response(client, "404 Not Found", "text/plain", "Not Found");
	}
}

static void http_server_task(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		k_sem_take(&portal_start_sem, K_FOREVER);

		server_sock = zsock_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
		if (server_sock < 0) {
			LOG_ERR("HTTP socket failed: %d", errno);
			continue;
		}

		int opt = 1;
		zsock_setsockopt(server_sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

		struct sockaddr_in addr = {
			.sin_family = AF_INET,
			.sin_port = htons(HTTP_PORT),
			.sin_addr.s_addr = htonl(INADDR_ANY),
		};

		if (zsock_bind(server_sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
			LOG_ERR("HTTP bind failed: %d", errno);
			zsock_close(server_sock);
			server_sock = -1;
			continue;
		}

		if (zsock_listen(server_sock, 4) < 0) {
			LOG_ERR("HTTP listen failed: %d", errno);
			zsock_close(server_sock);
			server_sock = -1;
			continue;
		}

		LOG_INF("HTTP config server listening on http://%s:%d/", AP_IP_STR, HTTP_PORT);

		while (portal_active) {
			struct sockaddr_in client_addr;
			socklen_t client_len = sizeof(client_addr);
			int client = zsock_accept(server_sock,
						  (struct sockaddr *)&client_addr,
						  &client_len);

			if (client < 0) {
				break;
			}
			handle_http_client(client);
			zsock_close(client);
		}

		if (server_sock >= 0) {
			zsock_close(server_sock);
			server_sock = -1;
		}
	}
}

K_THREAD_DEFINE(portal_http_thread, 6144, http_server_task, NULL, NULL, NULL, 7, 0, 0);

int softap_portal_init(void)
{
	k_work_init_delayable(&portal_timeout_work, portal_timeout_handler);
	k_work_init(&reboot_work, reboot_work_handler);

	net_mgmt_init_event_callback(&wifi_mgmt_cb, wifi_mgmt_event_handler,
				     NET_EVENT_WIFI_AP_ENABLE_RESULT |
				     NET_EVENT_WIFI_AP_DISABLE_RESULT |
				     NET_EVENT_WIFI_AP_STA_CONNECTED |
				     NET_EVENT_WIFI_AP_STA_DISCONNECTED);
	net_mgmt_add_event_callback(&wifi_mgmt_cb);
	return 0;
}

int softap_portal_start(void)
{
	if (portal_active) {
		return 0;
	}

	ap_iface = net_if_get_first_wifi();
	if (!ap_iface) {
		ap_iface = net_if_get_default();
	}
	if (!ap_iface) {
		LOG_ERR("No Wi-Fi network interface available");
		return -ENODEV;
	}

	struct in_addr ip_addr, netmask_addr;

	if (net_addr_pton(AF_INET, AP_IP_STR, &ip_addr) < 0 ||
	    net_addr_pton(AF_INET, AP_NETMASK_STR, &netmask_addr) < 0) {
		return -EINVAL;
	}

	net_if_ipv4_set_gw(ap_iface, &ip_addr);
	net_if_ipv4_addr_add(ap_iface, &ip_addr, NET_ADDR_MANUAL, 0);
	net_if_ipv4_set_netmask_by_addr(ap_iface, &ip_addr, &netmask_addr);

	struct in_addr pool_start = ip_addr;

	pool_start.s_addr = htonl(ntohl(ip_addr.s_addr) + 9);
	int err = net_dhcpv4_server_start(ap_iface, &pool_start);

	if (err != 0 && err != -EALREADY) {
		LOG_ERR("DHCPv4 server start failed: %d", err);
		return err;
	}

	ap_config.ssid = (const uint8_t *)CONFIG_APP_SOFTAP_SSID;
	ap_config.ssid_length = strlen(CONFIG_APP_SOFTAP_SSID);
	ap_config.psk = NULL;
	ap_config.psk_length = 0;
	ap_config.security = WIFI_SECURITY_TYPE_NONE;
	ap_config.channel = 1;
	ap_config.band = WIFI_FREQ_BAND_2_4_GHZ;

	err = net_mgmt(NET_REQUEST_WIFI_AP_ENABLE, ap_iface, &ap_config,
		       sizeof(struct wifi_connect_req_params));
	if (err) {
		LOG_ERR("NET_REQUEST_WIFI_AP_ENABLE failed: %d", err);
		return err;
	}

	portal_active = true;
	k_sem_give(&portal_start_sem);
	reset_inactivity_timer();
	return 0;
}

int softap_portal_stop(void)
{
	if (!portal_active) {
		return 0;
	}

	portal_active = false;
	k_work_cancel_delayable(&portal_timeout_work);

	if (server_sock >= 0) {
		zsock_close(server_sock);
		server_sock = -1;
	}

	if (ap_iface) {
		net_dhcpv4_server_stop(ap_iface);
		net_mgmt(NET_REQUEST_WIFI_AP_DISABLE, ap_iface, NULL, 0);
	}

	LOG_INF("SoftAP config portal stopped");
	return 0;
}

void softap_portal_toggle(void)
{
	if (portal_active) {
		softap_portal_stop();
	} else {
		softap_portal_start();
	}
}

bool softap_portal_is_active(void)
{
	return portal_active;
}
