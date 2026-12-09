/*
 * Copyright (c) 2026
 * SPDX-License-Identifier: Apache-2.0
 *
 * Waveshare ESP32-S3-GEEK: Wi-Fi + USB HID Keyboard Barcode Scanner Emulator
 *
 * Enumerates over USB as a composite device:
 *   - USB HID Keyboard (types scanned barcodes + Enter directly to the PC)
 *   - USB CDC ACM Serial Console (prints Wi-Fi IP and scan logs)
 *
 * Hosts an HTTP server on port 80 with:
 *   GET  /            -> Interactive webpage to upload/drop/paste barcode or QR images
 *   POST /api/scan    -> Receives decoded barcode/QR payload, types it via USB HID
 *                        keyboard + Enter, logs it, and returns a scanner ACK JSON
 *   GET  /api/history -> Returns recent scan history and USB HID status
 *   POST /api/clear   -> Clears scan history
 */

#include <sample_usbd.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/sys/printk.h>
#include <zephyr/data/json.h>

#include <zephyr/usb/usbd.h>
#include <zephyr/usb/class/usbd_hid.h>

#include <zephyr/net/net_if.h>
#include <zephyr/net/net_core.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/socket.h>

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define HTTP_PORT          80
#define SCANNER_ID         "ESP32-S3-HID-SCANNER"
#define MAX_SCAN_HISTORY   16
#define MAX_FORMAT_LEN     32
#define MAX_DATA_LEN       512
#define MAX_FILENAME_LEN   64
#define HTTP_RX_BUF_SIZE   2048
#define HTTP_TX_BUF_SIZE   4096

/* ========================================================================= */
/* USB HID Keyboard State & ASCII-to-HID Mapping                             */
/* ========================================================================= */
static const uint8_t hid_report_desc[] = HID_KEYBOARD_REPORT_DESC();

enum kb_report_idx {
	KB_MOD_KEY = 0,
	KB_RESERVED,
	KB_KEY_CODE1,
	KB_KEY_CODE2,
	KB_KEY_CODE3,
	KB_KEY_CODE4,
	KB_KEY_CODE5,
	KB_KEY_CODE6,
	KB_REPORT_COUNT,
};

UDC_STATIC_BUF_DEFINE(hid_report, KB_REPORT_COUNT);
static const struct device *hid_dev;
static volatile bool kb_ready;
static K_MUTEX_DEFINE(hid_mutex);

static void kb_iface_ready(const struct device *dev, const bool ready)
{
	ARG_UNUSED(dev);
	kb_ready = ready;
	printk("[USB HID] Keyboard interface %s\n", ready ? "READY" : "NOT READY");
}

static int kb_get_report(const struct device *dev, const uint8_t type,
			 const uint8_t id, const uint16_t len, uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(type);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	return 0;
}

static int kb_set_report(const struct device *dev, const uint8_t type,
			 const uint8_t id, const uint16_t len, const uint8_t *const buf)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(len);
	ARG_UNUSED(buf);
	if (type != HID_REPORT_TYPE_OUTPUT) {
		return -ENOTSUP;
	}
	return 0;
}

static void kb_set_idle(const struct device *dev, const uint8_t id, const uint32_t duration)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(duration);
}

static uint32_t kb_get_idle(const struct device *dev, const uint8_t id)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	return 0;
}

static void kb_set_protocol(const struct device *dev, const uint8_t proto)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(proto);
}

static struct hid_device_ops kb_ops = {
	.iface_ready = kb_iface_ready,
	.get_report = kb_get_report,
	.set_report = kb_set_report,
	.set_idle = kb_set_idle,
	.get_idle = kb_get_idle,
	.set_protocol = kb_set_protocol,
};

static void usbd_msg_cb(struct usbd_context *const usbd_ctx,
			const struct usbd_msg *const msg)
{
	if (usbd_can_detect_vbus(usbd_ctx)) {
		if (msg->type == USBD_MSG_VBUS_READY) {
			usbd_enable(usbd_ctx);
		} else if (msg->type == USBD_MSG_VBUS_REMOVED) {
			usbd_disable(usbd_ctx);
		}
	}
}

static bool ascii_to_hid(char c, uint8_t *mod, uint8_t *keycode)
{
	*mod = 0;
	*keycode = 0;

	if (c >= 'a' && c <= 'z') {
		*keycode = HID_KEY_A + (uint8_t)(c - 'a');
		return true;
	}
	if (c >= 'A' && c <= 'Z') {
		*mod = HID_KBD_MODIFIER_LEFT_SHIFT;
		*keycode = HID_KEY_A + (uint8_t)(c - 'A');
		return true;
	}
	if (c >= '1' && c <= '9') {
		*keycode = HID_KEY_1 + (uint8_t)(c - '1');
		return true;
	}
	if (c == '0') {
		*keycode = HID_KEY_0;
		return true;
	}

	switch (c) {
	case ' ':  *keycode = HID_KEY_SPACE; return true;
	case '\n':
	case '\r': *keycode = HID_KEY_ENTER; return true;
	case '\t': *keycode = HID_KEY_TAB; return true;
	case '-':  *keycode = HID_KEY_MINUS; return true;
	case '_':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_MINUS; return true;
	case '=':  *keycode = HID_KEY_EQUAL; return true;
	case '+':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_EQUAL; return true;
	case '[':  *keycode = HID_KEY_LEFTBRACE; return true;
	case '{':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_LEFTBRACE; return true;
	case ']':  *keycode = HID_KEY_RIGHTBRACE; return true;
	case '}':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_RIGHTBRACE; return true;
	case '\\': *keycode = HID_KEY_BACKSLASH; return true;
	case '|':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_BACKSLASH; return true;
	case ';':  *keycode = HID_KEY_SEMICOLON; return true;
	case ':':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_SEMICOLON; return true;
	case '\'': *keycode = HID_KEY_APOSTROPHE; return true;
	case '"':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_APOSTROPHE; return true;
	case '`':  *keycode = HID_KEY_GRAVE; return true;
	case '~':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_GRAVE; return true;
	case ',':  *keycode = HID_KEY_COMMA; return true;
	case '<':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_COMMA; return true;
	case '.':  *keycode = HID_KEY_DOT; return true;
	case '>':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_DOT; return true;
	case '/':  *keycode = HID_KEY_SLASH; return true;
	case '?':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_SLASH; return true;
	case '!':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_1; return true;
	case '@':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_2; return true;
	case '#':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_3; return true;
	case '$':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_4; return true;
	case '%':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_5; return true;
	case '^':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_6; return true;
	case '&':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_7; return true;
	case '*':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_8; return true;
	case '(':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_9; return true;
	case ')':  *mod = HID_KBD_MODIFIER_LEFT_SHIFT; *keycode = HID_KEY_0; return true;
	default:   return false;
	}
}

static int hid_send_key(uint8_t mod, uint8_t keycode)
{
	int ret;

	memset(hid_report, 0, KB_REPORT_COUNT);
	hid_report[KB_MOD_KEY] = mod;
	hid_report[KB_KEY_CODE1] = keycode;
	ret = hid_device_submit_report(hid_dev, KB_REPORT_COUNT, hid_report);
	if (ret != 0) {
		return ret;
	}
	k_msleep(8);

	memset(hid_report, 0, KB_REPORT_COUNT);
	ret = hid_device_submit_report(hid_dev, KB_REPORT_COUNT, hid_report);
	if (ret != 0) {
		return ret;
	}
	k_msleep(8);

	return 0;
}

static bool hid_type_barcode(const char *text, bool append_enter)
{
	if (!kb_ready || hid_dev == NULL || text == NULL) {
		return false;
	}

	k_mutex_lock(&hid_mutex, K_FOREVER);

	bool ok = true;
	for (size_t i = 0; text[i] != '\0'; i++) {
		uint8_t mod = 0;
		uint8_t keycode = 0;
		if (ascii_to_hid(text[i], &mod, &keycode)) {
			if (hid_send_key(mod, keycode) != 0) {
				ok = false;
				break;
			}
		}
	}

	if (ok && append_enter) {
		if (hid_send_key(0, HID_KEY_ENTER) != 0) {
			ok = false;
		}
	}

	k_mutex_unlock(&hid_mutex);
	return ok;
}

/* ========================================================================= */
/* Scan History Ring Buffer                                                  */
/* ========================================================================= */
typedef struct {
	uint32_t scan_id;
	int64_t timestamp_ms;
	bool hid_sent;
	char format[MAX_FORMAT_LEN];
	char data[MAX_DATA_LEN];
	char filename[MAX_FILENAME_LEN];
} scan_record_t;

static K_MUTEX_DEFINE(history_mutex);
static scan_record_t scan_history[MAX_SCAN_HISTORY];
static uint32_t total_scan_count = 0;
static size_t history_count = 0;

/* ========================================================================= */
/* Wi-Fi Connection State                                                    */
/* ========================================================================= */
static volatile bool wifi_connected = false;
static volatile bool wifi_has_ip = false;
static struct net_mgmt_event_callback wifi_cb;
static struct net_mgmt_event_callback ipv4_cb;

/* ========================================================================= */
/* Embedded HTML5 / CSS / JS Webpage                                         */
/* ========================================================================= */
static const char HTTP_HTML_PAGE[] =
"<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
"<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
"<title>ESP32-S3-GEEK USB HID Barcode Scanner</title>"
"<style>"
":root{--bg:#0d1117;--card:#161b22;--border:#30363d;--text:#e6edf3;--muted:#8b949e;"
"--accent:#58a6ff;--ok:#3fb950;--ok-bg:#12261e;--err:#f85149;--err-bg:#2d1619;--warn:#d29922}"
"*{box-sizing:border-box}"
"body{font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--text);"
"margin:0;padding:20px;line-height:1.45}"
".wrap{max-width:860px;margin:0 auto}"
"header{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:12px;margin-bottom:18px}"
"h1{font-size:1.35rem;margin:0;display:flex;align-items:center;gap:8px}"
".pill{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:999px;"
"font-size:0.78rem;background:var(--card);border:1px solid var(--border);color:var(--muted)}"
".pill.ok{color:var(--ok);border-color:#238636;background:var(--ok-bg)}"
".pill.warn{color:var(--warn);border-color:#9e6a03}"
".dot{width:8px;height:8px;border-radius:50%;background:currentColor}"
".grid{display:grid;grid-template-columns:1fr 1fr;gap:16px}"
"@media(max-width:720px){.grid{grid-template-columns:1fr}}"
".card{background:var(--card);border:1px solid var(--border);border-radius:10px;padding:16px;margin-bottom:16px}"
".card h2{font-size:0.95rem;margin:0 0 12px 0;color:var(--accent);text-transform:uppercase;letter-spacing:.04em}"
".drop{border:2px dashed var(--border);border-radius:8px;padding:26px 16px;text-align:center;cursor:pointer;"
"transition:border-color .15s,background .15s;position:relative;overflow:hidden}"
".drop:hover,.drop.drag{border-color:var(--accent);background:rgba(88,166,255,.07)}"
".drop input{display:none}"
".drop p{margin:6px 0 0 0;font-size:0.85rem;color:var(--muted)}"
".preview-wrap{position:relative;margin-top:12px;display:none;border-radius:8px;overflow:hidden;"
"border:1px solid var(--border);background:#000;text-align:center}"
".preview-wrap img{max-width:100%;max-height:240px;display:block;margin:0 auto}"
".laser{position:absolute;left:0;right:0;height:3px;background:linear-gradient(90deg,transparent,#ff2e2e,transparent);"
"box-shadow:0 0 12px #ff2e2e;top:0;display:none;animation:scan 1.1s ease-in-out infinite}"
".preview-wrap.scanning .laser{display:block}"
"@keyframes scan{0%{top:4%}50%{top:94%}100%{top:4%}}"
".ack-box{border-radius:8px;padding:14px;border:1px solid var(--border);background:#0b0f14;min-height:130px}"
".ack-box.ok{border-color:#238636;background:var(--ok-bg)}"
".ack-box.err{border-color:#da3633;background:var(--err-bg)}"
".ack-title{font-weight:700;font-size:1rem;margin-bottom:6px}"
".mono{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:0.84rem;word-break:break-all}"
".row{display:flex;gap:8px;flex-wrap:wrap;margin-top:10px}"
"input[type=text],select{background:var(--bg);color:var(--text);border:1px solid var(--border);"
"border-radius:6px;padding:8px 10px;font-size:0.88rem;flex:1;min-width:120px}"
"button{background:#21262d;color:var(--text);border:1px solid var(--border);border-radius:6px;"
"padding:8px 14px;font-size:0.85rem;cursor:pointer;font-weight:600}"
"button:hover{border-color:var(--accent)}"
"button.primary{background:#1f6feb;border-color:#388bfd;color:#fff}"
"button.primary:hover{background:#388bfd}"
"table{width:100%;border-collapse:collapse;font-size:0.84rem}"
"th,td{text-align:left;padding:8px 6px;border-bottom:1px solid var(--border)}"
"th{color:var(--muted);font-weight:600;font-size:0.75rem;text-transform:uppercase}"
".fmt{display:inline-block;padding:2px 7px;border-radius:4px;background:#21262d;border:1px solid var(--border);"
"font-size:0.75rem;font-family:monospace}"
".muted{color:var(--muted);font-size:0.82rem}"
"</style></head><body><div class=\"wrap\">"
"<header>"
"<h1>ESP32-S3-GEEK USB HID Barcode Scanner</h1>"
"<div style=\"display:flex;gap:8px;align-items:center;flex-wrap:wrap\">"
"<span id=\"hidPill\" class=\"pill warn\"><span class=\"dot\"></span>USB HID: Checking...</span>"
"<span id=\"countPill\" class=\"pill\">Scans: <strong id=\"scanCount\">0</strong></span>"
"<button id=\"beepBtn\" type=\"button\">Sound: ON</button>"
"</div></header>"

"<div class=\"grid\">"
"<div class=\"card\">"
"<h2>1. Upload Barcode / QR Image</h2>"
"<div id=\"dropZone\" class=\"drop\">"
"<strong>Drop image here, click to browse, or Ctrl+V paste</strong>"
"<p>Supports QR Code, Code 128, Code 39, EAN-13, UPC-A, DataMatrix, PDF417</p>"
"<input id=\"fileInput\" type=\"file\" accept=\"image/*\">"
"</div>"
"<div id=\"previewWrap\" class=\"preview-wrap\">"
"<img id=\"previewImg\" alt=\"Uploaded barcode\">"
"<div class=\"laser\"></div>"
"</div>"
"<div class=\"row\" style=\"margin-top:12px\">"
"<button id=\"rescanBtn\" type=\"button\" style=\"display:none\">Re-scan Image</button>"
"<span id=\"decodeStatus\" class=\"muted\"></span>"
"</div>"
"</div>"

"<div class=\"card\">"
"<h2>2. Scanner ACK &amp; USB HID Output</h2>"
"<div id=\"ackBox\" class=\"ack-box\">"
"<div class=\"ack-title\">Waiting for barcode...</div>"
"<div class=\"muted\">Upload an image or send a test scan. The ESP32-S3-GEEK will type the decoded payload + Enter to the PC via USB HID Keyboard and return an ACK.</div>"
"</div>"
"<div style=\"margin-top:14px\">"
"<div class=\"muted\" style=\"margin-bottom:6px\">Manual / Fallback Trigger (types via USB HID):</div>"
"<form id=\"manualForm\" class=\"row\">"
"<select id=\"manualFmt\" style=\"flex:0 0 130px\">"
"<option value=\"qr_code\">qr_code</option>"
"<option value=\"code_128\">code_128</option>"
"<option value=\"ean_13\">ean_13</option>"
"<option value=\"upc_a\">upc_a</option>"
"<option value=\"code_39\">code_39</option>"
"</select>"
"<input id=\"manualData\" type=\"text\" placeholder=\"Enter barcode/QR payload...\" required>"
"<button class=\"primary\" type=\"submit\">Scan &amp; Type</button>"
"</form>"
"</div>"
"</div>"
"</div>"

"<div class=\"card\">"
"<div style=\"display:flex;justify-content:space-between;align-items:center;margin-bottom:10px\">"
"<h2 style=\"margin:0\">3. Scanner History</h2>"
"<button id=\"clearBtn\" type=\"button\">Clear History</button>"
"</div>"
"<table><thead><tr><th>#</th><th>Format</th><th>Scanned Data</th><th>USB HID</th><th>Source</th></tr></thead>"
"<tbody id=\"histBody\"><tr><td colspan=\"5\" class=\"muted\">No scans yet.</td></tr></tbody>"
"</table></div></div>"

"<script>"
"let beepOn=true,lastImg=null,lastFile='upload.png',zxingPromise=null;"
"const dropZone=document.getElementById('dropZone'),fileInput=document.getElementById('fileInput');"
"const previewWrap=document.getElementById('previewWrap'),previewImg=document.getElementById('previewImg');"
"const decodeStatus=document.getElementById('decodeStatus'),ackBox=document.getElementById('ackBox');"
"const histBody=document.getElementById('histBody'),scanCount=document.getElementById('scanCount');"
"const rescanBtn=document.getElementById('rescanBtn'),beepBtn=document.getElementById('beepBtn');"
"const hidPill=document.getElementById('hidPill');"

"beepBtn.onclick=()=>{beepOn=!beepOn;beepBtn.textContent='Sound: '+(beepOn?'ON':'OFF');};"

"function playScannerBeep(ok){"
"if(!beepOn)return;"
"try{const ctx=new(window.AudioContext||window.webkitAudioContext)();"
"const osc=ctx.createOscillator(),g=ctx.createGain();"
"osc.type='square';osc.frequency.setValueAtTime(ok?2450:420,ctx.currentTime);"
"g.gain.setValueAtTime(0.08,ctx.currentTime);"
"g.gain.exponentialRampToValueAtTime(0.001,ctx.currentTime+(ok?0.12:0.25));"
"osc.connect(g);g.connect(ctx.destination);osc.start();osc.stop(ctx.currentTime+(ok?0.13:0.26));"
"}catch(e){}}"

"function esc(s){return String(s).replace(/[&<>\"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','\"':'&quot;',\"'\":'&#39;'}[c]));}"

"function loadZxing(){"
"if(window.ZXing)return Promise.resolve(window.ZXing);"
"if(zxingPromise)return zxingPromise;"
"zxingPromise=new Promise((res,rej)=>{"
"const sc=document.createElement('script');"
"sc.src='https://cdn.jsdelivr.net/npm/@zxing/library@0.21.3/umd/index.min.js';"
"sc.onload=()=>res(window.ZXing);sc.onerror=()=>rej(new Error('ZXing CDN unavailable'));"
"document.head.appendChild(sc);});return zxingPromise;}"

"async function decodeWithNative(img){"
"if(!('BarcodeDetector' in window))return null;"
"try{const fmts=await BarcodeDetector.getSupportedFormats();"
"const det=new BarcodeDetector({formats:fmts});"
"const res=await det.detect(img);"
"if(res&&res.length>0)return{format:res[0].format||'unknown',data:res[0].rawValue};"
"}catch(e){console.warn('BarcodeDetector failed:',e);}return null;}"

"async function decodeWithZxing(img){"
"const ZX=await loadZxing();"
"const reader=new ZX.BrowserMultiFormatReader();"
"const res=await reader.decodeFromImageElement(img);"
"const fmtMap={0:'aztec',1:'codabar',2:'code_39',3:'code_93',4:'code_128',5:'data_matrix',6:'ean_8',7:'ean_13',8:'itf',10:'pdf417',11:'qr_code',14:'upc_a',15:'upc_e'};"
"return{format:fmtMap[res.getBarcodeFormat()]||'barcode',data:res.getText()};}"

"async function sendScanToEsp(format,data,filename){"
"decodeStatus.textContent='Typing via USB HID & waiting for ACK...';"
"const resp=await fetch('/api/scan',{method:'POST',headers:{'Content-Type':'application/json'},"
"body:JSON.stringify({format,data,filename})});"
"const ack=await resp.json();"
"if(resp.ok&&ack.ack){"
"playScannerBeep(true);"
"ackBox.className='ack-box ok';"
"ackBox.innerHTML='<div class=\"ack-title\">SCANNER ACK #'+ack.scan_id+' — '+(ack.hid_sent?'Typed to PC via USB HID':'USB HID Not Connected')+'</div>'"
"+'<div><span class=\"fmt\">'+esc(ack.format)+'</span></div>'"
"+'<div class=\"mono\" style=\"margin:8px 0\">'+esc(ack.data)+'</div>'"
"+'<div class=\"muted mono\">ACK: '+esc(JSON.stringify(ack))+'</div>';"
"decodeStatus.textContent=ack.hid_sent?'Typed via USB HID + ACK!':'ACK received (USB HID not ready)';"
"refreshHistory();"
"}else{throw new Error(ack.error||'ESP32 rejected scan');}}"

"async function processImage(img,filename){"
"previewWrap.classList.add('scanning');"
"decodeStatus.textContent='Scanning image...';"
"try{"
"let decoded=await decodeWithNative(img);"
"if(!decoded){decodeStatus.textContent='Trying fallback decoder...';decoded=await decodeWithZxing(img);}"
"if(!decoded||!decoded.data)throw new Error('No barcode or QR code found in image');"
"await sendScanToEsp(decoded.format,decoded.data,filename);"
"}catch(err){"
"playScannerBeep(false);"
"ackBox.className='ack-box err';"
"ackBox.innerHTML='<div class=\"ack-title\">SCAN FAILED / NAK</div><div class=\"muted\">'+esc(err.message)+'</div>';"
"decodeStatus.textContent=err.message;"
"}finally{previewWrap.classList.remove('scanning');}}"

"function handleFile(file){"
"if(!file||!file.type.startsWith('image/'))return;"
"lastFile=file.name||'pasted.png';"
"const url=URL.createObjectURL(file);"
"previewImg.onload=()=>{URL.revokeObjectURL(url);lastImg=previewImg;rescanBtn.style.display='inline-block';processImage(previewImg,lastFile);};"
"previewImg.src=url;previewWrap.style.display='block';}"

"dropZone.onclick=()=>fileInput.click();"
"fileInput.onchange=e=>{if(e.target.files[0])handleFile(e.target.files[0]);fileInput.value='';};"
"dropZone.ondragover=e=>{e.preventDefault();dropZone.classList.add('drag');};"
"dropZone.ondragleave=()=>dropZone.classList.remove('drag');"
"dropZone.ondrop=e=>{e.preventDefault();dropZone.classList.remove('drag');if(e.dataTransfer.files[0])handleFile(e.dataTransfer.files[0]);};"
"window.onpaste=e=>{const items=(e.clipboardData||{}).items||[];for(const it of items){if(it.type.startsWith('image/')){handleFile(it.getAsFile());break;}}};"
"rescanBtn.onclick=()=>{if(lastImg)processImage(lastImg,lastFile);};"

"document.getElementById('manualForm').onsubmit=async e=>{"
"e.preventDefault();"
"const fmt=document.getElementById('manualFmt').value;"
"const data=document.getElementById('manualData').value;"
"if(!data)return;"
"try{await sendScanToEsp(fmt,data,'manual');document.getElementById('manualData').value='';}"
"catch(err){ackBox.className='ack-box err';ackBox.textContent=err.message;}};"

"document.getElementById('clearBtn').onclick=async()=>{"
"await fetch('/api/clear',{method:'POST'});refreshHistory();};"

"async function refreshHistory(){"
"try{const r=await fetch('/api/history');const j=await r.json();"
"scanCount.textContent=j.total_scans;"
"hidPill.className='pill '+(j.hid_ready?'ok':'warn');"
"hidPill.innerHTML='<span class=\"dot\"></span>USB HID: '+(j.hid_ready?'Ready':'Not Connected');"
"if(!j.history||j.history.length===0){histBody.innerHTML='<tr><td colspan=\"5\" class=\"muted\">No scans yet.</td></tr>';return;}"
"histBody.innerHTML=j.history.map(h=>'<tr><td>'+h.scan_id+'</td><td><span class=\"fmt\">'+esc(h.format)+'</span></td>'"
"+'<td class=\"mono\">'+esc(h.data)+'</td><td>'+(h.hid_sent?'Typed':'No')+'</td><td class=\"muted\">'+esc(h.filename)+'</td></tr>').join('');"
"}catch(e){}}"

"refreshHistory();"
"</script></body></html>";

/* ========================================================================= */
/* HTTP Helpers                                                              */
/* ========================================================================= */
static int send_all(int fd, const void *buf, size_t len)
{
	const uint8_t *p = (const uint8_t *)buf;
	size_t sent = 0;

	while (sent < len) {
		int ret = zsock_send(fd, p + sent, len - sent, 0);
		if (ret <= 0) {
			return -1;
		}
		sent += (size_t)ret;
	}
	return 0;
}

static size_t escape_json_str(char *dst, size_t dst_size, const char *src)
{
	size_t out = 0;

	if (dst_size == 0) {
		return 0;
	}

	for (size_t i = 0; src && src[i] != '\0' && out + 2 < dst_size; i++) {
		unsigned char c = (unsigned char)src[i];
		if (c == '"' || c == '\\') {
			dst[out++] = '\\';
			dst[out++] = (char)c;
		} else if (c == '\n') {
			dst[out++] = '\\';
			dst[out++] = 'n';
		} else if (c == '\r') {
			dst[out++] = '\\';
			dst[out++] = 'r';
		} else if (c == '\t') {
			dst[out++] = '\\';
			dst[out++] = 't';
		} else if (c >= 0x20) {
			dst[out++] = (char)c;
		}
	}
	dst[out] = '\0';
	return out;
}

static void send_http_response(int fd, const char *status, const char *content_type,
			       const char *body, size_t body_len)
{
	char header[256];
	int hlen = snprintf(header, sizeof(header),
			    "HTTP/1.1 %s\r\n"
			    "Content-Type: %s\r\n"
			    "Content-Length: %zu\r\n"
			    "Access-Control-Allow-Origin: *\r\n"
			    "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
			    "Access-Control-Allow-Headers: Content-Type\r\n"
			    "Connection: close\r\n\r\n",
			    status, content_type, body_len);

	if (hlen > 0 && send_all(fd, header, (size_t)hlen) == 0 && body_len > 0) {
		send_all(fd, body, body_len);
	}
}

static int parse_content_length(const char *headers, size_t header_len)
{
	const char *needle = "content-length:";
	size_t nlen = strlen(needle);

	for (size_t i = 0; i + nlen < header_len; i++) {
		if (strncasecmp(headers + i, needle, nlen) == 0) {
			const char *val = headers + i + nlen;
			while (*val == ' ' || *val == '\t') {
				val++;
			}
			return atoi(val);
		}
	}
	return 0;
}

/* ========================================================================= */
/* JSON Request & Scan Processing                                            */
/* ========================================================================= */
struct scan_request_json {
	const char *format;
	const char *data;
	const char *filename;
};

static const struct json_obj_descr scan_req_descr[] = {
	JSON_OBJ_DESCR_PRIM(struct scan_request_json, format, JSON_TOK_STRING),
	JSON_OBJ_DESCR_PRIM(struct scan_request_json, data, JSON_TOK_STRING),
	JSON_OBJ_DESCR_PRIM(struct scan_request_json, filename, JSON_TOK_STRING),
};

static void handle_post_scan(int client_fd, char *body, size_t body_len)
{
	struct scan_request_json req = { 0 };
	int parsed = json_obj_parse(body, body_len, scan_req_descr,
				    ARRAY_SIZE(scan_req_descr), &req);

	if (parsed < 0 || !req.data || req.data[0] == '\0') {
		const char *err = "{\"ack\":false,\"error\":\"Missing barcode data\"}";
		send_http_response(client_fd, "400 Bad Request", "application/json",
				   err, strlen(err));
		return;
	}

	const char *fmt = (req.format && req.format[0]) ? req.format : "unknown";
	const char *fname = (req.filename && req.filename[0]) ? req.filename : "upload";

	/* Type the barcode + Enter to the PC via USB HID Keyboard */
	bool hid_ok = hid_type_barcode(req.data, true);

	scan_record_t rec;
	memset(&rec, 0, sizeof(rec));
	rec.timestamp_ms = k_uptime_get();
	rec.hid_sent = hid_ok;
	strncpy(rec.format, fmt, sizeof(rec.format) - 1);
	strncpy(rec.data, req.data, sizeof(rec.data) - 1);
	strncpy(rec.filename, fname, sizeof(rec.filename) - 1);

	k_mutex_lock(&history_mutex, K_FOREVER);
	total_scan_count++;
	rec.scan_id = total_scan_count;

	size_t move_cnt = (history_count < MAX_SCAN_HISTORY) ? history_count : (MAX_SCAN_HISTORY - 1);
	if (move_cnt > 0) {
		memmove(&scan_history[1], &scan_history[0], move_cnt * sizeof(scan_record_t));
	}
	scan_history[0] = rec;
	if (history_count < MAX_SCAN_HISTORY) {
		history_count++;
	}
	k_mutex_unlock(&history_mutex);

	printk("\n[SCANNER ACK #%u] Format: %s | HID: %s | File: %s\n",
	       rec.scan_id, rec.format, hid_ok ? "TYPED" : "NOT_READY", rec.filename);
	printk("BARCODE:%s\n", rec.data);

	char esc_fmt[MAX_FORMAT_LEN * 2];
	char esc_data[MAX_DATA_LEN * 2];
	escape_json_str(esc_fmt, sizeof(esc_fmt), rec.format);
	escape_json_str(esc_data, sizeof(esc_data), rec.data);

	char resp[1536];
	int rlen = snprintf(resp, sizeof(resp),
			    "{\"status\":\"ACK\",\"ack\":true,\"hid_sent\":%s,"
			    "\"scanner_id\":\"%s\",\"scan_id\":%u,"
			    "\"format\":\"%s\",\"data\":\"%s\","
			    "\"beep\":true,\"timestamp_ms\":%lld}",
			    hid_ok ? "true" : "false",
			    SCANNER_ID, rec.scan_id, esc_fmt, esc_data, rec.timestamp_ms);

	if (rlen > 0 && (size_t)rlen < sizeof(resp)) {
		send_http_response(client_fd, "200 OK", "application/json", resp, (size_t)rlen);
	} else {
		const char *err = "{\"ack\":false,\"error\":\"Response buffer overflow\"}";
		send_http_response(client_fd, "500 Internal Server Error", "application/json",
				   err, strlen(err));
	}
}

static void handle_get_history(int client_fd)
{
	static char resp[HTTP_TX_BUF_SIZE];
	char esc_fmt[MAX_FORMAT_LEN * 2];
	char esc_data[MAX_DATA_LEN * 2];
	char esc_file[MAX_FILENAME_LEN * 2];

	k_mutex_lock(&history_mutex, K_FOREVER);
	int pos = snprintf(resp, sizeof(resp),
			   "{\"scanner_id\":\"%s\",\"hid_ready\":%s,"
			   "\"total_scans\":%u,\"uptime_ms\":%lld,\"history\":[",
			   SCANNER_ID, kb_ready ? "true" : "false",
			   total_scan_count, k_uptime_get());

	for (size_t i = 0; i < history_count && pos > 0 && (size_t)pos < sizeof(resp) - 64; i++) {
		escape_json_str(esc_fmt, sizeof(esc_fmt), scan_history[i].format);
		escape_json_str(esc_data, sizeof(esc_data), scan_history[i].data);
		escape_json_str(esc_file, sizeof(esc_file), scan_history[i].filename);

		int n = snprintf(resp + pos, sizeof(resp) - (size_t)pos,
				 "%s{\"scan_id\":%u,\"format\":\"%s\",\"data\":\"%s\","
				 "\"hid_sent\":%s,\"filename\":\"%s\",\"timestamp_ms\":%lld}",
				 (i > 0) ? "," : "",
				 scan_history[i].scan_id, esc_fmt, esc_data,
				 scan_history[i].hid_sent ? "true" : "false",
				 esc_file, scan_history[i].timestamp_ms);
		if (n < 0 || (size_t)(pos + n) >= sizeof(resp) - 4) {
			break;
		}
		pos += n;
	}
	k_mutex_unlock(&history_mutex);

	if (pos > 0 && (size_t)pos + 3 <= sizeof(resp)) {
		resp[pos++] = ']';
		resp[pos++] = '}';
		resp[pos] = '\0';
		send_http_response(client_fd, "200 OK", "application/json", resp, (size_t)pos);
	}
}

static void handle_http_client(int client_fd)
{
	static char rx_buf[HTTP_RX_BUF_SIZE];
	size_t total_rx = 0;
	char *header_end = NULL;

	while (total_rx < sizeof(rx_buf) - 1) {
		int rlen = zsock_recv(client_fd, rx_buf + total_rx,
				      sizeof(rx_buf) - 1 - total_rx, 0);
		if (rlen <= 0) {
			break;
		}
		total_rx += (size_t)rlen;
		rx_buf[total_rx] = '\0';
		header_end = strstr(rx_buf, "\r\n\r\n");
		if (header_end != NULL) {
			break;
		}
	}

	if (header_end == NULL) {
		zsock_close(client_fd);
		return;
	}

	size_t header_len = (size_t)(header_end - rx_buf) + 4;
	int content_len = parse_content_length(rx_buf, header_len);
	if (content_len < 0) {
		content_len = 0;
	}

	size_t needed = header_len + (size_t)content_len;
	if (needed >= sizeof(rx_buf)) {
		const char *too_large = "{\"ack\":false,\"error\":\"Payload too large\"}";
		send_http_response(client_fd, "413 Payload Too Large", "application/json",
				   too_large, strlen(too_large));
		zsock_close(client_fd);
		return;
	}

	while (total_rx < needed) {
		int rlen = zsock_recv(client_fd, rx_buf + total_rx, needed - total_rx, 0);
		if (rlen <= 0) {
			break;
		}
		total_rx += (size_t)rlen;
		rx_buf[total_rx] = '\0';
	}

	char *body = rx_buf + header_len;
	size_t body_len = (total_rx > header_len) ? (total_rx - header_len) : 0;

	if (strncmp(rx_buf, "OPTIONS ", 8) == 0) {
		send_http_response(client_fd, "204 No Content", "text/plain", "", 0);
	} else if (strncmp(rx_buf, "GET / ", 6) == 0 ||
		   strncmp(rx_buf, "GET /index.html", 15) == 0) {
		send_http_response(client_fd, "200 OK", "text/html; charset=utf-8",
				   HTTP_HTML_PAGE, sizeof(HTTP_HTML_PAGE) - 1);
	} else if (strncmp(rx_buf, "POST /api/scan", 14) == 0) {
		handle_post_scan(client_fd, body, body_len);
	} else if (strncmp(rx_buf, "GET /api/history", 16) == 0) {
		handle_get_history(client_fd);
	} else if (strncmp(rx_buf, "POST /api/clear", 15) == 0) {
		k_mutex_lock(&history_mutex, K_FOREVER);
		history_count = 0;
		k_mutex_unlock(&history_mutex);
		const char *ok = "{\"status\":\"OK\",\"cleared\":true}";
		send_http_response(client_fd, "200 OK", "application/json", ok, strlen(ok));
	} else {
		const char *nf = "Not Found";
		send_http_response(client_fd, "404 Not Found", "text/plain", nf, strlen(nf));
	}

	zsock_close(client_fd);
}

/* ========================================================================= */
/* Wi-Fi Management                                                          */
/* ========================================================================= */
static void handle_wifi_mgmt_event(struct net_mgmt_event_callback *cb,
				   uint64_t mgmt_event, struct net_if *iface)
{
	switch (mgmt_event) {
	case NET_EVENT_WIFI_CONNECT_RESULT: {
		const struct wifi_status *status = (const struct wifi_status *)cb->info;
		if (status->status == 0) {
			printk("[Wi-Fi] Connected to %s\n", CONFIG_APP_WIFI_SSID);
			wifi_connected = true;
		} else {
			printk("[Wi-Fi] Connection failed (%d), retrying...\n", status->status);
			wifi_connected = false;
			wifi_has_ip = false;
		}
		break;
	}
	case NET_EVENT_WIFI_DISCONNECT_RESULT:
		printk("[Wi-Fi] Disconnected, auto-reconnect active...\n");
		wifi_connected = false;
		wifi_has_ip = false;
		break;
	case NET_EVENT_IPV4_ADDR_ADD: {
		struct net_if_config *cfg = net_if_get_config(iface);
		if (!cfg || !cfg->ip.ipv4) {
			break;
		}
		char buf[NET_IPV4_ADDR_LEN];
		for (int i = 0; i < NET_IF_MAX_IPV4_ADDR; i++) {
			if (cfg->ip.ipv4->unicast[i].ipv4.is_used) {
				net_addr_ntop(AF_INET,
					      &cfg->ip.ipv4->unicast[i].ipv4.address.in_addr,
					      buf, sizeof(buf));
				printk("\n======================================================\n");
				printk(">>> ESP32-S3-GEEK USB HID Barcode Scanner is LIVE! <<<\n");
				printk(">>> Open browser at: http://%s/ <<<\n", buf);
				printk("======================================================\n\n");
				wifi_has_ip = true;
				break;
			}
		}
		break;
	}
	case NET_EVENT_IPV4_ADDR_DEL:
		wifi_has_ip = false;
		break;
	default:
		break;
	}
}

static void trigger_wifi_connect(void)
{
	if (strlen(CONFIG_APP_WIFI_SSID) == 0) {
		printk("[Wi-Fi] ERROR: CONFIG_APP_WIFI_SSID is empty! Configure app/credentials.conf\n");
		return;
	}

	struct net_if *iface = net_if_get_default();
	struct wifi_connect_req_params params = {
		.ssid = CONFIG_APP_WIFI_SSID,
		.ssid_length = strlen(CONFIG_APP_WIFI_SSID),
		.psk = CONFIG_APP_WIFI_PSK,
		.psk_length = strlen(CONFIG_APP_WIFI_PSK),
		.channel = 0,
		.security = strlen(CONFIG_APP_WIFI_PSK) ? WIFI_SECURITY_TYPE_PSK : WIFI_SECURITY_TYPE_NONE,
	};

	printk("[Wi-Fi] Connecting to '%s'...\n", CONFIG_APP_WIFI_SSID);
	int ret = net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &params, sizeof(params));
	if (ret != 0) {
		printk("[Wi-Fi] Connect request returned %d\n", ret);
	}
}

static void configure_static_ip_if_set(void)
{
	if (strlen(CONFIG_APP_STATIC_IP) == 0) {
		return;
	}

	struct net_if *iface = net_if_get_default();
	struct in_addr addr, netmask, gw;

	if (net_addr_pton(AF_INET, CONFIG_APP_STATIC_IP, &addr) == 0) {
		net_if_ipv4_addr_add(iface, &addr, NET_ADDR_MANUAL, 0);
		if (strlen(CONFIG_APP_STATIC_NETMASK) > 0 &&
		    net_addr_pton(AF_INET, CONFIG_APP_STATIC_NETMASK, &netmask) == 0) {
			net_if_ipv4_set_netmask_by_addr(iface, &addr, &netmask);
		}
		if (strlen(CONFIG_APP_STATIC_GW) > 0 &&
		    net_addr_pton(AF_INET, CONFIG_APP_STATIC_GW, &gw) == 0) {
			net_if_ipv4_set_gw(iface, &gw);
		}
	}
}

/* ========================================================================= */
/* Main Entry Point                                                          */
/* ========================================================================= */
int main(void)
{
	struct usbd_context *usbd;
	int ret;

	/* 1. Register & enable USB Composite Device (HID Keyboard + CDC ACM) */
	hid_dev = DEVICE_DT_GET_ONE(zephyr_hid_device);
	if (!device_is_ready(hid_dev)) {
		return -EIO;
	}

	ret = hid_device_register(hid_dev, hid_report_desc,
				  sizeof(hid_report_desc), &kb_ops);
	if (ret != 0) {
		return ret;
	}

	if (IS_ENABLED(CONFIG_USBD_HID_SET_POLLING_PERIOD)) {
		(void)hid_device_set_in_polling(hid_dev, 1000);
		(void)hid_device_set_out_polling(hid_dev, 1000);
	}

	usbd = sample_usbd_init_device(usbd_msg_cb);
	if (usbd == NULL) {
		return -ENODEV;
	}

	if (!usbd_can_detect_vbus(usbd)) {
		ret = usbd_enable(usbd);
		if (ret != 0) {
			return ret;
		}
	}

	k_sleep(K_MSEC(500));
	printk("\n======================================================\n");
	printk("Waveshare ESP32-S3-GEEK: USB HID Barcode Scanner (%s)\n", SCANNER_ID);
	printk("======================================================\n");

	/* 2. Start Wi-Fi Station & HTTP Server */
	net_mgmt_init_event_callback(&wifi_cb, handle_wifi_mgmt_event,
				     NET_EVENT_WIFI_CONNECT_RESULT |
				     NET_EVENT_WIFI_DISCONNECT_RESULT);
	net_mgmt_add_event_callback(&wifi_cb);

	net_mgmt_init_event_callback(&ipv4_cb, handle_wifi_mgmt_event,
				     NET_EVENT_IPV4_ADDR_ADD |
				     NET_EVENT_IPV4_ADDR_DEL);
	net_mgmt_add_event_callback(&ipv4_cb);

	configure_static_ip_if_set();
	trigger_wifi_connect();

	int server_fd = -1;
	int64_t last_reconnect = k_uptime_get();

	while (1) {
		int64_t now = k_uptime_get();

		if (!wifi_connected && (now - last_reconnect > 5000)) {
			last_reconnect = now;
			trigger_wifi_connect();
		}

		if (!wifi_has_ip) {
			if (server_fd >= 0) {
				zsock_close(server_fd);
				server_fd = -1;
			}
			k_sleep(K_MSEC(250));
			continue;
		}

		if (server_fd < 0) {
			server_fd = zsock_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
			if (server_fd < 0) {
				k_sleep(K_MSEC(500));
				continue;
			}

			int opt = 1;
			zsock_setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

			struct sockaddr_in bind_addr = {
				.sin_family = AF_INET,
				.sin_port = htons(HTTP_PORT),
				.sin_addr.s_addr = htonl(INADDR_ANY),
			};

			if (zsock_bind(server_fd, (struct sockaddr *)&bind_addr,
				       sizeof(bind_addr)) < 0 ||
			    zsock_listen(server_fd, 5) < 0) {
				printk("[HTTP] Bind/listen failed (errno %d)\n", errno);
				zsock_close(server_fd);
				server_fd = -1;
				k_sleep(K_MSEC(1000));
				continue;
			}

			printk("[HTTP] Barcode Scanner Web UI listening on port %d\n", HTTP_PORT);
		}

		struct zsock_pollfd pfd = {
			.fd = server_fd,
			.events = ZSOCK_POLLIN,
			.revents = 0,
		};

		ret = zsock_poll(&pfd, 1, 250);
		if (ret > 0 && (pfd.revents & (ZSOCK_POLLERR | ZSOCK_POLLHUP))) {
			zsock_close(server_fd);
			server_fd = -1;
			continue;
		}

		if (ret > 0 && (pfd.revents & ZSOCK_POLLIN)) {
			struct sockaddr_in client_addr;
			socklen_t client_len = sizeof(client_addr);
			int client_fd = zsock_accept(server_fd,
						     (struct sockaddr *)&client_addr,
						     &client_len);
			if (client_fd >= 0) {
				handle_http_client(client_fd);
			}
		}
	}

	return 0;
}
