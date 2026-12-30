#include "ota_flash.h"

#include <zephyr/app_version.h>
#include <zephyr/dfu/flash_img.h>
#include <zephyr/dfu/mcuboot.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>

LOG_MODULE_REGISTER(ota_flash, LOG_LEVEL_INF);

/* MCUboot image format (bootutil/image.h) */
#define IMG_MAGIC 0x96f3b83dU
#define IMG_HDR_LEN 32U
#define IMG_TLV_MAGIC 0x6907U

#define RUNNING_AREA PARTITION_ID(slot0_partition)
#define SPARE_AREA PARTITION_ID(slot1_partition)

/* Room for the bootloader's swap status at the end of the slot */
#define SLOT_RESERVE (64U * 1024U)

#define TRIAL_WDT_MS 20000U /* the driver resets after twice this */

static const struct device *const wdt = DEVICE_DT_GET(DT_ALIAS(watchdog0));
static struct flash_img_context img_ctx;

static int area_read(uint8_t id, off_t off, void *buf, size_t len)
{
	const struct flash_area *fa;
	int err = flash_area_open(id, &fa);

	if (err) {
		return err;
	}
	err = flash_area_read(fa, off, buf, len);
	flash_area_close(fa);
	return err;
}

int ota_flash_running_read(uint32_t off, void *buf, size_t len)
{
	return area_read(RUNNING_AREA, off, buf, len);
}

int ota_flash_running_size(uint32_t *size)
{
	uint8_t hdr[IMG_HDR_LEN];
	uint8_t tlv[4];
	int err = ota_flash_running_read(0, hdr, sizeof(hdr));

	if (err) {
		return err;
	}
	if (sys_get_le32(&hdr[0]) != IMG_MAGIC) {
		return -ENOEXEC;
	}

	/* header, image, protected TLVs, then the TLV area with its own length */
	uint32_t end = sys_get_le16(&hdr[8]) + sys_get_le16(&hdr[10]) + sys_get_le32(&hdr[12]);

	if (end > ota_flash_max_size()) {
		return -ENOEXEC;
	}
	err = ota_flash_running_read(end, tlv, sizeof(tlv));
	if (err) {
		return err;
	}
	if (sys_get_le16(&tlv[0]) != IMG_TLV_MAGIC) {
		return -ENOEXEC;
	}
	*size = end + sys_get_le16(&tlv[2]);
	return 0;
}

uint32_t ota_flash_max_size(void)
{
	return PARTITION_SIZE(slot1_partition) - SLOT_RESERVE;
}

int ota_flash_begin(void)
{
	return flash_img_init(&img_ctx);
}

int ota_flash_write(const void *buf, size_t len, bool flush)
{
	return flash_img_buffered_write(&img_ctx, buf, len, flush);
}

int ota_flash_spare_read(uint32_t off, void *buf, size_t len)
{
	return area_read(SPARE_AREA, boot_get_image_start_offset(SPARE_AREA) + (off_t)off, buf,
			 len);
}

int ota_flash_activate(void)
{
	return boot_request_upgrade(BOOT_UPGRADE_TEST);
}

bool ota_flash_on_trial(void)
{
	return mcuboot_swap_type() == BOOT_SWAP_TYPE_REVERT;
}

int ota_flash_confirm(void)
{
	return boot_write_img_confirmed();
}

void ota_flash_watchdog(bool on)
{
	const struct wdt_timeout_cfg cfg = {
		.window.max = TRIAL_WDT_MS,
		.flags = WDT_FLAG_RESET_SOC,
	};

	if (!on) {
		(void)wdt_disable(wdt);
	} else if (!device_is_ready(wdt) || wdt_install_timeout(wdt, &cfg) < 0 ||
		   wdt_setup(wdt, 0) != 0) {
		LOG_WRN("Trial watchdog not available");
	}
}

void ota_flash_watchdog_feed(void)
{
	(void)wdt_feed(wdt, 0);
}

const char *ota_flash_version(void)
{
	return APP_VERSION_STRING;
}

const char *ota_flash_board(void)
{
	/* Not CONFIG_BOARD_TARGET: other C5 boards share it but not this wiring */
	return "ESP32-C5-WROOM-1-N16R8";
}

void ota_flash_reboot(void)
{
	log_flush();
	sys_reboot(SYS_REBOOT_COLD);
}
