#ifndef OTA_FLASH_H_
#define OTA_FLASH_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Firmware slots and bootloader, as needed by the over-the-air update */

/** Size in bytes of the running signed image (header to last signature byte). */
int ota_flash_running_size(uint32_t *size);
int ota_flash_running_read(uint32_t off, void *buf, size_t len);

/** Largest image the spare slot accepts. */
uint32_t ota_flash_max_size(void);

/** Write an image to the spare slot in order; flush with the last piece. */
int ota_flash_begin(void);
int ota_flash_write(const void *buf, size_t len, bool flush);
int ota_flash_spare_read(uint32_t off, void *buf, size_t len);

/** Have the bootloader try the spare slot at the next boot. */
int ota_flash_activate(void);

/** True if this firmware is on trial: unless confirmed, the next boot reverts it. */
bool ota_flash_on_trial(void);
int ota_flash_confirm(void);

/** Watchdog for the trial, so that firmware that hangs is reverted too. */
void ota_flash_watchdog(bool on);
void ota_flash_watchdog_feed(void);

const char *ota_flash_version(void);
const char *ota_flash_board(void);
void ota_flash_reboot(void);

#endif /* OTA_FLASH_H_ */
