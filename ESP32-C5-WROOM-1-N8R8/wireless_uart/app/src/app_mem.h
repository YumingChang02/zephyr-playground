#ifndef APP_MEM_H_
#define APP_MEM_H_

/*
 * Zero-initialised storage in PSRAM. The C5 has only 384 KB of internal SRAM, so
 * buffers that are never touched by DMA or by an IRAM-only interrupt live here.
 * Thread stacks must stay internal: PSRAM is unreachable during flash writes.
 */
#ifdef CONFIG_ESP_SPIRAM
#define APP_PSRAM_BSS __attribute__((section(".ext_ram.bss.app")))
#else
#define APP_PSRAM_BSS
#endif

#endif /* APP_MEM_H_ */
