#include "psram_alloc.h"

#include <stdint.h>
#include <string.h>
#include <zephyr/kernel.h>
#include <zephyr/multi_heap/shared_multi_heap.h>

#define ALLOC_HDR_SIZE 16
#define ALLOC_SRC_PSRAM 0x5053524DU
#define ALLOC_SRC_HEAP  0x48454150U

struct alloc_hdr {
	size_t size;
	uint32_t magic;
};

void *psram_malloc(size_t size)
{
	if (size == 0) {
		size = 1;
	}

	uint32_t magic = ALLOC_SRC_PSRAM;
	uint8_t *raw = shared_multi_heap_alloc(SMH_REG_ATTR_EXTERNAL, size + ALLOC_HDR_SIZE);

	if (!raw) {
		magic = ALLOC_SRC_HEAP;
		raw = k_malloc(size + ALLOC_HDR_SIZE);
		if (!raw) {
			return NULL;
		}
	}

	struct alloc_hdr *hdr = (struct alloc_hdr *)raw;
	hdr->size = size;
	hdr->magic = magic;
	return raw + ALLOC_HDR_SIZE;
}

void *psram_calloc(size_t nmemb, size_t size)
{
	if (nmemb != 0 && size > SIZE_MAX / nmemb) {
		return NULL;
	}

	size_t total = nmemb * size;
	void *ptr = psram_malloc(total);

	if (ptr) {
		memset(ptr, 0, total);
	}
	return ptr;
}

void psram_free(void *ptr)
{
	if (!ptr) {
		return;
	}

	uint8_t *raw = (uint8_t *)ptr - ALLOC_HDR_SIZE;
	struct alloc_hdr *hdr = (struct alloc_hdr *)raw;

	if (hdr->magic == ALLOC_SRC_PSRAM) {
		hdr->magic = 0;
		shared_multi_heap_free(raw);
	} else if (hdr->magic == ALLOC_SRC_HEAP) {
		hdr->magic = 0;
		k_free(raw);
	}
}

void *psram_realloc(void *ptr, size_t new_size)
{
	if (!ptr) {
		return psram_malloc(new_size);
	}
	if (new_size == 0) {
		psram_free(ptr);
		return NULL;
	}

	uint8_t *raw = (uint8_t *)ptr - ALLOC_HDR_SIZE;
	struct alloc_hdr *hdr = (struct alloc_hdr *)raw;
	size_t old_size = hdr->size;

	void *new_ptr = psram_malloc(new_size);

	if (!new_ptr) {
		return NULL;
	}

	memcpy(new_ptr, ptr, old_size < new_size ? old_size : new_size);
	psram_free(ptr);
	return new_ptr;
}
