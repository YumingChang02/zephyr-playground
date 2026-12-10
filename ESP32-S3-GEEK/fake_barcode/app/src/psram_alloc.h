#ifndef PSRAM_ALLOC_H
#define PSRAM_ALLOC_H

#include <stddef.h>

void *psram_malloc(size_t size);
void *psram_calloc(size_t nmemb, size_t size);
void *psram_realloc(void *ptr, size_t new_size);
void psram_free(void *ptr);

#endif /* PSRAM_ALLOC_H */
