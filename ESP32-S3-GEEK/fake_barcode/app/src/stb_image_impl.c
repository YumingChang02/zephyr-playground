#include "psram_alloc.h"

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#define STBI_ONLY_PNG
#define STBI_NO_STDIO
#define STBI_NO_HDR
#define STBI_NO_LINEAR
#define STBI_MALLOC(sz)       psram_malloc(sz)
#define STBI_REALLOC(p, nsz)  psram_realloc(p, nsz)
#define STBI_FREE(p)          psram_free(p)

#include "stb_image.h"
