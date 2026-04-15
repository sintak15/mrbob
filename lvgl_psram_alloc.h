#pragma once

#include <stddef.h>

#include <esp_heap_caps.h>

static inline void* lvgl_psram_malloc(size_t size) {
  if (size == 0) {
    return NULL;
  }

  void* ptr = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (ptr == NULL) {
    ptr = heap_caps_malloc(size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  if (ptr == NULL) {
    ptr = heap_caps_malloc(size, MALLOC_CAP_8BIT);
  }
  return ptr;
}

static inline void lvgl_psram_free(void* ptr) {
  if (ptr != NULL) {
    heap_caps_free(ptr);
  }
}

static inline void* lvgl_psram_realloc(void* ptr, size_t size) {
  if (size == 0) {
    if (ptr != NULL) {
      heap_caps_free(ptr);
    }
    return NULL;
  }

  void* out = heap_caps_realloc(ptr, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  if (out == NULL) {
    out = heap_caps_realloc(ptr, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  }
  if (out == NULL) {
    out = heap_caps_realloc(ptr, size, MALLOC_CAP_8BIT);
  }
  return out;
}
