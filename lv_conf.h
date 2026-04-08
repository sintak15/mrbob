#pragma once

// Project-level LVGL overrides.
// Keep LVGL's defaults for everything except heap size so the UI can
// accommodate additional recorder widgets without allocation failures.

#define LV_MEM_SIZE (128U * 1024U)
