// Extra bindings for the `espressif/esp_cam_sensor` managed component (see Cargo.toml).
#if defined(ESP_IDF_COMP_ESPRESSIF__ESP_CAM_SENSOR_ENABLED)
#include "esp_cam_sensor.h"
#include "esp_sccb_intf.h"
#include "esp_sccb_i2c.h"
#include "ov9281.h"
#endif

// Cache maintenance for DMA buffers (esp_cache_msync).
#include "esp_cache.h"
