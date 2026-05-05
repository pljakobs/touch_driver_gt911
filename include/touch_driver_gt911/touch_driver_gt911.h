#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool enabled;
    float a;
    float b;
    float c;
    float d;
    float e;
    float f;
} touch_driver_gt911_calibration_t;

typedef struct {
    int i2c_port;
    gpio_num_t sda_gpio;
    gpio_num_t scl_gpio;
    gpio_num_t int_gpio;
    gpio_num_t rst_gpio;
    uint16_t width;
    uint16_t height;
    bool mirror_x;
    bool mirror_y;
    bool swap_xy;
    uint32_t i2c_clock_hz;
    uint16_t stable_press_ms;
    touch_driver_gt911_calibration_t calibration;
} touch_driver_gt911_config_t;

esp_err_t touch_driver_gt911_init(const touch_driver_gt911_config_t* config);
bool touch_driver_gt911_read(int16_t* x, int16_t* y);
void touch_driver_gt911_get_last_raw(int16_t* x, int16_t* y);
void touch_driver_gt911_set_calibration(const touch_driver_gt911_calibration_t* calibration);
void touch_driver_gt911_deinit(void);

#ifdef __cplusplus
}
#endif
