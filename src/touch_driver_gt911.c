#include "touch_driver_gt911/touch_driver_gt911.h"

#include <math.h>
#include <string.h>

#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#define GT911_ADDR_PRIMARY   0x5D
#define GT911_ADDR_SECONDARY 0x14
#define GT911_REG_POINT_INFO 0x814E
#define GT911_REG_POINT1     0x814F
#define GT911_MAX_TOUCHES    5

static const char* TAG = "gt911";

typedef struct {
    bool initialized;
    bool i2c_driver_installed;
    i2c_port_t i2c_port;
    uint8_t address;
    uint16_t width;
    uint16_t height;
    bool mirror_x;
    bool mirror_y;
    bool swap_xy;
    int16_t last_raw_x;
    int16_t last_raw_y;
    int16_t last_x;
    int16_t last_y;
    bool touch_active;
    bool touch_reported;
    uint16_t stable_press_ms;
    int64_t touch_start_us;
    touch_driver_gt911_calibration_t calibration;
} gt911_state_t;

static gt911_state_t s_state;

static esp_err_t gt911_write_u8(uint16_t reg, uint8_t value)
{
    uint8_t payload[3] = {
        (uint8_t)(reg >> 8),
        (uint8_t)(reg & 0xFF),
        value,
    };
    return i2c_master_write_to_device(s_state.i2c_port, s_state.address, payload, sizeof(payload), pdMS_TO_TICKS(20));
}

static esp_err_t gt911_read(uint16_t reg, uint8_t* data, size_t len)
{
    uint8_t reg_buf[2] = {
        (uint8_t)(reg >> 8),
        (uint8_t)(reg & 0xFF),
    };
    return i2c_master_write_read_device(s_state.i2c_port, s_state.address, reg_buf, sizeof(reg_buf), data, len, pdMS_TO_TICKS(20));
}

static esp_err_t gt911_probe_address(uint8_t address)
{
    uint8_t product_id[4];
    s_state.address = address;
    return gt911_read(0x8140, product_id, sizeof(product_id));
}

static int16_t clamp_coord(int32_t value, int32_t max_value)
{
    if (value < 0) {
        return 0;
    }
    if (value > max_value) {
        return (int16_t)max_value;
    }
    return (int16_t)value;
}

esp_err_t touch_driver_gt911_init(const touch_driver_gt911_config_t* config)
{
    if (config == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(&s_state, 0, sizeof(s_state));

    i2c_config_t i2c_cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = config->sda_gpio,
        .scl_io_num = config->scl_gpio,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = config->i2c_clock_hz ? config->i2c_clock_hz : 400000,
        .clk_flags = 0,
    };

    s_state.i2c_port = (i2c_port_t)config->i2c_port;
    s_state.width = config->width;
    s_state.height = config->height;
    s_state.mirror_x = config->mirror_x;
    s_state.mirror_y = config->mirror_y;
    s_state.swap_xy = config->swap_xy;
    s_state.stable_press_ms = (config->stable_press_ms == 0) ? 50 : config->stable_press_ms;
    s_state.calibration = config->calibration;

    esp_err_t err = i2c_param_config(s_state.i2c_port, &i2c_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_param_config failed: %d", err);
        return err;
    }

    err = i2c_driver_install(s_state.i2c_port, I2C_MODE_MASTER, 0, 0, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "i2c_driver_install failed: %d", err);
        return err;
    }
    s_state.i2c_driver_installed = (err == ESP_OK);

    err = gt911_probe_address(GT911_ADDR_PRIMARY);
    if (err != ESP_OK) {
        err = gt911_probe_address(GT911_ADDR_SECONDARY);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GT911 probe failed on 0x%02X and 0x%02X", GT911_ADDR_PRIMARY, GT911_ADDR_SECONDARY);
        touch_driver_gt911_deinit();
        return err;
    }

    s_state.initialized = true;
    ESP_LOGI(TAG, "GT911 ready on I2C port %d addr 0x%02X", s_state.i2c_port, s_state.address);
    return ESP_OK;
}

bool touch_driver_gt911_read(int16_t* x, int16_t* y)
{
    if (!s_state.initialized || x == NULL || y == NULL) {
        return false;
    }

    uint8_t point_info = 0;
    if (gt911_read(GT911_REG_POINT_INFO, &point_info, 1) != ESP_OK) {
        return false;
    }

    const bool buffer_ready = ((point_info >> 7) & 0x1U) != 0;
    const uint8_t touch_count = point_info & 0x0FU;
    if (!buffer_ready || touch_count == 0 || touch_count > GT911_MAX_TOUCHES) {
        (void)gt911_write_u8(GT911_REG_POINT_INFO, 0);
        s_state.touch_active = false;
        s_state.touch_reported = false;
        s_state.touch_start_us = 0;
        *x = s_state.last_x;
        *y = s_state.last_y;
        return false;
    }

    uint8_t point[7];
    if (gt911_read(GT911_REG_POINT1, point, sizeof(point)) != ESP_OK) {
        (void)gt911_write_u8(GT911_REG_POINT_INFO, 0);
        return false;
    }

    (void)gt911_write_u8(GT911_REG_POINT_INFO, 0);

    int32_t raw_x = (int32_t)point[1] | ((int32_t)point[2] << 8);
    int32_t raw_y = (int32_t)point[3] | ((int32_t)point[4] << 8);

    if (s_state.swap_xy) {
        int32_t tmp = raw_x;
        raw_x = raw_y;
        raw_y = tmp;
    }

    if (s_state.mirror_x) {
        raw_x = (int32_t)s_state.width - raw_x;
    }
    if (s_state.mirror_y) {
        raw_y = (int32_t)s_state.height - raw_y;
    }

    s_state.last_raw_x = clamp_coord(raw_x, (int32_t)s_state.width - 1);
    s_state.last_raw_y = clamp_coord(raw_y, (int32_t)s_state.height - 1);

    if (s_state.calibration.enabled) {
        const float calibrated_x = (s_state.calibration.a * (float)raw_x)
                                 + (s_state.calibration.b * (float)raw_y)
                                 + s_state.calibration.c;
        const float calibrated_y = (s_state.calibration.d * (float)raw_x)
                                 + (s_state.calibration.e * (float)raw_y)
                                 + s_state.calibration.f;
        raw_x = (int32_t)lroundf(calibrated_x);
        raw_y = (int32_t)lroundf(calibrated_y);
    }

    s_state.last_x = clamp_coord(raw_x, (int32_t)s_state.width - 1);
    s_state.last_y = clamp_coord(raw_y, (int32_t)s_state.height - 1);
    *x = s_state.last_x;
    *y = s_state.last_y;

    const int64_t now_us = esp_timer_get_time();
    if (!s_state.touch_active) {
        s_state.touch_active = true;
        s_state.touch_reported = false;
        s_state.touch_start_us = now_us;
    }

    if (s_state.touch_reported) {
        return true;
    }

    const int64_t stable_threshold_us = (int64_t)s_state.stable_press_ms * 1000;
    if ((now_us - s_state.touch_start_us) < stable_threshold_us) {
        return false;
    }

    s_state.touch_reported = true;
    return true;
}

void touch_driver_gt911_get_last_raw(int16_t* x, int16_t* y)
{
    if (x != NULL) {
        *x = s_state.last_raw_x;
    }
    if (y != NULL) {
        *y = s_state.last_raw_y;
    }
}

void touch_driver_gt911_set_calibration(const touch_driver_gt911_calibration_t* calibration)
{
    if (calibration == NULL) {
        s_state.calibration.enabled = false;
        s_state.calibration.a = 1.0f;
        s_state.calibration.b = 0.0f;
        s_state.calibration.c = 0.0f;
        s_state.calibration.d = 0.0f;
        s_state.calibration.e = 1.0f;
        s_state.calibration.f = 0.0f;
        return;
    }

    s_state.calibration = *calibration;
}

void touch_driver_gt911_deinit(void)
{
    if (s_state.i2c_driver_installed) {
        i2c_driver_delete(s_state.i2c_port);
    }
    memset(&s_state, 0, sizeof(s_state));
}
