// main.c
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2s.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_err.h"

#define TAG "DB_METER"

// I2S and mic pins (user provided)
#define PIN_I2S_WS   21
#define PIN_I2S_SCK  22
#define PIN_I2S_SD   23

#define I2S_NUM         I2S_NUM_0
#define SAMPLE_RATE     48000
#define I2S_BITS        I2S_BITS_PER_SAMPLE_32BIT
#define READ_LEN        512   // samples per read
#define ONE_SEC_US      1000000LL

// Calibration defaults
#define DEFAULT_REF_SPL 94.0f   // reference SPL used during calibration (dB)
#define CALIBRATION_SECONDS 5   // seconds to measure during calibration
#define NVS_NAMESPACE "db_meter"
#define NVS_KEY_CAL "cal_db"    // stored as float (blob)

// Button to trigger calibration at startup (hold low)
#define CAL_BUTTON_GPIO GPIO_NUM_0

static float calibration_db = 0.0f; // dB offset: dB_SPL = dBFS + calibration_db

static void i2s_init(void)
{
    i2s_config_t i2s_config = {
        .mode = I2S_MODE_MASTER | I2S_MODE_RX,
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = I2S_BITS,
        .channel_format = I2S_CHANNEL_FMT_ONLY_LEFT,
        .communication_format = I2S_COMM_FORMAT_I2S_MSB,
        .intr_alloc_flags = 0,
        .dma_buf_count = 4,
        .dma_buf_len = 512,
        .use_apll = false,
        .tx_desc_auto_clear = false,
    };

    i2s_pin_config_t pin_config = {
        .bck_io_num = PIN_I2S_SCK,
        .ws_io_num = PIN_I2S_WS,
        .data_out_num = I2S_PIN_NO_CHANGE,
        .data_in_num = PIN_I2S_SD
    };

    esp_err_t err = i2s_driver_install(I2S_NUM, &i2s_config, 0, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_driver_install failed: %s", esp_err_to_name(err));
        return;
    }
    err = i2s_set_pin(I2S_NUM, &pin_config);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "i2s_set_pin returned: %s", esp_err_to_name(err));
    }
    i2s_zero_dma_buffer(I2S_NUM);
}

static esp_err_t nvs_save_calibration(float cal_db)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(h, NVS_KEY_CAL, &cal_db, sizeof(cal_db));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static esp_err_t nvs_load_calibration(float *out_cal_db)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    size_t required = sizeof(float);
    err = nvs_get_blob(h, NVS_KEY_CAL, out_cal_db, &required);
    nvs_close(h);
    return err;
}

// Run a calibration measurement for `seconds` using reference SPL `ref_spl`.
// Computes calibration_db = ref_spl - measured_dBFS and stores it in NVS.
static void run_calibration(int seconds, float ref_spl)
{
    ESP_LOGI(TAG, "Starting calibration: %d s, reference %.1f dB SPL", seconds, ref_spl);
    int32_t *buf = malloc(sizeof(int32_t) * READ_LEN);
    if (!buf) {
        ESP_LOGE(TAG, "malloc failed");
        return;
    }

    const float max_val = (float)((1 << 23) - 1);
    double sum_sq = 0.0;
    uint64_t sample_count = 0;
    int64_t start_us = esp_timer_get_time();
    while ((esp_timer_get_time() - start_us) < (int64_t)seconds * ONE_SEC_US) {
        size_t bytes_read = 0;
        i2s_read(I2S_NUM, buf, READ_LEN * sizeof(int32_t), &bytes_read, pdMS_TO_TICKS(200));
        int samples = bytes_read / sizeof(int32_t);
        for (int i = 0; i < samples; ++i) {
            int32_t raw = buf[i];
            int32_t s24 = raw >> 8; // INMP441: 24-bit left-justified in 32-bit
            double fs = (double)s24;
            sum_sq += fs * fs;
        }
        sample_count += samples;
    }

    if (sample_count == 0) {
        ESP_LOGW(TAG, "No samples collected during calibration");
        free(buf);
        return;
    }

    double rms = sqrt(sum_sq / (double)sample_count);
    double dbfs = 20.0 * log10(rms / max_val + 1e-12);
    float cal_db = (float)(ref_spl - dbfs);
    ESP_LOGI(TAG, "Calibration done: measured_dBFS=%.2f  computed_calibration_db=%.2f", dbfs, cal_db);

    if (nvs_save_calibration(cal_db) == ESP_OK) {
        ESP_LOGI(TAG, "Calibration saved to NVS");
        calibration_db = cal_db;
    } else {
        ESP_LOGW(TAG, "Failed to save calibration to NVS");
    }

    free(buf);
}

// Main task: accumulate 1 s windows, compute RMS, dBFS, dB SPL, and print peak/min for debug
static void db_task(void *arg)
{
    // NOTE: i2s_init() must NOT be called here; driver is installed once in app_main

    int32_t *buf = malloc(sizeof(int32_t) * READ_LEN);
    if (!buf) {
        ESP_LOGE(TAG, "malloc failed");
        vTaskDelete(NULL);
        return;
    }

    const float max_val = (float)((1 << 23) - 1);

    while (1) {
        double sum_sq = 0.0;
        uint64_t sample_count = 0;
        int32_t peak = 0, minv = 0;
        int64_t start_us = esp_timer_get_time();

        while ((esp_timer_get_time() - start_us) < ONE_SEC_US) {
            size_t bytes_read = 0;
            i2s_read(I2S_NUM, buf, READ_LEN * sizeof(int32_t), &bytes_read, pdMS_TO_TICKS(200));
            int samples = bytes_read / sizeof(int32_t);
            for (int i = 0; i < samples; ++i) {
                int32_t raw = buf[i];
                int32_t s24 = raw >> 8; // shift 24-bit left-justified data
                if (s24 > peak) peak = s24;
                if (s24 < minv) minv = s24;
                double fs = (double)s24;
                sum_sq += fs * fs;
            }
            sample_count += samples;
        }

        if (sample_count == 0) {
            ESP_LOGW(TAG, "No samples in 1s window");
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        double rms = sqrt(sum_sq / (double)sample_count);
        double dbfs = 20.0 * log10(rms / max_val + 1e-12);
        double dbspl = dbfs + calibration_db;

        ESP_LOGI(TAG, "1s samples=%llu RMS=%.1f peak=%d min=%d dBFS=%.2f dB_SPL(approx)=%.2f",
                 sample_count, rms, peak, minv, dbfs, dbspl);
    }

    free(buf);
    vTaskDelete(NULL);
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    // Configure calibration button GPIO as input with pullup (hold low to calibrate)
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << CAL_BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    // Install I2S driver once here
    i2s_init();

    // Try to load calibration from NVS
    float stored_cal = 0.0f;
    if (nvs_load_calibration(&stored_cal) == ESP_OK) {
        calibration_db = stored_cal;
        ESP_LOGI(TAG, "Loaded calibration_db=%.2f from NVS", calibration_db);
    } else {
        ESP_LOGI(TAG, "No calibration in NVS, using calibration_db=%.2f (default)", calibration_db);
    }

    // If button held low at startup, run calibration (uses I2S)
    int level = gpio_get_level(CAL_BUTTON_GPIO);
    if (level == 0) {
        ESP_LOGI(TAG, "Calibration button held low: running calibration for %d s", CALIBRATION_SECONDS);
        run_calibration(CALIBRATION_SECONDS, DEFAULT_REF_SPL);
    } else {
        ESP_LOGI(TAG, "Calibration button not held: skipping auto calibration");
    }

    // Start main logging task (task uses I2S but does NOT call i2s_init())
    xTaskCreate(db_task, "db_task", 4096, NULL, 5, NULL);
}
