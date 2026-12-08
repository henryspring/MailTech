#include "cloud.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"
#include "provisioning.h"
#include "psa/crypto.h"
#include "sdkconfig.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char s_device_token[65];
static bool s_initialized;

static const char *TAG = "cloud";
typedef struct {
        uint8_t *data;
        size_t length;
        uint8_t id;
} CloudImage;

// One pending image plus the one being uploaded, without copying JPEG bytes.
static QueueHandle_t s_images;
static TaskHandle_t s_cloud_task;
static QueueHandle_t s_battery_reports;
static TaskHandle_t s_battery_task;

typedef struct {
        char text[481];
} BatteryReport;

static esp_err_t enqueue_image(uint8_t *data, size_t length, uint8_t id) {
    esp_err_t err = ESP_OK;

    if (!data || length < 4 || length > 128u * 1024u)
        err = ESP_ERR_INVALID_ARG;
    else if (!s_images)
        err = ESP_ERR_INVALID_STATE;
    else {
        CloudImage image = {.data = data, .length = length, .id = id};
        if (xQueueSend(s_images, &image, 0) != pdPASS)
            err = ESP_ERR_NO_MEM;
    }

    if (err != ESP_OK)
        free(data);

    return err;
}

void cloud_image_ready(uint8_t *data, size_t length, uint8_t image_id) {
    esp_err_t err = enqueue_image(data, length, image_id);

    if (err != ESP_OK)
        ESP_LOGW(TAG, "Dropped image %u: %s (upload queue unavailable or full)", image_id, esp_err_to_name(err));
    else
        ESP_LOGI(TAG, "Queued image %u (%u bytes) for cloud upload", image_id, (unsigned)length);
}

static esp_err_t upload_payload(const char *data, size_t length, const char *endpoint, const char *content_type,
                                int *http_status) {
    *http_status = 0;
    uint8_t mac[6];

    esp_err_t err = esp_wifi_get_mac(WIFI_IF_STA, mac);
    if (err != ESP_OK)
        return err;

    char url[256];
    const char *base = CONFIG_MAILBOX_CLOUD_URL;

    size_t base_len = strlen(base);
    while (base_len && base[base_len - 1] == '/')
        --base_len;

    int n = snprintf(url, sizeof(url), "%.*s/mailboxes/MB-%02X%02X/%s", (int)base_len, base, mac[4], mac[5], endpoint);
    if (n < 0 || (size_t)n >= sizeof(url))
        return ESP_ERR_INVALID_SIZE;

    const esp_http_client_config_t config = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .timeout_ms = 30000,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .disable_auto_redirect = true,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client)
        return ESP_ERR_NO_MEM;

    char authorization[sizeof("Bearer ") - 1 + sizeof(s_device_token)];
    snprintf(authorization, sizeof(authorization), "Bearer %s", s_device_token);

    err = esp_http_client_set_header(client, "Authorization", authorization);
    if (err == ESP_OK)
        err = esp_http_client_set_header(client, "Content-Type", content_type);
    if (err == ESP_OK)
        err = esp_http_client_set_post_field(client, data, (int)length);
    if (err == ESP_OK) {
        err = esp_http_client_perform(client);
        *http_status = esp_http_client_get_status_code(client);
        if (err == ESP_OK && (*http_status < 200 || *http_status >= 300))
            err = ESP_FAIL;
    }

    esp_http_client_cleanup(client);
    return err;
}

static esp_err_t upload_image(const CloudImage *image, int *http_status) {
    return upload_payload((const char *)image->data, image->length, "upload", "image/jpeg", http_status);
}

void cloud_text_ready(const char *text) {
    // Copy the receiver's borrowed buffer without blocking radio ACKs.
    if (!text || strncmp(text, "kind=battery;", 13) != 0)
        return;

    size_t length = strnlen(text, 481);
    if (!length || length > 480 || !s_battery_reports)
        return;

    BatteryReport report = {0};
    memcpy(report.text, text, length);
    if (xQueueSend(s_battery_reports, &report, 0) != pdPASS)
        ESP_LOGW(TAG, "Battery report queue full; dropping report");
}

static void battery_upload_task(void *arg) {
    (void)arg;
    BatteryReport report;

    while (true) {
        if (xQueueReceive(s_battery_reports, &report, portMAX_DELAY) != pdPASS)
            continue;

        for (unsigned attempt = 1; attempt <= 3; ++attempt) {
            while (!provisioning_is_connected())
                vTaskDelay(pdMS_TO_TICKS(1000));

            int status;
            esp_err_t err = upload_payload(report.text, strlen(report.text), "battery", "text/plain", &status);
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "Battery telemetry uploaded, HTTP %d", status);
                break;
            }

            ESP_LOGW(TAG, "Battery upload attempt %u failed: %s, HTTP %d", attempt, esp_err_to_name(err), status);
            if (status >= 400 && status < 500 && status != 408 && status != 429)
                break;
            if (attempt < 3)
                vTaskDelay(pdMS_TO_TICKS(2000 * attempt));
        }
    }
}

static void cloud_task(void *arg) {
    (void)arg;
    CloudImage image;

    while (true) {
        // Queue receive is the image-ready signal. No image means no polling.
        if (xQueueReceive(s_images, &image, portMAX_DELAY) != pdPASS)
            continue;

        for (unsigned attempt = 1; attempt <= 3; ++attempt) {
            // Retain this image while Wi-Fi reconnects; never block the receiver.
            if (!provisioning_is_connected()) {
                ESP_LOGW(TAG, "Image %u (%u bytes) waiting for Wi-Fi/IP; retained in RAM until connected", image.id,
                         (unsigned)image.length);

                while (!provisioning_is_connected())
                    vTaskDelay(pdMS_TO_TICKS(1000));

                ESP_LOGI(TAG, "Wi-Fi connected; resuming image %u upload", image.id);
            }

            ESP_LOGI(TAG, "Uploading image %u (%u bytes), attempt %u", image.id, (unsigned)image.length, attempt);
            int status;
            esp_err_t err = upload_image(&image, &status);
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "Uploaded image %u (%u bytes), HTTP %d", image.id, (unsigned)image.length, status);
                break;
            }

            ESP_LOGW(TAG, "Image %u upload attempt %u failed: %s, HTTP %d", image.id, attempt, esp_err_to_name(err),
                     status);
            // Permanent rejection needs configuration/data changes, not retries.
            if (status >= 300 && status < 500 && status != 408 && status != 429)
                break;
            if (attempt < 3)
                vTaskDelay(pdMS_TO_TICKS(5000));
        }
        free(image.data);
    }
}

esp_err_t cloud_start(void) {
    if (s_cloud_task)
        return ESP_OK;

    if (!s_initialized)
        return ESP_ERR_INVALID_STATE;

    if (strncmp(CONFIG_MAILBOX_CLOUD_URL, "https://", 8) != 0)
        return ESP_ERR_INVALID_ARG;

    s_images = xQueueCreate(1, sizeof(CloudImage));
    if (!s_images)
        return ESP_ERR_NO_MEM;

    s_battery_reports = xQueueCreate(4, sizeof(BatteryReport));
    if (!s_battery_reports) {
        vQueueDelete(s_images);
        s_images = NULL;

        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(battery_upload_task, "battery_upload", 8192, NULL, 4, &s_battery_task) != pdPASS) {
        vQueueDelete(s_battery_reports);
        s_battery_reports = NULL;

        vQueueDelete(s_images);
        s_images = NULL;

        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(cloud_task, "cloud_upload", 8192, NULL, 4, &s_cloud_task) != pdPASS) {
        vTaskDelete(s_battery_task);
        s_battery_task = NULL;

        vQueueDelete(s_battery_reports);
        s_battery_reports = NULL;

        vQueueDelete(s_images);
        s_images = NULL;

        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

static bool lowercase_hex(const char *value, size_t count) {
    if (!value || strlen(value) != count)
        return false;

    for (size_t i = 0; i < count; i++) {
        if (!((value[i] >= '0' && value[i] <= '9') || (value[i] >= 'a' && value[i] <= 'f')))
            return false;
    }

    return true;
}

static void to_hex(const uint8_t *bytes, size_t size, char *out) {
    static const char alphabet[] = "0123456789abcdef";
    for (size_t i = 0; i < size; ++i) {
        out[2 * i] = alphabet[bytes[i] >> 4];
        out[2 * i + 1] = alphabet[bytes[i] & 15];
    }
    out[2 * size] = '\0';
}

esp_err_t cloud_init(void) {
    if (s_initialized)
        return ESP_OK;
    if (strlen(CONFIG_MAILBOX_ENROLLMENT_TOKEN) < 32)
        return ESP_ERR_INVALID_STATE;

    nvs_handle_t nvs;
    esp_err_t err = nvs_open("mailbox_cloud", NVS_READWRITE, &nvs);
    if (err != ESP_OK)
        return err;

    size_t size = sizeof(s_device_token);
    err = nvs_get_str(nvs, "device_token", s_device_token, &size);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        uint8_t random_bytes[32];
        esp_fill_random(random_bytes, sizeof(random_bytes));
        to_hex(random_bytes, sizeof(random_bytes), s_device_token);
        memset(random_bytes, 0, sizeof(random_bytes));

        err = nvs_set_str(nvs, "device_token", s_device_token);
        if (err == ESP_OK)
            err = nvs_commit(nvs);

    } else if (err == ESP_OK && !lowercase_hex(s_device_token, 64))
        err = ESP_ERR_INVALID_STATE;

    nvs_close(nvs);
    if (err != ESP_OK)
        return err;

    psa_status_t status = psa_crypto_init();
    if (status != PSA_SUCCESS)
        return ESP_FAIL;

    s_initialized = true;
    return ESP_OK;
}

esp_err_t cloud_make_claim(const char *nonce, char *out, size_t out_size) {
    if (!s_initialized || !lowercase_hex(nonce, 32) || !out || out_size == 0)
        return ESP_ERR_INVALID_ARG;

    uint8_t mac[6];
    esp_err_t err = esp_wifi_get_mac(WIFI_IF_STA, mac);
    if (err != ESP_OK)
        return err;

    char mailbox_id[12];
    snprintf(mailbox_id, sizeof(mailbox_id), "MB-%02X%02X", mac[4], mac[5]);
    char message[160];
    int len = snprintf(message, sizeof(message), "letterpeek-claim-v1|%s|%s|%s", mailbox_id, s_device_token, nonce);
    if (len < 0 || (size_t)len >= sizeof(message))
        return ESP_ERR_INVALID_SIZE;

    psa_key_attributes_t attrs = PSA_KEY_ATTRIBUTES_INIT;
    psa_set_key_usage_flags(&attrs, PSA_KEY_USAGE_SIGN_MESSAGE);
    psa_set_key_algorithm(&attrs, PSA_ALG_HMAC(PSA_ALG_SHA_256));
    psa_set_key_type(&attrs, PSA_KEY_TYPE_HMAC);
    psa_key_id_t key = 0;
    psa_status_t status = psa_import_key(&attrs, (const uint8_t *)CONFIG_MAILBOX_ENROLLMENT_TOKEN,
                                         strlen(CONFIG_MAILBOX_ENROLLMENT_TOKEN), &key);

    psa_reset_key_attributes(&attrs);
    if (status != PSA_SUCCESS)
        return ESP_FAIL;

    uint8_t mac_bytes[32];
    size_t mac_size = 0;
    status = psa_mac_compute(key, PSA_ALG_HMAC(PSA_ALG_SHA_256), (const uint8_t *)message, (size_t)len, mac_bytes,
                             sizeof(mac_bytes), &mac_size);

    psa_status_t destroy_status = psa_destroy_key(key);
    if (status != PSA_SUCCESS || destroy_status != PSA_SUCCESS || mac_size != 32)
        return ESP_FAIL;

    char proof[65];
    to_hex(mac_bytes, sizeof(mac_bytes), proof);
    memset(mac_bytes, 0, sizeof(mac_bytes));
    len = snprintf(out, out_size, "{\"mailboxId\":\"%s\",\"deviceToken\":\"%s\",\"nonce\":\"%s\",\"proof\":\"%s\"}",
                   mailbox_id, s_device_token, nonce, proof);

    memset(proof, 0, sizeof(proof));
    return len < 0 || (size_t)len >= out_size ? ESP_ERR_INVALID_SIZE : ESP_OK;
}
