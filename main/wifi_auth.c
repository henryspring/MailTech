#include "wifi_auth.h"
#include "esp_eap_client.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "nvs.h"
#include <string.h>

// NVS is the same local storage used for the module's normal Wi-Fi credentials.
// Save only after a successful connection; bind EAP credentials to their SSID.
typedef struct {
        uint8_t version;
        uint8_t method;
        char ssid[33];
        char username[128];
        char password[128];
        char identity[128];
        char domain[254];
} auth_config_t;

static auth_config_t pending;
static EventGroupHandle_t state;
#define PREPARING BIT0
#define PENDING BIT1

static bool field(const uint8_t **cursor, size_t *remaining, char *out, size_t capacity) {
    if (*remaining < 2)
        return false;

    size_t length = ((size_t)(*cursor)[0] << 8) | (*cursor)[1];
    *cursor += 2;
    *remaining -= 2;

    if (length >= capacity || length > *remaining || memchr(*cursor, 0, length))
        return false;
    memcpy(out, *cursor, length);

    out[length] = 0;
    *cursor += length;
    *remaining -= length;

    return true;
}

static esp_err_t apply(const auth_config_t *config) {
    esp_err_t err = esp_wifi_sta_enterprise_disable();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        return err;
    if (config->method == 0)
        return ESP_OK;

#define EAP_CHECK(call)                                                                                                \
    do {                                                                                                               \
        err = (call);                                                                                                  \
        if (err != ESP_OK)                                                                                             \
            return err;                                                                                                \
    } while (0)

    EAP_CHECK(esp_eap_client_set_identity((const unsigned char *)config->identity, strlen(config->identity)));
    EAP_CHECK(esp_eap_client_set_username((const unsigned char *)config->username, strlen(config->username)));
    EAP_CHECK(esp_eap_client_set_password((const unsigned char *)config->password, strlen(config->password)));
    EAP_CHECK(esp_eap_client_use_default_cert_bundle(true));
    EAP_CHECK(esp_eap_client_set_domain_name(config->domain));
    EAP_CHECK(esp_eap_client_set_eap_methods(config->method == 1 ? ESP_EAP_TYPE_PEAP : ESP_EAP_TYPE_TTLS));
    if (config->method != 1) {
        EAP_CHECK(esp_eap_client_set_ttls_phase2_method(config->method == 2 ? ESP_EAP_TTLS_PHASE2_MSCHAPV2
                                                                            : ESP_EAP_TTLS_PHASE2_PAP));
    }
    EAP_CHECK(esp_wifi_sta_enterprise_enable());
#undef EAP_CHECK

    return ESP_OK;
}

static bool valid(const auth_config_t *config) {
    if (config->version != 1 || config->method > 3 || !config->ssid[0])
        return false;
    if (config->method == 0)
        return true;
    if (!config->username[0] || !config->password[0] || !config->identity[0] || !config->domain[0])
        return false;

    for (const char *p = config->domain; *p; ++p) {
        if (!((*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z') || (*p >= '0' && *p <= '9') || *p == '.' ||
              *p == '-'))
            return false;
    }
    return true;
}

esp_err_t mailbox_wifi_auth_prepare(const uint8_t *data, size_t length) {
    if (!state || !data || length < 2)
        return ESP_ERR_INVALID_ARG;

    auth_config_t config = {.version = data[0], .method = data[1]};
    const uint8_t *cursor = data + 2;
    size_t remaining = length - 2;
    if (!field(&cursor, &remaining, config.ssid, sizeof(config.ssid)) ||
        !field(&cursor, &remaining, config.username, sizeof(config.username)) ||
        !field(&cursor, &remaining, config.password, sizeof(config.password)) ||
        !field(&cursor, &remaining, config.identity, sizeof(config.identity)) ||
        !field(&cursor, &remaining, config.domain, sizeof(config.domain)) || remaining || !valid(&config)) {
        memset(&config, 0, sizeof(config));
        return ESP_ERR_INVALID_ARG;
    }

    xEventGroupSetBits(state, PREPARING);
    esp_wifi_disconnect();
    esp_err_t err = apply(&config);
    if (err == ESP_OK) {
        pending = config;
        xEventGroupSetBits(state, PENDING);
    } else {
        xEventGroupClearBits(state, PREPARING | PENDING);
        memset(&pending, 0, sizeof(pending));
    }

    memset(&config, 0, sizeof(config));
    return err;
}

bool mailbox_wifi_auth_preparing(void) { return state && (xEventGroupGetBits(state) & PREPARING); }

void mailbox_wifi_auth_received(void) {
    if (state)
        xEventGroupClearBits(state, PREPARING);
}

esp_err_t mailbox_wifi_auth_commit(void) {
    if (!state || !(xEventGroupGetBits(state) & PENDING))
        return ESP_OK;

    wifi_config_t wifi;
    esp_err_t err = esp_wifi_get_config(WIFI_IF_STA, &wifi);
    if (err != ESP_OK)
        return err;

    if (strncmp((const char *)wifi.sta.ssid, pending.ssid, sizeof(wifi.sta.ssid)) != 0)
        return ESP_ERR_INVALID_STATE;

    nvs_handle_t handle;
    err = nvs_open("mailbox_eap", NVS_READWRITE, &handle);
    if (err != ESP_OK)
        return err;
    if (pending.method) {
        err = nvs_set_blob(handle, "config", &pending, sizeof(pending));
    } else {
        err = nvs_erase_key(handle, "config");
        if (err == ESP_ERR_NVS_NOT_FOUND)
            err = ESP_OK;
    }
    if (err == ESP_OK)
        err = nvs_commit(handle);

    nvs_close(handle);
    if (err == ESP_OK) {
        memset(&pending, 0, sizeof(pending));
        xEventGroupClearBits(state, PENDING);
    }
    return err;
}

esp_err_t mailbox_wifi_auth_restore(void) {
    state = xEventGroupCreate();
    if (!state)
        return ESP_ERR_NO_MEM;

    nvs_handle_t handle;
    esp_err_t err = nvs_open("mailbox_eap", NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND)
        return ESP_OK;
    if (err != ESP_OK)
        return err;

    auth_config_t config = {0};
    size_t length = sizeof(config);
    err = nvs_get_blob(handle, "config", &config, &length);
    nvs_close(handle);
    if (err == ESP_ERR_NVS_NOT_FOUND)
        return ESP_OK;
    if (err != ESP_OK)
        return err;

    // Validate termination before using data loaded from flash as strings.
    if (length != sizeof(config) || config.ssid[32] || config.username[127] || config.password[127] ||
        config.identity[127] || config.domain[253] || !valid(&config))
        return ESP_ERR_INVALID_STATE;

    wifi_config_t wifi;
    err = esp_wifi_get_config(WIFI_IF_STA, &wifi);
    if (err == ESP_OK && strncmp((const char *)wifi.sta.ssid, config.ssid, sizeof(wifi.sta.ssid)) == 0) {
        err = apply(&config);
    }

    memset(&config, 0, sizeof(config));
    return err;
}
