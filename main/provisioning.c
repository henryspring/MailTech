/* Wi-Fi Provisioning Manager Example

   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>

#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>

#include <esp_attr.h>
#include <esp_event.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_wifi.h>
#include <nvs_flash.h>

#include <network_provisioning/manager.h>
#include <network_provisioning/scheme_ble.h>

#include "cloud.h"
#include "wifi_auth.h"

static const char *TAG = "provisioning";

#define MAX_RETRIES 5

/* Signal Wi-Fi events on this event-group */
const int WIFI_CONNECTED_EVENT = BIT0;
#define WIFI_RECONNECT_EVENT BIT1
#define WIFI_SAVED_CONNECTION_EVENT BIT2
static EventGroupHandle_t wifi_event_group;
static unsigned int failed_connection_attempts;
/* Survive the software restart needed to reclaim Bluetooth memory after the
 * provisioning manager has freed BTDM. Saved Wi-Fi credentials stay in NVS.
 * A power cycle permits another five attempts at the saved connection. */
#define BLUETOOTH_FALLBACK_MAGIC 0x424C4535U
RTC_NOINIT_ATTR static uint32_t bluetooth_fallback_requested;

#define PROV_TRANSPORT_BLE "ble"

static char sec2_salt[16];
static char sec2_verifier[384];

static int hex_digit(char value) {
    if (value >= '0' && value <= '9')
        return value - '0';
    if (value >= 'a' && value <= 'f')
        return value - 'a' + 10;
    if (value >= 'A' && value <= 'F')
        return value - 'A' + 10;
    return -1;
}

static esp_err_t decode_provisioning_hex(const char *hex, char *out, size_t size) {
    if (strlen(hex) != size * 2)
        return ESP_ERR_INVALID_ARG;

    for (size_t i = 0; i < size; ++i) {
        int high = hex_digit(hex[2 * i]);
        int low = hex_digit(hex[2 * i + 1]);
        if (high < 0 || low < 0)
            return ESP_ERR_INVALID_ARG;
        out[i] = (char)((high << 4) | low);
    }
    return ESP_OK;
}

static esp_err_t load_provisioning_credentials(void) {
    esp_err_t err = decode_provisioning_hex(CONFIG_MAILBOX_PROV_SALT_HEX, sec2_salt, sizeof(sec2_salt));
    if (err == ESP_OK)
        err = decode_provisioning_hex(CONFIG_MAILBOX_PROV_VERIFIER_HEX, sec2_verifier, sizeof(sec2_verifier));
    if (err != ESP_OK) {
        memset(sec2_salt, 0, sizeof(sec2_salt));
        memset(sec2_verifier, 0, sizeof(sec2_verifier));
        ESP_LOGE(TAG, "Set provisioning salt (32 hex characters) and verifier (768 hex characters) in menuconfig > Mailbox provisioning");
    }
    return err;
}

/* Event handler for catching system events */
static void event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data) {
    if (event_base == NETWORK_PROV_EVENT) {
        switch (event_id) {
        case NETWORK_PROV_START:
            ESP_LOGI(TAG, "Provisioning started");
            break;

        case NETWORK_PROV_WIFI_CRED_RECV: {
            failed_connection_attempts = 0;
            xEventGroupClearBits(wifi_event_group, WIFI_SAVED_CONNECTION_EVENT);
            xEventGroupSetBits(wifi_event_group, WIFI_RECONNECT_EVENT);
            mailbox_wifi_auth_received();
            wifi_sta_config_t *wifi_sta_cfg = (wifi_sta_config_t *)event_data;
            ESP_LOGI(TAG, "Received Wi-Fi credentials for SSID: %.*s", (int)sizeof(wifi_sta_cfg->ssid),
                     (const char *)wifi_sta_cfg->ssid);
            break;
        }

        case NETWORK_PROV_WIFI_CRED_FAIL: {
            network_prov_wifi_sta_fail_reason_t *reason = (network_prov_wifi_sta_fail_reason_t *)event_data;
            ESP_LOGE(TAG,
                     "Provisioning failed!\n\tReason : %s"
                     "\n\tPlease reset to factory and retry provisioning",
                     (*reason == NETWORK_PROV_WIFI_STA_AUTH_ERROR) ? "Wi-Fi station authentication failed"
                                                                   : "Wi-Fi access-point not found");

            network_prov_mgr_reset_wifi_sm_state_on_failure();
            break;
        }

        case NETWORK_PROV_WIFI_CRED_SUCCESS: {
            esp_err_t save_err = mailbox_wifi_auth_commit();
            if (save_err != ESP_OK)
                ESP_LOGE(TAG, "Couldn't save Wi-Fi authentication: %s", esp_err_to_name(save_err));
        }
            ESP_LOGI(TAG, "Provisioning successful");
            break;

        case NETWORK_PROV_END:
            /* De-initialize manager once provisioning is finished */
            esp_err_t err = network_prov_mgr_deinit();
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "Failed to de-initialize provisioning manager: %s", esp_err_to_name(err));
            }
            break;

        default:
            break;
        }

    } else if (event_base == WIFI_EVENT) {
        switch (event_id) {
        case WIFI_EVENT_STA_START:
            if (xEventGroupGetBits(wifi_event_group) & WIFI_RECONNECT_EVENT)
                esp_wifi_connect();
            break;

        case WIFI_EVENT_STA_DISCONNECTED: {
            EventBits_t previous_bits = xEventGroupClearBits(wifi_event_group, WIFI_CONNECTED_EVENT);

            /* Ignore intentional disconnects while BLE setup changes credentials
             * or starts its service. The manager handles new credential trials. */
            if (mailbox_wifi_auth_preparing() || !(xEventGroupGetBits(wifi_event_group) & WIFI_RECONNECT_EVENT))
                break;

            /* Losing an established connection starts the retry sequence; only
             * subsequent failed connection attempts count toward the limit. */
            if ((previous_bits & WIFI_SAVED_CONNECTION_EVENT) && !(previous_bits & WIFI_CONNECTED_EVENT)) {
                ++failed_connection_attempts;
                ESP_LOGW(TAG, "Saved Wi-Fi connection failed (%u/%u)", failed_connection_attempts, MAX_RETRIES);
                if (failed_connection_attempts >= MAX_RETRIES) {
                    ESP_LOGW(TAG, "Returning to Bluetooth setup after five failed Wi-Fi attempts");
                    bluetooth_fallback_requested = BLUETOOTH_FALLBACK_MAGIC;
                    esp_restart();
                }
            }
            ESP_LOGI(TAG, "Disconnected. Connecting to the AP again...");
            esp_wifi_connect();
            break;
        }

        default:
            break;
        }

    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {

        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Connected with IP Address:" IPSTR, IP2STR(&event->ip_info.ip));
        failed_connection_attempts = 0;
        bluetooth_fallback_requested = 0;
        xEventGroupSetBits(wifi_event_group, WIFI_RECONNECT_EVENT | WIFI_SAVED_CONNECTION_EVENT);
        /* Signal main application to continue execution */
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_EVENT);

    } else if (event_base == PROTOCOMM_TRANSPORT_BLE_EVENT) {
        switch (event_id) {
        case PROTOCOMM_TRANSPORT_BLE_CONNECTED:
            ESP_LOGI(TAG, "BLE transport: Connected!");
            break;

        case PROTOCOMM_TRANSPORT_BLE_DISCONNECTED:
            ESP_LOGI(TAG, "BLE transport: Disconnected!");
            break;

        default:
            break;
        }

    } else if (event_base == PROTOCOMM_SECURITY_SESSION_EVENT) {
        switch (event_id) {
        case PROTOCOMM_SECURITY_SESSION_SETUP_OK:
            ESP_LOGI(TAG, "Secured session established!");
            break;

        case PROTOCOMM_SECURITY_SESSION_INVALID_SECURITY_PARAMS:
            ESP_LOGE(TAG, "Received invalid security parameters for establishing secure session!");
            break;

        case PROTOCOMM_SECURITY_SESSION_CREDENTIALS_MISMATCH:
            ESP_LOGE(TAG, "Received incorrect username and/or PoP for establishing secure session!");
            break;

        default:
            break;
        }
    }
}

static esp_err_t device_info_response(uint8_t **outbuf, ssize_t *outlen);

/* Single custom BLE endpoint, retaining its original name and GATT layout.
 * Requests: 32 lowercase hexadecimal nonce bytes (identity/proof),
 * "device-info" (Wi-Fi MAC), or "wifi-auth:" plus authentication settings.
 * These command prefixes cannot be mistaken for a hexadecimal nonce.
 * The phone MUST use ESP-IDF protocomm Security 2, not a raw GATT write.
 */
static esp_err_t device_claim_handler(uint32_t session_id, const uint8_t *inbuf, ssize_t inlen, uint8_t **outbuf,
                                      ssize_t *outlen, void *priv_data) {
    (void)priv_data;
    if (!inbuf || inlen <= 0 || !outbuf || !outlen)
        return ESP_ERR_INVALID_ARG;
    *outbuf = NULL;
    *outlen = 0;
    static const char auth_request[] = "wifi-auth:";
    if (inlen >= sizeof(auth_request) - 1 && memcmp(inbuf, auth_request, sizeof(auth_request) - 1) == 0) {
        esp_err_t err = mailbox_wifi_auth_prepare(inbuf + sizeof(auth_request) - 1, inlen - (sizeof(auth_request) - 1));
        const char *reply = err == ESP_OK ? "wifi-auth-ok" : "wifi-auth-error";
        *outbuf = (uint8_t *)strdup(reply);
        if (!*outbuf)
            return ESP_ERR_NO_MEM;
        *outlen = strlen(reply);
        ESP_LOGI(TAG, "Wi-Fi authentication settings: %s", esp_err_to_name(err));
        return ESP_OK;
    }

    static const char info_request[] = "device-info";
    if (inlen == sizeof(info_request) - 1 && memcmp(inbuf, info_request, sizeof(info_request) - 1) == 0) {
        return device_info_response(outbuf, outlen);
    }

    ESP_LOGI(TAG, "device-claim invoked: session=%lu, input_bytes=%d", (unsigned long)session_id, (int)inlen);
    if (inlen != 32) {
        ESP_LOGE(TAG, "device-claim rejected: unknown command or invalid nonce length");
        return ESP_ERR_INVALID_ARG;
    }

    char nonce[33];
    memcpy(nonce, inbuf, 32);
    nonce[32] = '\0';
    for (int i = 0; i < 32; i++) {
        if (!((nonce[i] >= '0' && nonce[i] <= '9') || (nonce[i] >= 'a' && nonce[i] <= 'f'))) {
            ESP_LOGE(TAG, "device-claim rejected: nonce is not lowercase hexadecimal");
            return ESP_ERR_INVALID_ARG;
        }
    }

    char *response = malloc(320);
    if (!response) {
        ESP_LOGE(TAG, "device-claim: response allocation failed");
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = cloud_make_claim(nonce, response, 320);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "device-claim: identity/proof generation failed: %s", esp_err_to_name(err));
        free(response);
        return err;
    }

    *outlen = strlen(response);
    *outbuf = (uint8_t *)response;
    ESP_LOGI(TAG, "device-claim response ready: %d bytes (contents redacted)", (int)*outlen);
    return ESP_OK;
}

static void get_device_service_name(char *service_name, size_t max) {
    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, mac));

    snprintf(service_name, max, "MB-%02X%02X", mac[4], mac[5]);
}

/* Device details are read through the authenticated provisioning session. */
static esp_err_t device_info_response(uint8_t **outbuf, ssize_t *outlen) {
    if (!outbuf || !outlen)
        return ESP_ERR_INVALID_ARG;
    uint8_t mac[6];
    esp_err_t err = esp_wifi_get_mac(WIFI_IF_STA, mac);
    if (err != ESP_OK)
        return err;
    char *response = malloc(112);
    if (!response)
        return ESP_ERR_NO_MEM;
    int length =
        snprintf(response, 112, "{\"mailboxId\":\"MB-%02X%02X\",\"macAddress\":\"%02X:%02X:%02X:%02X:%02X:%02X\"}",
                 mac[4], mac[5], mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    if (length < 0 || length >= 112) {
        free(response);
        return ESP_FAIL;
    }
    *outbuf = (uint8_t *)response;
    *outlen = length;
    ESP_LOGI(TAG, "MAC address details returned over authenticated Bluetooth");
    return ESP_OK;
}

esp_err_t provisioning_init(void) {
    if (esp_reset_reason() != ESP_RST_SW)
        bluetooth_fallback_requested = 0;
    /* Initialize NVS partition */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* NVS partition was truncated
         * and needs to be erased */
        ESP_ERROR_CHECK(nvs_flash_erase());

        /* Retry nvs_flash_init */
        // ESP_ERROR_CHECK(nvs_flash_init());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Initialize TCP/IP */
    ESP_ERROR_CHECK(esp_netif_init());

    /* Initialize the event loop */
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_event_group = xEventGroupCreate();
    assert(wifi_event_group != NULL);

    /* Register our event handler for Wi-Fi, IP and Provisioning related events */
    ESP_ERROR_CHECK(esp_event_handler_register(NETWORK_PROV_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(PROTOCOMM_TRANSPORT_BLE_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(
        esp_event_handler_register(PROTOCOMM_SECURITY_SESSION_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));

    /* Initialize Wi-Fi including netif with default config */
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(mailbox_wifi_auth_restore());

    /* Configuration for the provisioning manager */
    network_prov_mgr_config_t config = {.network_prov_wifi_conn_cfg = {.wifi_conn_attempts = MAX_RETRIES},
                                        .scheme = network_prov_scheme_ble,
                                        .scheme_event_handler = NETWORK_PROV_SCHEME_BLE_EVENT_HANDLER_FREE_BTDM};

    ESP_LOGI(TAG, "Claim firmware build: %s %s", __DATE__, __TIME__);
    /* Initialize claim identity BEFORE advertising the endpoint. */
    esp_err_t identity_err = cloud_init();
    if (identity_err != ESP_OK) {
        ESP_LOGE(TAG, "Claim identity initialization failed: %s", esp_err_to_name(identity_err));
        return identity_err;
    }

    /* Initialize provisioning manager with the
     * configuration parameters set above */
    ESP_ERROR_CHECK(network_prov_mgr_init(config));

    bool provisioned = false;
    // #ifdef CONFIG_EXAMPLE_RESET_PROVISIONED
    //     network_prov_mgr_reset_wifi_provisioning();
    // #else
    //     /* Let's find out if the device is provisioned */
    ESP_ERROR_CHECK(network_prov_mgr_is_wifi_provisioned(&provisioned));
    if (bluetooth_fallback_requested == BLUETOOTH_FALLBACK_MAGIC) {
        ESP_LOGW(TAG, "Saved Wi-Fi retry limit reached; waiting for Bluetooth setup");
        provisioned = false;
    }

    // #endif
    /* Save existing credentials before starting the BLE service; a forced
     * provisioning session can otherwise change the manager's Wi-Fi state. */
    wifi_config_t saved_wifi = {0};
    if (provisioned && CONFIG_MAILBOX_BLE_RECOVERY_ALWAYS) {
        ESP_ERROR_CHECK(esp_wifi_get_config(WIFI_IF_STA, &saved_wifi));
    }

    /* BLE is needed for first setup and authorized ownership recovery.
     * Routine additional-phone pairing happens only through the Worker. */
    if (!provisioned || CONFIG_MAILBOX_BLE_RECOVERY_ALWAYS) {
        if (provisioned) {
            ESP_LOGI(TAG, "Saved Wi-Fi found; starting BLE ownership recovery");
        } else {
            ESP_LOGI(TAG, "No saved Wi-Fi found; starting first-time provisioning");
        }

        /* What is the Device Service Name that we want
         * This translates to :
         *     - Wi-Fi SSID when scheme is network_prov_scheme_softap
         *     - device name when scheme is network_prov_scheme_ble
         */
        char service_name[12];
        get_device_service_name(service_name, sizeof(service_name));

        network_prov_security_t security = NETWORK_PROV_SECURITY_2;
        /* The username must be the same one, which has been used in the generation of salt and verifier */

        /* This is the structure for passing security parameters
         * for the protocomm security 2.
         * If dynamically allocated, sec2_params pointer and its content
         * must be valid till NETWORK_PROV_END event is triggered.
         */
        static network_prov_security2_params_t sec2_params = {0};

        ESP_ERROR_CHECK(load_provisioning_credentials());
        sec2_params.salt = sec2_salt;
        sec2_params.salt_len = sizeof(sec2_salt);
        sec2_params.verifier = sec2_verifier;
        sec2_params.verifier_len = sizeof(sec2_verifier);

        network_prov_security2_params_t *sec_params = &sec2_params;
        /* What is the service key (could be NULL)
         * This translates to :
         *     - Wi-Fi password when scheme is network_prov_scheme_softap
         *          (Minimum expected length: 8, maximum 64 for WPA2-PSK)
         *     - simply ignored when scheme is network_prov_scheme_ble
         */
        const char *service_key = NULL;

        /* This step is only useful when scheme is network_prov_scheme_ble. This will
         * set a custom 128 bit UUID which will be included in the BLE advertisement
         * and will correspond to the primary GATT service that provides provisioning
         * endpoints as GATT characteristics. Each GATT characteristic will be
         * formed using the primary service UUID as base, with different auto assigned
         * 12th and 13th bytes (assume counting starts from 0th byte). The client side
         * applications must identify the endpoints by reading the User Characteristic
         * Description descriptor (0x2901) for each characteristic, which contains the
         * endpoint name of the characteristic */
        static uint8_t custom_service_uuid[] = {
            /* LSB <---------------------------------------
             * ---------------------------------------> MSB */
            0xb4, 0xdf, 0x5a, 0x1c, 0x3f, 0x6b, 0xf4, 0xbf, 0xea, 0x4a, 0x82, 0x03, 0x04, 0x90, 0x1a, 0x02,
        };

        /* If your build fails with linker errors at this point, then you may have
         * forgotten to enable the BT stack or BTDM BLE settings in the SDK (e.g. see
         * the sdkconfig.defaults in the example project) */
        network_prov_scheme_ble_set_service_uuid(custom_service_uuid);

        /* Do not stop and de-init provisioning even after success,
         * so that we can restart it later. */
        // #ifdef CONFIG_EXAMPLE_REPROVISIONING
        //         network_prov_mgr_disable_auto_stop(1000);
        // #endif
        /* Custom BLE endpoint must be created BEFORE provisioning starts. */
        /* After first provisioning this can shut down as usual. On later
         * boots keep BLE alive for proximity-based recovery; no Wi-Fi
         * credentials are cleared. */
        if (provisioned) {
            ESP_ERROR_CHECK(network_prov_mgr_disable_auto_stop(1000));
        }
        ESP_LOGI(TAG, "Creating BLE endpoint device-claim before service start");
        ESP_ERROR_CHECK(network_prov_mgr_endpoint_create("device-claim"));
        ESP_LOGI(TAG, "BLE endpoint device-claim created; advertising as %s", service_name);

        /* Start provisioning service */
        ESP_ERROR_CHECK(
            network_prov_mgr_start_provisioning(security, (const void *)sec_params, service_name, service_key));

        /* Handler must be registered AFTER provisioning starts. */
        ESP_ERROR_CHECK(network_prov_mgr_endpoint_register("device-claim", device_claim_handler, NULL));
        ESP_LOGI(TAG, "device-claim commands enabled: identity proof, device-info, wifi-auth (build %s %s)", __DATE__,
                 __TIME__);
        uint8_t wifi_mac[6];
        ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, wifi_mac));
        ESP_LOGI(TAG, "Wi-Fi MAC address: %02X:%02X:%02X:%02X:%02X:%02X", wifi_mac[0], wifi_mac[1], wifi_mac[2],
                 wifi_mac[3], wifi_mac[4], wifi_mac[5]);
        if (provisioned) {
            /* The provisioning manager already started Wi-Fi and cleared the
             * active credentials. Restore them before initiating the connection. */
            ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &saved_wifi));
            xEventGroupSetBits(wifi_event_group, WIFI_RECONNECT_EVENT | WIFI_SAVED_CONNECTION_EVENT);
            ESP_ERROR_CHECK(esp_wifi_connect());
        }

        /* Uncomment the following to wait for the provisioning to finish and then release
         * the resources of the manager. Since in this case de-initialization is triggered
         * by the default event loop handler, we don't need to call the following */
        // network_prov_mgr_wait();
        // network_prov_mgr_deinit();
    } else {
        ESP_LOGW(TAG, "Saved Wi-Fi present: BLE recovery disabled in menuconfig");
        ESP_ERROR_CHECK(network_prov_mgr_deinit());
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        xEventGroupSetBits(wifi_event_group, WIFI_RECONNECT_EVENT | WIFI_SAVED_CONNECTION_EVENT);
        ESP_ERROR_CHECK(esp_wifi_start());
    }

    /* Wait for Wi-Fi connection */
    // xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_EVENT, true, true, portMAX_DELAY);
    return ESP_OK;
}

bool provisioning_is_connected(void) { return (xEventGroupGetBits(wifi_event_group) & WIFI_CONNECTED_EVENT) != 0; }
