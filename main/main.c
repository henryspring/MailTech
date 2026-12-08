#include "cloud.h"
#include "esp_log.h"
#include "provisioning.h"
#include "receive.h"

void app_main(void) {
    ESP_ERROR_CHECK(provisioning_init());
    ESP_ERROR_CHECK(cloud_init());
    ESP_ERROR_CHECK(cloud_start());
    receive_set_text_callback(cloud_text_ready);
    ESP_ERROR_CHECK(receive_start(cloud_image_ready));
    ESP_LOGI("main", "LetterPeek BLE claim endpoint ready during first-time provisioning");
}
