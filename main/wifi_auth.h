#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t mailbox_wifi_auth_restore(void);
esp_err_t mailbox_wifi_auth_prepare(const uint8_t *data, size_t length);
bool mailbox_wifi_auth_preparing(void);
void mailbox_wifi_auth_received(void);
esp_err_t mailbox_wifi_auth_commit(void);
