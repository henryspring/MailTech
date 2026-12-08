#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

/* Initialize the persistent device credential after NVS and Wi-Fi init. */
esp_err_t cloud_init(void);
/* Start the upload task before starting the receiver. */
esp_err_t cloud_start(void);
/* Receiver callback: always takes ownership, including when the queue is full.
 * Never blocks the radio task; a full queue drops the new image with a warning. */
void cloud_image_ready(uint8_t *data, size_t length, uint8_t image_id);
/* Manually enqueue a heap copy of the embedded JPEG; never sent automatically. */
esp_err_t cloud_send_test_image(void);
/* Called only from the authenticated BLE device-claim endpoint. */
esp_err_t cloud_make_claim(const char *nonce, char *out, size_t out_size);

/* Receiver text callback: copies battery telemetry into a nonblocking upload queue. */
void cloud_text_ready(const char *text);
