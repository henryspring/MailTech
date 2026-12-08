#pragma once

#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>

// Called by the LoRa receive task after CRC verification and the radio verdict.
// Ownership of data transfers to callback. It MUST eventually call free(data).
// Keep this callback quick; queue the pointer to a separate upload task.
typedef void (*receive_image_callback_t)(uint8_t *data, size_t length, uint8_t image_id);

// Called on the LoRa receive task after a complete text message (up to 480 bytes).
// text is NUL-terminated and borrowed; copy it before returning if needed later.
// Keep this callback quick so the receiver can continue acknowledging packets.
typedef void (*receive_text_callback_t)(const char *text);

// Optional: register before receive_start(). NULL disables callback delivery;
// complete text messages are still logged and acknowledged.
void receive_set_text_callback(receive_text_callback_t callback);

// Logs/checks saved E32 settings against the sender, then starts one receiver task.
// Read-only diagnostics: mismatch/query failure is logged without aborting startup.
// Call once at startup. Normal frame AUX waits remain advisory.
esp_err_t receive_start(receive_image_callback_t on_image);
