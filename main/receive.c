// ESP-IDF / FreeRTOS version of the E32 LoRa image receiver.
// Packet layout, CRCs, HELLO/SYN/bitmap ACK/verdict protocol are unchanged.

#include "receive.h"

#include "esp_check.h"
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define LORA_UART UART_NUM_1
#define LORA_RX_PIN GPIO_NUM_18
#define LORA_TX_PIN GPIO_NUM_17
#define AUX_PIN GPIO_NUM_6
#define M0_PIN GPIO_NUM_4
#define M1_PIN GPIO_NUM_5
#define RX_LED_PIN GPIO_NUM_21
#define RX_LED_HALF_PERIOD_US 50000
#define RX_LED_IDLE_US 500000
#define LORA_BAUD 9600

#define SYNC_BYTE 0xAA
#define FLAG_SYN 0x01
#define FLAG_ACK 0x02
#define FLAG_END 0x04
#define FLAG_REQ 0x08
#define FLAG_RST 0x10
#define FLAG_HELLO 0x20
#define FLAG_TEXT 0x40
#define MAX_PAYLOAD 48
#define HEADER_LEN 6
#define MAX_PACKET (HEADER_LEN + MAX_PAYLOAD + 2)
#define TEXT_MAX_BYTES 480
#define WINDOW_SIZE 32
#define SYN_PAYLOAD_LEN 10
#define VERDICT_OK 0
#define VERDICT_BAD_CRC 1

// Match the current Worker's 128 KiB image ceiling; adjust if needed.
#define MAX_IMAGE_SIZE (128u * 1024u)
#define RX_TASK_STACK 6144
#define RX_TASK_PRIORITY 5
#define RX_BUFFER_SIZE 2048

static const char *TAG = "lora_rx";
static receive_image_callback_t s_on_image;
static receive_text_callback_t s_on_text;
static TaskHandle_t s_task;
static esp_timer_handle_t s_activity_timer;
static portMUX_TYPE s_activity_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_last_packet_us;
static bool s_activity_led_on;

// The timer keeps blinking even while the receive task waits for radio ACK TX.
// Protect the 64-bit timestamp because ESP32-S3 reads/writes it in two halves.
static void note_packet_activity(void) {
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_activity_lock);
    s_last_packet_us = now;
    taskEXIT_CRITICAL(&s_activity_lock);
}

static void update_activity_led(void *arg) {
    (void)arg;
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_activity_lock);
    int64_t last_packet = s_last_packet_us;
    taskEXIT_CRITICAL(&s_activity_lock);
    bool receiving = last_packet > 0 && now - last_packet < RX_LED_IDLE_US;
    s_activity_led_on = receiving && !s_activity_led_on;
    gpio_set_level(RX_LED_PIN, s_activity_led_on);
}

typedef struct {
        uint8_t flags, id;
        uint16_t seq;
        uint8_t len;
        uint8_t payload[MAX_PAYLOAD];
} Frame;

typedef struct {
        uint8_t bytes[MAX_PACKET];
        uint8_t count;
} Parser;

typedef struct {
        Parser parser;
        bool paired, active, reported;
        uint8_t *image;
        uint8_t *received;
        uint32_t image_size;
        uint16_t total_packets;
        uint32_t expected_crc;
        uint8_t image_id, verdict;
        char text[TEXT_MAX_BYTES + 1];
        uint16_t text_length, text_next_seq, text_last_done_seq;
        bool text_active, text_done;
        int64_t start_us;
} Receiver;

static uint16_t crc16(const uint8_t *data, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; ++j)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static uint32_t crc32(const uint8_t *data, size_t n) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; ++i) {
        crc ^= data[i];
        for (int j = 0; j < 8; ++j)
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
    }
    return ~crc;
}

static uint32_t get_u32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static void put_u32(uint8_t *p, uint32_t n) {
    p[0] = n >> 24;
    p[1] = n >> 16;
    p[2] = n >> 8;
    p[3] = n;
}

static size_t build_frame(uint8_t *out, uint8_t flags, uint8_t id, uint16_t seq, const uint8_t *payload, uint8_t len) {
    out[0] = SYNC_BYTE;
    out[1] = flags;
    out[2] = id;
    out[3] = seq >> 8;
    out[4] = seq;
    out[5] = len;

    if (len)
        memcpy(out + HEADER_LEN, payload, len);

    uint16_t crc = crc16(out + 1, 5 + len);
    out[HEADER_LEN + len] = crc >> 8;
    out[HEADER_LEN + len + 1] = crc;

    return HEADER_LEN + len + 2;
}

static bool feed_byte(Parser *p, uint8_t b, Frame *f) {
    if (!p->count && b != SYNC_BYTE)
        return false;

    p->bytes[p->count++] = b;
    if (p->count < HEADER_LEN)
        return false;

    uint8_t len = p->bytes[5];
    if (len > MAX_PAYLOAD) {
        p->count = 0;
        return false;
    }

    uint8_t total = HEADER_LEN + len + 2;
    if (p->count < total)
        return false;

    p->count = 0;
    uint16_t got = ((uint16_t)p->bytes[total - 2] << 8) | p->bytes[total - 1];
    if (got != crc16(p->bytes + 1, total - 3))
        return false;

    f->flags = p->bytes[1];
    f->id = p->bytes[2];
    f->seq = ((uint16_t)p->bytes[3] << 8) | p->bytes[4];
    f->len = len;

    if (len)
        memcpy(f->payload, p->bytes + HEADER_LEN, len);

    return true;
}

static void wait_for_aux(void) {
    int64_t deadline = esp_timer_get_time() + 2000000;

    while (gpio_get_level(AUX_PIN) == 0 && esp_timer_get_time() < deadline)
        vTaskDelay(pdMS_TO_TICKS(1) ? pdMS_TO_TICKS(1) : 1);

    vTaskDelay(pdMS_TO_TICKS(3) ? pdMS_TO_TICKS(3) : 1);
}

// Read-only startup diagnostic: the sender saves these six parameter bytes.
static const uint8_t EXPECTED_RADIO_PARAMS[] = {0xC0, 0x00, 0x00, 0x1C, 0x3C, 0x44};

static esp_err_t check_radio_settings(void) {
    const uint8_t command[] = {0xC1, 0xC1, 0xC1};
    uint8_t params[sizeof(EXPECTED_RADIO_PARAMS)] = {0};

    ESP_LOGI(TAG, "Checking E32: RX=%d TX=%d AUX=%d M0=%d M1=%d; config UART 9600 8N1", LORA_RX_PIN, LORA_TX_PIN,
             AUX_PIN, M0_PIN, M1_PIN);
    ESP_RETURN_ON_ERROR(gpio_set_level(M0_PIN, 1), TAG, "M0 config mode");
    ESP_RETURN_ON_ERROR(gpio_set_level(M1_PIN, 1), TAG, "M1 config mode");

    vTaskDelay(pdMS_TO_TICKS(100));

    wait_for_aux();
    ESP_LOGI(TAG, "E32 config-mode AUX=%d", gpio_get_level(AUX_PIN));
    if (!gpio_get_level(AUX_PIN))
        ESP_LOGW(TAG, "AUX stayed LOW for 2 seconds; attempting parameter read anyway for diagnosis");

    ESP_RETURN_ON_ERROR(uart_flush_input(LORA_UART), TAG, "flush before parameter read");
    if (uart_write_bytes(LORA_UART, command, sizeof(command)) != sizeof(command))
        return ESP_FAIL;
    ESP_RETURN_ON_ERROR(uart_wait_tx_done(LORA_UART, pdMS_TO_TICKS(1500)), TAG, "parameter read TX");

    size_t received = 0;
    int64_t deadline = esp_timer_get_time() + 1500000;
    while (received < sizeof(params) && esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(LORA_UART, params + received, sizeof(params) - received, pdMS_TO_TICKS(20));
        if (n < 0)
            return ESP_FAIL;
        received += n;
    }

    if (received)
        ESP_LOG_BUFFER_HEX_LEVEL(TAG, params, received, ESP_LOG_INFO);
    if (received != sizeof(params)) {
        ESP_LOGE(TAG, "E32 parameter read: expected 6 bytes, got %u; check radio power, UART and mode connections",
                 (unsigned)received);
        return ESP_ERR_TIMEOUT;
    }
    if (params[0] != 0xC0) {
        ESP_LOGE(TAG, "E32 parameter reply has invalid header 0x%02X", params[0]);
        return ESP_ERR_INVALID_RESPONSE;
    }

    ESP_LOGI(TAG, "E32 saved settings: %02X %02X %02X %02X %02X %02X", params[0], params[1], params[2], params[3],
             params[4], params[5]);
    ESP_LOGI(TAG, "E32 address=0x%02X%02X SPED=0x%02X channel=%u mode=%s FEC=%s", params[1], params[2], params[3],
             params[4], (params[5] & 0x80) ? "fixed" : "transparent", (params[5] & 0x04) ? "on" : "off");

    if (memcmp(params, EXPECTED_RADIO_PARAMS, sizeof(params)) != 0) {
        ESP_LOGE(TAG, "E32 SETTINGS MISMATCH: sender expects C0 00 00 1C 3C 44; saved settings left unchanged");
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(TAG, "E32 settings match sender: C0 00 00 1C 3C 44");
    return ESP_OK;
}

static bool send_frame(uint8_t flags, uint8_t id, uint16_t seq, const uint8_t *payload, uint8_t len) {
    uint8_t bytes[MAX_PACKET];
    size_t n = build_frame(bytes, flags, id, seq, payload, len);
    wait_for_aux();

    if (uart_write_bytes(LORA_UART, bytes, n) != (int)n) {
        ESP_LOGW(TAG, "Radio TX write failed: flags=0x%02X image=%u seq=%u", flags, id, seq);
        return false;
    }
    if (uart_wait_tx_done(LORA_UART, pdMS_TO_TICKS(2000)) != ESP_OK) {
        ESP_LOGW(TAG, "Radio TX completion failed: flags=0x%02X image=%u seq=%u", flags, id, seq);
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS(5) ? pdMS_TO_TICKS(5) : 1);
    wait_for_aux();

    if (flags == FLAG_ACK && len == 4) {
        ESP_LOGI(TAG, "ACK sent: image=%u window_start=%u bitmap=0x%08" PRIX32, id, seq, get_u32(payload));
    } else if (flags & FLAG_ACK) {
        ESP_LOGI(TAG, "ACK sent: flags=0x%02X image=%u seq=%u", flags, id, seq);
    }

    return true;
}

static void reset_transfer(Receiver *r) {
    free(r->image);
    free(r->received);
    r->image = NULL;
    r->received = NULL;
    r->active = false;
    r->reported = false;
    r->image_size = 0;
    r->total_packets = 0;
}

static bool start_transfer(Receiver *r, const Frame *f) {
    reset_transfer(r);
    uint32_t size = get_u32(f->payload);
    uint16_t count = ((uint16_t)f->payload[4] << 8) | f->payload[5];
    // The sender always uses 48 bytes, except for the final packet.
    if (!size || size > MAX_IMAGE_SIZE || !count || (uint32_t)(count - 1) * MAX_PAYLOAD >= size ||
        (uint32_t)count * MAX_PAYLOAD < size) {
        const uint8_t reason = 2; // invalid SYN metadata
        send_frame(FLAG_RST, f->id, 0, &reason, 1);
        ESP_LOGW(TAG, "Rejected image metadata: size=%" PRIu32 " packets=%u", size, count);
        return false;
    }

    r->image = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!r->image)
        r->image = malloc(size);

    r->received = calloc(count, 1);
    if (!r->image || !r->received) {
        reset_transfer(r);
        const uint8_t reason = 1; // out of memory
        send_frame(FLAG_RST, f->id, 0, &reason, 1);
        ESP_LOGE(TAG, "Image allocation failed");
        return false;
    }

    r->image_size = size;
    r->total_packets = count;
    r->expected_crc = get_u32(f->payload + 6);
    r->image_id = f->id;
    r->start_us = esp_timer_get_time();
    r->active = true;

    ESP_LOGI(TAG, "Incoming image %u: %" PRIu32 " bytes, %u packets", f->id, size, count);
    return true;
}

static bool all_received(const Receiver *r) {
    for (uint16_t i = 0; i < r->total_packets; ++i)
        if (!r->received[i])
            return false;
    return true;
}

static void send_window_ack(Receiver *r, uint16_t window_start) {
    uint32_t bitmap = 0;
    for (int i = 0; i < WINDOW_SIZE; ++i) {
        uint32_t n = (uint32_t)window_start + i;
        if (n >= r->total_packets || r->received[n])
            bitmap |= 1u << i;
    }
    uint8_t payload[4];
    put_u32(payload, bitmap);
    send_frame(FLAG_ACK, r->image_id, window_start, payload, sizeof(payload));
}

static void finish_image(Receiver *r) {
    bool first = !r->reported;
    if (first) {
        uint32_t actual = crc32(r->image, r->image_size);
        r->verdict = actual == r->expected_crc ? VERDICT_OK : VERDICT_BAD_CRC;
        r->reported = true;
        if (r->verdict == VERDICT_OK)
            ESP_LOGI(TAG, "IMAGE RECEIVED OK: %" PRIu32 " bytes, CRC32 %08" PRIX32 " (%.1f s)", r->image_size, actual,
                     (esp_timer_get_time() - r->start_us) / 1000000.0);
        else
            ESP_LOGE(TAG, "IMAGE CORRUPT: CRC32 %08" PRIX32 ", expected %08" PRIX32, actual, r->expected_crc);
    }

    // Repeat verdict when REQ is retransmitted; only deliver image to app once.
    bool verdict_sent = send_frame(FLAG_ACK | FLAG_END, r->image_id, 0, &r->verdict, 1);
    if (!verdict_sent)
        ESP_LOGW(TAG, "Image %u final radio verdict send failed; waiting for sender retry before app handoff",
                 r->image_id);

    if (verdict_sent && r->verdict == VERDICT_OK && r->image) {
        uint8_t *image = r->image;
        r->image = NULL; // application callback owns allocation from here on

        if (s_on_image) {
            ESP_LOGI(TAG, "Handing image %u (%" PRIu32 " bytes) to cloud upload", r->image_id, r->image_size);
            s_on_image(image, r->image_size, r->image_id);

        } else {
            ESP_LOGW(TAG, "No image callback registered; discarding image %u", r->image_id);
            free(image);
        }
    }
}

// Text uses id=0, no SYN, and stop-and-wait ACKs independent of image state.
static void handle_text_frame(Receiver *r, const Frame *f) {
    if (!r->paired || f->id != 0 || f->len == 0)
        return;
    const bool last = f->flags == (FLAG_TEXT | FLAG_END);

    if (f->seq == 0 && !r->text_active) {
        r->text_active = true;
        r->text_done = false;
        r->text_length = 0;
        r->text_next_seq = 0;
    }

    // Retry of a completed multi-chunk message: ACK without delivering again.
    // seq=0 always starts a new message, as in the example's wire protocol.
    if (!r->text_active && r->text_done && last && f->seq == r->text_last_done_seq && f->seq != 0) {
        send_frame(FLAG_TEXT | FLAG_ACK, 0, f->seq, NULL, 0);
        return;
    }
    if (!r->text_active)
        return;
    if (f->seq == r->text_next_seq && (uint32_t)r->text_length + f->len <= TEXT_MAX_BYTES) {
        memcpy(r->text + r->text_length, f->payload, f->len);
        r->text_length += f->len;
        r->text_next_seq++;
        r->text[r->text_length] = '\0';
        if (last) {
            r->text_last_done_seq = f->seq;
            r->text_done = true;
            r->text_active = false;
            // ACK before logging or application work, to avoid sender timeouts.
            send_frame(FLAG_TEXT | FLAG_ACK, 0, f->seq, NULL, 0);
            ESP_LOGI(TAG, "TEXT RECEIVED: %s", r->text);
            if (s_on_text)
                s_on_text(r->text);
            return;
        }

    } else if (f->seq != (uint16_t)(r->text_next_seq - 1u)) {
        ESP_LOGW(TAG, "TEXT seq mismatch/overflow: got=%u wanted=%u len=%u", f->seq, r->text_next_seq, r->text_length);
        return;
    }

    // A duplicate of the preceding chunk is ACKed without appending it again.
    send_frame(FLAG_TEXT | FLAG_ACK, 0, f->seq, NULL, 0);
}

void receive_set_text_callback(receive_text_callback_t callback) { s_on_text = callback; }

static void handle_frame(Receiver *r, const Frame *f) {
    if (f->flags == FLAG_HELLO) {
        send_frame(FLAG_HELLO | FLAG_ACK, 0, 0, NULL, 0);
        if (!r->paired) {
            r->paired = true;
            ESP_LOGI(TAG, "Paired with sender");
        }
        return;
    }
    if (f->flags & FLAG_TEXT) {
        if (f->flags == FLAG_TEXT || f->flags == (FLAG_TEXT | FLAG_END))
            handle_text_frame(r, f);
        return;
    }
    if (f->flags == FLAG_SYN && f->len == SYN_PAYLOAD_LEN) {
        // Temporary workaround: sender reboots can reuse a completed image ID.
        // A SYN after completion starts fresh; in-flight SYN retries keep progress.
        if (!r->active || r->reported || r->image_id != f->id) {
            if (!start_transfer(r, f))
                return;
        }
        send_frame(FLAG_SYN | FLAG_ACK, r->image_id, 0, f->payload, f->len);
        return;
    }
    if (!r->active || f->id != r->image_id || (f->flags & (FLAG_SYN | FLAG_ACK | FLAG_RST | FLAG_HELLO)))
        return;

    if (!r->reported && f->seq < r->total_packets) {
        uint32_t offset = (uint32_t)f->seq * MAX_PAYLOAD;
        uint32_t expected_len = r->image_size - offset;
        if (expected_len > MAX_PAYLOAD)
            expected_len = MAX_PAYLOAD;
        if (f->len == expected_len) {
            memcpy(r->image + offset, f->payload, f->len);
            r->received[f->seq] = 1;
        }
    }

    if (f->flags & FLAG_REQ) {
        uint16_t window_start = (f->seq / WINDOW_SIZE) * WINDOW_SIZE;
        send_window_ack(r, window_start);
        if (all_received(r))
            finish_image(r);
    }
}

static void receiver_task(void *arg) {
    (void)arg;
    Receiver r = {0};
    Frame frame;
    uint8_t bytes[128];
    ESP_LOGI(TAG, "Receiver ready (E32 UART %d baud)", LORA_BAUD);

    while (true) {
        // Blocks this FreeRTOS task, not the rest of the gateway.
        int n = uart_read_bytes(LORA_UART, bytes, sizeof(bytes), pdMS_TO_TICKS(100));
        for (int i = 0; i < n; ++i) {
            if (feed_byte(&r.parser, bytes[i], &frame)) {
                note_packet_activity();
                handle_frame(&r, &frame);
            }
        }
    }
}

esp_err_t receive_start(receive_image_callback_t on_image) {
    if (s_task)
        return ESP_ERR_INVALID_STATE;
    s_on_image = on_image;

    gpio_config_t aux = {
        .pin_bit_mask = 1ULL << AUX_PIN,
        .mode = GPIO_MODE_INPUT,
    };

    gpio_config_t mode = {
        .pin_bit_mask = (1ULL << M0_PIN) | (1ULL << M1_PIN) | (1ULL << RX_LED_PIN),
        .mode = GPIO_MODE_OUTPUT,
    };

    ESP_RETURN_ON_ERROR(gpio_config(&aux), TAG, "AUX GPIO");
    ESP_RETURN_ON_ERROR(gpio_config(&mode), TAG, "mode GPIO");
    ESP_RETURN_ON_ERROR(gpio_set_level(RX_LED_PIN, 0), TAG, "receive LED off");
    // Start in normal mode before the read-only configuration check.
    ESP_RETURN_ON_ERROR(gpio_set_level(M0_PIN, 0), TAG, "M0 normal mode");
    ESP_RETURN_ON_ERROR(gpio_set_level(M1_PIN, 0), TAG, "M1 normal mode");
    vTaskDelay(pdMS_TO_TICKS(100));

    uart_config_t cfg = {
        .baud_rate = LORA_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_RETURN_ON_ERROR(uart_param_config(LORA_UART, &cfg), TAG, "UART configuration");
    ESP_RETURN_ON_ERROR(uart_set_pin(LORA_UART, LORA_TX_PIN, LORA_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE), TAG,
                        "UART pins");

    ESP_RETURN_ON_ERROR(uart_driver_install(LORA_UART, RX_BUFFER_SIZE, 0, 0, NULL, 0), TAG, "UART driver");

    vTaskDelay(pdMS_TO_TICKS(500));

    esp_err_t check_err = check_radio_settings();
    // Always restore normal mode, even if AUX or the UART query failed.
    esp_err_t m0_err = gpio_set_level(M0_PIN, 0);
    esp_err_t m1_err = gpio_set_level(M1_PIN, 0);
    if (m0_err != ESP_OK || m1_err != ESP_OK) {
        uart_driver_delete(LORA_UART);
        return m0_err != ESP_OK ? m0_err : m1_err;
    }

    vTaskDelay(pdMS_TO_TICKS(100));
    wait_for_aux();
    ESP_LOGI(TAG, "E32 returned to normal mode; AUX=%d", gpio_get_level(AUX_PIN));
    if (!gpio_get_level(AUX_PIN))
        ESP_LOGW(TAG, "E32 normal-mode AUX remains LOW; radio readiness is unconfirmed");

    esp_err_t flush_err = uart_flush_input(LORA_UART);
    if (flush_err != ESP_OK) {
        uart_driver_delete(LORA_UART);
        return flush_err;
    }

    if (check_err != ESP_OK)
        ESP_LOGW(TAG,
                 "E32 configuration check failed (%s); continuing with existing settings, no radio writes performed",
                 esp_err_to_name(check_err));

    const esp_timer_create_args_t led_timer = {
        .callback = update_activity_led,
        .name = "lora_rx_led",
        .skip_unhandled_events = true,
    };

    esp_err_t led_err = esp_timer_create(&led_timer, &s_activity_timer);
    if (led_err != ESP_OK) {
        uart_driver_delete(LORA_UART);
        return led_err;
    }

    led_err = esp_timer_start_periodic(s_activity_timer, RX_LED_HALF_PERIOD_US);
    if (led_err != ESP_OK) {
        esp_timer_delete(s_activity_timer);
        s_activity_timer = NULL;
        uart_driver_delete(LORA_UART);
        return led_err;
    }

    if (xTaskCreate(receiver_task, "lora_receive", RX_TASK_STACK, NULL, RX_TASK_PRIORITY, &s_task) != pdPASS) {
        esp_timer_stop(s_activity_timer);
        esp_timer_delete(s_activity_timer);
        s_activity_timer = NULL;
        gpio_set_level(RX_LED_PIN, 0);
        uart_driver_delete(LORA_UART);
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}
