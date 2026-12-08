# MailTech RTOS base station

ESP32-S3 home module firmware built with ESP-IDF and FreeRTOS. It receives
images and battery reports over an E32 LoRa radio, provisions Wi-Fi over BLE,
and uploads data to the configured Cloudflare Worker.

## Build and flash

Use ESP-IDF 6.1 with the ESP32-S3 toolchain (the version used for the current
firmware build). From this repository root, activate your ESP-IDF environment,
then run:

```sh
idf.py menuconfig
idf.py build
idf.py -p PORT flash monitor
```

The committed `sdkconfig.defaults` selects ESP32-S3, 8 MB flash, the large
single-app partition table, and NimBLE. ESP-IDF downloads the managed
components declared in `main/idf_component.yml`.

Before building firmware for use, configure these local values in menuconfig:

- **Mailbox cloud → Cloud Worker base URL**: your deployed HTTPS Worker.
- **Mailbox cloud → Device claim proof key**: the same value configured as the
  Worker's `ENROLLMENT_TOKEN` secret (at least 32 characters).
- **Mailbox provisioning**: the Security 2 salt and verifier matching the
  provisioning client's username and password. See [provisioning setup](main/PROVISIONING.md).

Credentials are saved in ignored local `sdkconfig`; they are not included in
this repository. Obtain the project's values privately from the device owner,
or generate new credentials and configure the matching Worker and client.
The firmware generates its device token on first use and saves it in NVS.

The iOS app and Cloudflare Worker are separate projects. This repository contains
the base station firmware and an Arduino test sender in `main/test_sender`.

## Receiver wiring

The current receiver pin assignments are defined in `main/receive.c`:

| E32 signal | ESP32-S3 GPIO |
| --- | --- |
| TXD → ESP32 RX | 18 |
| RXD ← ESP32 TX | 17 |
| AUX | 6 |
| M0 | 4 |
| M1 | 5 |
| Activity LED | 21 |

UART runs at 9600 baud. The test sender uses different wiring documented in
`main/test_sender/test_sender.ino`; configure both radios with matching settings.

## Validation

The current base station source passed an ESP-IDF firmware build. The provisioning
hex decoder was also checked for valid input and malformed values. Hardware
operation requires flashing and testing with the matching radio, app, and Worker.
