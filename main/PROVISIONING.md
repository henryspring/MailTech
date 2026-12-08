# Local provisioning credentials

Run `idf.py menuconfig` from the project root and open **Mailbox provisioning**:

- **Security 2 salt**: 32 hexadecimal characters (16 bytes).
- **Security 2 verifier**: 768 hexadecimal characters (384 bytes).

Use hexadecimal without spaces or `0x` prefixes. Both uppercase and lowercase
are accepted. Generate the salt and verifier together using the provisioning
client's username and password; the ESP32 does not need the plaintext password.
Changing the verifier requires matching credentials in the provisioning client.

Values are saved in the project root's local `sdkconfig`, which `.gitignore`
excludes. The Kconfig defaults are empty. Missing or malformed values cause
provisioning to fail with a configuration error; there are no fallback credentials.

These settings keep credentials out of committed source, but still embed them
in the compiled firmware and generated build configuration. Do not commit those
files or copy secret values into `sdkconfig.defaults`. Store credentials separately
in encrypted NVS if they must also stay out of the firmware image.
