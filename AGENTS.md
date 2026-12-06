# Repository Guidelines

## Project Structure & Module Organization

This repository is a single Arduino firmware project. `esp32-dht11-mqtt.ino` contains the application, including FreeRTOS tasks, sensor reads, WiFi/MQTT handling, and display updates. `default_config.h` provides placeholder WiFi and broker settings. `README.md` documents hardware, dependencies, wiring, and setup; `LICENSE` contains the MIT terms. There are no separate source, asset, or test directories.

## Build, Test, and Development Commands

There is no checked-in build script or automated test suite. Build and upload the sketch through Arduino IDE by opening `esp32-dht11-mqtt.ino`, selecting the target ESP32 board and port, then choosing **Verify** or **Upload**. If Arduino CLI is installed, equivalent commands are:

- `arduino-cli compile --fqbn esp32:esp32:esp32 .` — compile for a generic ESP32 board.
- `arduino-cli upload -p <port> --fqbn esp32:esp32:esp32 .` — upload to the connected device.

Install the libraries listed in the README before compiling. Validate hardware changes on the board and use Serial Monitor for connection and sensor diagnostics.

## Coding Style & Naming Conventions

Keep changes consistent with the existing C++ sketch: two-space indentation, opening braces on the same line, and descriptive camelCase function names (for example, `connectToWiFi`). Use uppercase names for preprocessor configuration macros and constants (for example, `MQTT_PORT`, `DHTPIN`). Keep pin assignments and screen selection near the top of the sketch, and add concise comments where wiring or task behavior is not obvious.

## Testing Guidelines

No unit tests or coverage requirements are configured. For firmware changes, compile the sketch and perform a targeted device check: confirm sensor readings, the selected display, WiFi/MQTT connectivity, and any affected FreeRTOS task behavior. Record the board and test steps in the pull request when behavior depends on hardware.

## Commit & Pull Request Guidelines

Recent commits use short, direct summaries, usually sentence case and without a ticket prefix (for example, `Updated 16x2 lcd pins`). Follow that pattern with an imperative description of the change. Pull requests should explain the hardware or behavior impact, list the board and verification performed, link related issues when applicable, and include wiring or display photos when they clarify a hardware change.

## Security & Configuration Tips

Keep real WiFi and MQTT credentials out of commits. `default_config.h` should retain placeholders; configure credentials locally or through the device's WiFiManager portal, which stores runtime settings in SPIFFS. `myconfig.h` is ignored by Git for local secrets.
