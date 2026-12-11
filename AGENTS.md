# Repository Guidelines

## Project Structure

`src/` contains the C++ flight firmware, organized by core control logic, hardware abstraction (`hal/`), protocol, telemetry, and transmitter code. `app/wbclient/` contains the Python configurator and its web UI; `app/tests/` tests the app. Firmware host tests and simulation fixtures live in `test/`, while `tools/` holds generators and simulation utilities. Board and PlatformIO configuration is in `boards/`, `platformio.ini`, and `partitions/`; project and feature documentation is in `docs/`.

## Build and Test

- `make test` builds and runs the configured PC firmware tests with the host C++ compiler.
- `make sim` builds `build/wb_sim`; `make apptest` runs Python app tests against the simulator (install `app/requirements-dev.txt` first).
- `pio run -e rx_esp32_s3` builds the default ESP32-S3 firmware. Other targets are listed in `platformio.ini`.
- `make proto` regenerates `src/proto/wbp_schema.h` after edits to `protocol/wbp_schema.json`.

## Style and Changes

Follow nearby conventions: C++ uses `.h` headers and `.cpp` tests, `fc` namespace for core firmware, and descriptive `snake_case` identifiers; Python uses four-space indentation and `snake_case`. Keep changes focused, preserve compatibility across configured boards, and document hardware verification limits for changed features. Do not edit generated protocol output by hand; update its JSON source and run `make proto`.

## Tests and Hardware

Add firmware tests as `test/test_<area>.cpp` and app tests as `app/tests/test_<area>.py`. Run the relevant suite (`make test` and/or `make apptest`) before submitting. Builds and PC simulations do not prove safe flight behavior; follow the relevant `docs/` guide and clearly state any hardware checks performed.

## Commits and Pull Requests

Recent commits use short subjects, often prefixed `Update:` or `Update: Fix:`. Keep commit subjects concise and action-oriented. A pull request should explain the behavior change, list affected targets, report test commands and results, and link relevant issues or design documents. Include screenshots for configurator UI changes and update documentation when behavior or verification status changes.
