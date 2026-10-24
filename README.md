# Seedoomba Firmware

Firmware for the Raspberry Pi Pico 2 W using the Pico SDK and FreeRTOS.
Sensor drivers are developed and tested on separate branches, each with its
own test firmware, and merged into `main` once they work.

## Setup

### FreeRTOS
The kernel is linked as a git submodule, clone the repo w/:\
`git clone --recurse-submodules <repo-url>`

or

run this command if you've already cloned the repo:\
`git submodule update --init --recursive`


### Pico SDK
The recommended way to use the SDK is via the VS Code extension that will install the toolchain and the SDK itself for you. It's also a good idea to grab the CMake Tools extension.
At the moment we're using SDK version 2.3.1


## Project structure

```
project/
├── CMakeLists.txt            # Build configuration (keep in root)
├── pico_sdk_import.cmake     # Pico SDK import (keep in root)
├── FreeRTOS-Kernel/          # FreeRTOS kernel
├── conf/
│   └── FreeRTOSConfig.h      # FreeRTOS configuration
├── src/
│   ├── main.c                # Main application
│   ├── blink.pio             # PIO program
│   └── sensors/              # Sensor drivers (.c/.h)
│       ├── imu.c
│       └── imu.h
└── tests/
    ├── test_imu.c            # Test firmware for a sensor (own main())
    └── read_imu.py           # Helper scripts (ignored by the build)
```

## How the build works

- `main` is the actual application, built from `src/main.c`.
- Every `.c` file in `src/sensors/` is automatically added to the `sensors`
  library, which is linked into `main` and into every test.
- Every `tests/test_*.c` file automatically becomes its own firmware image
  (e.g. `test_imu.uf2`). Test images are not built by default.
- No changes to `CMakeLists.txt` are needed to add a new sensor or test.

## Building and flashing

Main application: use the **Compile** and **Run** buttons in the Raspberry Pi
Pico VS Code extension.

A test image:

```bash
cmake --build build --target test_imu
picotool load build/test_imu.uf2 -fx
```

Or hold BOOTSEL while plugging in the Pico and drag the `.uf2` file onto the
drive.

If a new file isn't picked up, delete the `build/` folder and reconfigure.

## Serial output

`printf` output goes over USB. After flashing, open a serial monitor on the
Pico's port (`COMx` on Windows, `/dev/ttyACM0` on Linux,
`/dev/tty.usbmodem...` on macOS). The baud rate doesn't matter for USB.

## Adding a new sensor

1. Create a branch from `main`: `git checkout -b sensor-<name>`
2. Add the driver: `src/sensors/<name>.c` and `src/sensors/<name>.h`
3. Add a test program: `tests/test_<name>.c`
4. If the driver needs another hardware library (e.g. `hardware_spi`), add it
   to the `target_link_libraries(sensors INTERFACE ...)` line in
   `CMakeLists.txt`.
5. Build, flash and verify the test image on hardware.
6. Merge into `main`: `git checkout main && git merge sensor-<name>`
7. Use the sensor in `src/main.c` as a normal commit.

Test code never goes in `src/main.c`, so sensor branches merge cleanly.

## Where to add hardware libraries

- Used by a sensor driver → `sensors` library
- Used only by `src/main.c` → `main`'s `target_link_libraries`
- Used only by test programs → `target_link_libraries` inside the test loop

## Notes

- Do not rename the `main` project or executable, and do not edit the
  "DO NOT EDIT" block in `CMakeLists.txt`; the VS Code extension depends on them.
- The onboard LED is connected to the Wi-Fi chip. It requires
  `pico_cyw43_arch_none` and a call to `cyw43_arch_init()` (inside a FreeRTOS
  task) before use.
- FreeRTOS tasks must never return; end them with `vTaskDelete(NULL)`.