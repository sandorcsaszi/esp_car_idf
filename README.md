# ESP32‑C6 BLE Motor Controller (esp_car_idf)

Production‑ready, modular ESP‑IDF firmware for BLE control and gyro‑stabilized motion.

## Features
- BLE Nordic UART Service (NUS) for commands
- Motor PWM control with minimum start duty
- BMI160 gyro integration and calibration
- 90° turn control and straight‑line stabilization
- Disconnect watchdog + auto advertising

## Project Structure
```
include/     Public headers (Doxygen source)
src/         Modules (BLE, IMU, motor, control, state, main)
Doxyfile     Doxygen configuration
```

## Build & Upload (PlatformIO)
1. Open the project in VS Code.
2. Use PlatformIO: **Upload** to flash.
3. Use PlatformIO: **Monitor** for logs.

## Generate Documentation
1. Install Doxygen:
   - macOS: `brew install doxygen`
2. Run in project root:
   - `doxygen Doxyfile`
3. Open:
   - `docs/html/index.html`

## BLE Commands
- `RC` – switch to remote control mode
- `PR` – switch to program mode
- `Fxxx`, `Bxxx`, `L`, `R`, `S` – motion commands

## Notes
- Adjust straight‑line trim in `include/config.h` (`STRAIGHT_TRIM_DEFAULT`).
- Tune control gains in `src/control.c` if needed for your chassis.
