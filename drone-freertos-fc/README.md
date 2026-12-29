# AeroRTOS-FC: Drone FreeRTOS Flight Controller

A modular, real-time quadcopter flight controller firmware built on **FreeRTOS** for ARM Cortex-M4F / Cortex-M7 (STM32F4 / F7 / H7) microcontrollers (~3,188 lines across 35 files).

---

## Real-Time Task Architecture

| Task | Rate | Priority | Responsibility |
| :--- | :--- | :--- | :--- |
| `vImuControlTask` | 1000 Hz | `7` (`FC_PRIO_IMU_CONTROL`) | SPI IMU burst read, quaternion EKF update, cascaded PID, Quad-X airmode mixer, DShot600 output, 100 Hz blackbox capture |
| `vRcReceiverTask` | 250 Hz | `6` (`FC_PRIO_RC_RECEIVER`) | ExpressLRS / CRSF UART frame decode, 11-bit channel normalization, stick deadband, RC failsafe detection |
| `vBaroNavTask` | 50 Hz | `5` (`FC_PRIO_BARO_NAV`) | BMP388 pressure/altitude update, u-blox UBX `NAV-PVT` GPS parsing, AltHold / PosHold / RTH navigation |
| `vFsmSafetyTask` | 50 Hz | `5` (`FC_PRIO_FSM_SAFETY`) | Pre-arm safety checks, arming FSM, battery cell monitor, task-watchdog event group supervision & IWDG kick |
| `vBlackboxTask` | 100 Hz | `3` (`FC_PRIO_BLACKBOX`) | Ring-buffer flight log batch flush to onboard flash |
| `vTelemetryTask` | 20 Hz | `2` (`FC_PRIO_TELEMETRY`) | MAVLink-compatible `HEARTBEAT`, `ATTITUDE`, `SYS_STATUS`, and `GLOBAL_POSITION_INT` framing |

---

## Module Breakdown

- **`include/`**
  - `FreeRTOSConfig.h` — Kernel tick (1 kHz), Cortex-M interrupt priorities, static allocation, stack-overflow & malloc-failed hooks
  - `fc_config.h` — Loop frequencies, task stack sizes/priorities, motor/tilt/safety thresholds
  - `fc_types.h` — Shared sensor, attitude, PID, mixer, battery, navigation, and blackbox structures
- **`drivers/`**
  - `hal_bsp.c/.h` — Hardware abstraction layer (SPI, I2C, UART RX rings, DShot DMA, ADC, IWDG, Flash, LEDs/buzzer)
  - `imu_icm42688.c/.h` — ICM-42688-P 6-axis SPI IMU driver with gyro bias calibration & motion rejection
  - `baro_bmp388.c/.h` — BMP388 I2C barometer with factory trim compensation & vertical velocity LPF
  - `mag_ist8310.c/.h` — IST8310 3-axis I2C magnetometer with tilt-compensated heading
  - `gps_ublox.c/.h` — u-blox UBX binary protocol state machine (`NAV-PVT` + Fletcher checksum)
  - `rc_crsf.c/.h` — CRSF 16-channel 11-bit unpacker, DVB-S2 CRC8, link quality & failsafe
  - `esc_dshot.c/.h` — DShot600 16-bit packet CRC encoder, DMA frame builder, and special commands
- **`flight/`**
  - `attitude_ekf.c/.h` — Quaternion Mahony AHRS with accel magnitude gating + 2-state vertical Kalman filter
  - `notch_filter.c/.h` — 2nd-order Biquad LPF & notch filter bank
  - `pid_controller.c/.h` — Cascaded Angle + Rate PID with PT1 D-term LPF, feedforward, anti-windup, and TPA
  - `mixer_nav.c/.h` — Quad-X airmode desaturating mixer and AltHold / PosHold / RTH controllers
- **`system/` & `src/`**
  - `flight_fsm.c/.h` — Arming/disarming FSM, pre-arm checks, mode fallback, battery cell-count auto-detection
  - `telemetry_mavlink.c/.h` — Lightweight MAVLink v1 packetizer with X.25 CRC
  - `blackbox_logger.c/.h` — Ring-buffer flight data recorder
  - `cli_config.c/.h` — Interactive UART CLI (`status`, `att`, `batt`, `cal_gyro`, `version`, `help`)
  - `main.c` — RTOS primitive creation, static idle/timer task memory, and task launch

---

## Building

Add the FreeRTOS kernel headers under `third_party/FreeRTOS-Kernel/include` and bind the STM32Cube HAL calls inside `drivers/hal_bsp.c`, then build with CMake or Make:

```bash
mkdir build && cd build
cmake ..
make -j
```
