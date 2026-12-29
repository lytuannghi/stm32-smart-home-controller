# STM32F103C8T6 Bare-Metal Smart Home Controller

[![CI](https://github.com/lytuannghi/stm32-smart-home-controller/actions/workflows/ci.yml/badge.svg)](https://github.com/lytuannghi/stm32-smart-home-controller/actions/workflows/ci.yml)

A standalone bare-metal embedded controller built on the **STM32F103C8T6** (ARM Cortex-M3) with a custom 2-layer **KiCad 9.0.6** carrier PCB, Bluetooth SPP telemetry (`JDY-31`), and a local Python HTTP web dashboard.

Designed, laid out, programmed, and verified by **Lý Tuấn Nghi** (`lytuannghi`).

> **Safety Notice:** Do **not** connect AC mains loads directly to relay `K1 (J10)` during bench testing. The `MQ-2` gas sensor implementation is strictly an educational/demonstration prototype and is not certified as a residential safety alarm.

---

## System Highlights

- **Bare-Metal C Firmware (`firmware/src/main.c`):** Direct register-level CMSIS-style implementation targeting **HSI 8 MHz** with zero RTOS/HAL bloat.
  - **SysTick:** 1 kHz non-blocking scheduler & button debounce (`PB12`/`PB13`/`PB14`).
  - **ADC1:** 8-sample averaging on `PA0` (`MQ-2 AO`) and `PA2` (`LDR1 GL5528`).
  - **TIM2:** 1 MHz microsecond timing engine for single-wire `DHT11` decoding (`PA1`).
  - **TIM4_CH1:** 50 Hz hardware PWM for `SG90` door servo (`PB6`), ramped smoothly in 48 steps (`25 ms` per step) between `1450 us` (closed) and `500 us` (open).
  - **USART1:** Interrupt/ring-buffer serial interface (`9600 8N1`) bridged over `JDY-31` Bluetooth SPP.
- **Custom 2-Layer PCB (`hardware/kicad/Asteroid_SmartHome_V4.*`):**
  - Verified in **KiCad 9.0.6**: **0 ERC violations**, **0 DRC violations**, **0 unconnected items** (`verification/erc.json`, `verification/drc.json`).
  - Opto-isolated output drivers: `PC817` + `S8050` for relay `K1` (`LED20`) and `PC817` + `TIP122` for the DC ventilation fan (`J11`).
  - Complete fabrication deliverables included: `Gerber_Drill_REV_V4.zip` and `BOM_REV_V4.csv`.
- **Host Logic Verification (`verification/test_logic.py`):** Extracts core state-machine and hysteresis functions directly from `firmware/src/main.c`, compiles them with host `gcc` (`-std=c11`), and validates **20/20** behavioral assertions (`PASS`).
- **Web Bridge (`web_bridge/`):** Zero-framework Python HTTP server (`bridge_server.py`) with a responsive single-page dashboard (`index.html`) supporting live polling over Bluetooth COM port or standalone `--mock` simulation mode.

---

## Repository Structure

```text
stm32-smart-home-controller/
├── README.md
├── docs/
│   └── HARDWARE_AND_PROTOCOL.md   # Pinout, driver stages, USART1 protocol & state machines
├── firmware/
│   ├── build.bat                  # Bare-metal arm-none-eabi-gcc build script
│   ├── stm32f103c8t6.ld           # Linker script
│   └── src/main.c                 # Complete register-level firmware
├── web_bridge/
│   ├── bridge_server.py           # Serial-to-HTTP bridge (supports --mock mode)
│   ├── index.html                 # Responsive control & telemetry dashboard
│   └── start_bridge.bat           # Windows launcher
├── hardware/
│   ├── kicad/                     # KiCad 9.0.6 schematic, PCB layout & PDF exports
│   ├── gerber/                    # Gerber/Drill archive & BOM_REV_V4.csv
│   └── photos/                    # PCB 3D renders and physical build photos
└── verification/
    ├── test_logic.py              # Automated host C11 logic test harness (20 checks)
    ├── Kiem_thu_logic.txt         # Recorded host test output + main.c SHA-256
    ├── Ghi_nhan_COM7.txt          # Captured Bluetooth SPP serial session log
    ├── erc.json                   # KiCad 9.0.6 ERC report (0 violations)
    └── drc.json                   # KiCad 9.0.6 DRC report (0 violations, 0 unconnected)
```

---

## Hardware, Schematic & Build Photos

| PCB Top Render | PCB Bottom Render | Isometric View |
| :---: | :---: | :---: |
| ![PCB Top](hardware/photos/PCB_Top.jpg) | ![PCB Bottom](hardware/photos/PCB_Bottom.jpg) | ![PCB Isometric](hardware/photos/PCB_Isometric.jpg) |

![KiCad 9.0.6 Schematic REV V4](hardware/photos/Schematic_REV_V4.png)

Additional assembly and bench bring-up photographs are available under [`hardware/photos/`](hardware/photos/).

---

## Build, Flash & Run

### 1. Build Firmware
Requires `arm-none-eabi-gcc` on Windows (or update tool paths in `firmware/build.bat`):
```bat
firmware\build.bat
```
Output artifacts (`Asteroid_SmartHome_Final.{elf,bin,hex,map,lst}`) are generated inside `firmware\build\`.

### 2. Flash via ST-Link (SWD)
Disconnect AC loads, unplug the `SG90` servo, and unplug the `5 V` adapter from `J1` before connecting ST-Link:
```bat
STM32_Programmer_CLI.exe -c port=SWD freq=1800 mode=Normal reset=SWrst -w "firmware\build\Asteroid_SmartHome_Final.hex" -v -rst
```
Remove ST-Link completely before reconnecting the `5 V` adapter to `J1`.

### 3. Run the Web Dashboard
Install `pyserial` once if not already present:
```bash
python -m pip install pyserial
```
- **Live Bluetooth SPP mode** (default `COM7`, pair `JDY-31` first with PIN `1234`):
  ```bat
  web_bridge\start_bridge.bat COM7
  ```
  Open `http://127.0.0.1:8081` in a browser (LAN clients on the same Wi-Fi can access the printed host IP).
- **Standalone simulation mode (no hardware required):**
  ```bash
  python web_bridge/bridge_server.py --mock --web-port 8080
  ```

### 4. Run Host Logic Tests
Requires host `gcc` and Python 3:
```bash
python verification/test_logic.py
```

---

## Control Rules Summary

| Subsystem | Mode / Input | Behavior |
| :--- | :--- | :--- |
| **Lighting (`PB0`, Relay `K1`)** | `AUTO` / `ON` / `OFF` | Hysteresis on `LDR1` (`PA2`, 2 s debounce): ON ≥ 2400, OFF ≤ 1800 |
| **Ventilation Fan (`PB1`)** | `AUTO` / `ON` / `OFF` | In `AUTO`, turns ON when `T >= 30 °C` or `RH >= 72%`; forced ON during `MQ-2` alarm |
| **Door Servo (`PB6`, `TIM4_CH1`)** | `AUTO` / `OPEN` / `CLOSE` | Opens in daylight; forced closed when dark, `RH >= 72%`, or during `MQ-2` alarm (`1450 us` closed ↔ `500 us` open) |
| **Gas Alarm (`PA0`, `PB5`, `PB15`)** | `MQ-2 AO` hysteresis | Triggers after `AO >= 3000` continuously for `1 s`; clears after `AO <= 2800` for `3 s`; `MUTE` silences buzzer for `10 s` |

---

## Verification Status & Known Limitations

| Check | Result | Notes |
| :--- | :---: | :--- |
| KiCad 9.0.6 ERC | **0 violations** | `verification/erc.json` |
| KiCad 9.0.6 DRC | **0 violations / 0 unconnected** | `verification/drc.json` |
| Host GCC Logic Harness | **20 / 20 PASS** | Stubs physical GPIO/UART; validates hysteresis, ramps, alarm override, mute timer |
| `PB6` Servo PCB Continuity | **Unverified on physical board** | Schematic routes `J3.7 (PB6)` → `J9.3`, but prior bench probing read `PB6` stuck LOW on the assembled unit. Disconnect servo when flashing and verify continuity before full load testing |
| Web Bridge Authentication | **None** | Intended for trusted local LAN use only; no password or TLS layer is implemented |
