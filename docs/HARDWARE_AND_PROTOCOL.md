# Hardware Architecture & Serial Protocol

## 1. STM32F103C8T6 Pin Mapping (`Asteroid_SmartHome_V4.kicad_pcb`)

| Function | MCU Pin | Board Connection | Electrical / Peripheral Notes |
| :--- | :--- | :--- | :--- |
| `MQ-2 AO` | `PA0` | `J4.1` | `ADC1_IN0`, 8-sample moving average (0–4095) |
| `DHT11 DATA` | `PA1` | `J5.2` (`R7 = 4.7 kΩ` pull-up) | Single-wire bit-bang timed via `TIM2` @ 1 MHz |
| `LDR1 GL5528` | `PA2` | Divider (`R8 = 10 kΩ`) | `ADC1_IN2`, 8-sample average (0–4095) |
| `MQ-2 DO` | `PA3` | `J4.2 → R5/Q7` inverter | Clean LOW, gas HIGH (active logic mirrored for telemetry) |
| `JDY-31 BT TX/RX` | `PA9 / PA10` | `J8.2 / J8.3` | `USART1` (`9600 8N1`), ring-buffered RX/TX |
| `SWD` | `PA13 / PA14` | Debug header | Programming & debug via ST-Link |
| `Relay (LED20)` | `PB0` | `K1 (J10)` via `PC817` + `S8050` | Opto-isolated output driver |
| `Cooling Fan` | `PB1` | `J11` via `PC817` + `TIP122` | Opto-isolated Darlington stage |
| `Buzzer` | `PB5` | `BZ1` | Active alarm tone; mutable for 10 s |
| `Door Servo (SG90)` | `PB6` | `J9.3` | `TIM4_CH1` 50 Hz PWM (`1450 us` closed, `500 us` open) |
| `Push Buttons` | `PB12 / PB13 / PB14` | `SW1 MODE / SW2 LIGHT / SW3 DOOR` | Active-low with 1 kHz debounce |
| `GAS_LED` | `PB15` | `R25 → LED2` (Red) | Flashes continuously while `g_alarm == 1` |
| `Heartbeat LED` | `PC13` | On-board LED | Slow blink confirming main loop health |

> **Hardware Verification Note:** Confirm socket alignment and continuity between `J3.7 (PB6)` and `J9.3` prior to connecting the `SG90` servo to an assembled board.

## 2. Clocking & Timing Architecture

- **System Clock:** Internal `HSI` 8 MHz (external crystal not required).
- **SysTick:** 1 kHz tick (`1 ms` resolution) driving button debounce, sensor polling intervals, gas alarm hold/clear timers, and servo ramp stepping (`25 ms` × 48 steps = `1.2 s` full stroke).
- **TIM2:** Prescaled to `1 MHz` (`1 us` resolution) for deterministic `DHT11` handshake and pulse-width decoding.
- **TIM4_CH1:** `50 Hz` (`20 ms` period) servo control signal.

## 3. `USART1` Command Protocol (`9600 8N1`, `\n`-terminated)

| Command | Action |
| :--- | :--- |
| `STATUS` | Returns one JSON line containing telemetry and control state |
| `LIGHT` | Cycles lighting mode `AUTO → ON → OFF → AUTO` (or explicit `LIGHT AUTO\|ON\|OFF`) |
| `FAN` / `MODE` | Cycles fan mode `AUTO → ON → OFF → AUTO` (during gas alarm, `MODE` mutes buzzer for `10 s`) |
| `DOOR OPEN` / `DOOR CLOSE` | Requests manual open or close (overridden to closed by darkness, `RH >= 72%`, or gas alarm) |
| `DOOR AUTO` | Returns door control to automatic `LDR` / humidity policy |
| `MUTE` | Silences buzzer for `10 s` during an active gas alarm (`GAS_LED` keeps flashing) |

### Telemetry JSON Fields
```json
{
  "t": 28,
  "h": 65,
  "dht_err": 0,
  "ldr": 1650,
  "ldr_err": 0,
  "mq2": 0,
  "mq2_pa3": 0,
  "mq2_ao": 840,
  "alarm": 0,
  "mute": 0,
  "light": 0,
  "light_m": "AUTO",
  "fan": 0,
  "fan_m": "AUTO",
  "fan_reason": "AUTO",
  "door": 1,
  "door_m": "AUTO",
  "deg": 90,
  "msg": "OK"
}
```
Note: `deg` reflects the commanded PWM angle; standard `SG90` servos do not expose mechanical position feedback.

## 4. Fault Handling & Failsafes

- **DHT11 Read Error:** Preserves last valid `(T, RH)` sample for `AUTO` fan control; web dashboard hides stale measurements when `dht_err != 0`. If no valid sample has ever been captured, `AUTO` keeps the fan OFF.
- **Bluetooth Disconnection:** Local button inputs (`SW1`–`SW3`) and automatic environmental/gas-safety rules operate independently without blocking on `USART1`.
- **Gas Alarm Priority:** `MQ-2` alarm (`AO >= 3000` for `1 s`) forces the fan ON and door CLOSED even if manual modes were `OFF` or `OPEN`. Exiting alarm (`AO <= 2800` for `3 s`) restores the user's selected mode.
