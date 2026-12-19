<div align="center">

# Smart Fire, Gas & Environment Safety Monitoring System

**Real-time multi-sensor embedded safety prototype built on STM32F103C8T6 (Blue Pill)**

![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-03234B?style=flat-square&logo=stmicroelectronics&logoColor=white)
![Language](https://img.shields.io/badge/Language-C-A8B9CC?style=flat-square&logo=c&logoColor=black)
![HAL](https://img.shields.io/badge/Framework-STM32%20HAL%20v1.8.7-03234B?style=flat-square)
![IDE](https://img.shields.io/badge/IDE-STM32CubeIDE-2E7D32?style=flat-square)
![Display](https://img.shields.io/badge/OLED-SSD1306%20128x64%20I2C-1F2937?style=flat-square)
![Course](https://img.shields.io/badge/NSU-CSE331L%20%7C%20Summer%2026-0052CC?style=flat-square)

*Department of Electrical and Computer Engineering (ECE), School of Engineering and Physical Sciences (SEPS)*  
*North South University, Bashundhara, Dhaka-1229, Bangladesh*  
*Course: **CSE331L** — Microprocessor Interfacing & Embedded Systems Lab · Section **08** · Group **10***

[Overview](#overview) · [Architecture](#system-architecture) · [Hardware & BOM](#hardware-bill-of-materials) · [Pinout & Wiring](#pinout--wiring) · [Firmware](#firmware-architecture) · [Build & Flash](#getting-started-build--flash) · [Testing](#verification--testing) · [Troubleshooting](#troubleshooting) · [Roadmap](#roadmap)

</div>

---

## Overview

This project implements a low-cost, real-time **multi-sensor safety monitoring system** powered by the **STM32F103C8T6 (Blue Pill)** microcontroller. Rather than relying on a single detector, the firmware continuously polls **four sensors** every **500 ms**—flame, gas/smoke, ultrasonic distance/presence, and temperature/humidity—fusing them into a unified **SAFE / WARNING** state displayed live on a **0.96" SSD1306 I2C OLED** with immediate **audible (buzzer)** and **visual (Red/Green LED)** alerts.

The firmware is developed in **C using the STM32 HAL** library and managed with **STM32CubeMX / STM32CubeIDE**.

### Key Features

- **Flame Detection** — Immediate active-LOW digital flame sensing with full-screen OLED evacuation alert.
- **Gas & Smoke Monitoring** — Digital threshold detection via an MQ-2 module (DO output).
- **Proximity / Obstacle Sensing** — Non-contact HC-SR04 ultrasonic ranging with a configurable **50 cm** threshold (`OBSTACLE_THRESHOLD`).
- **Environmental Telemetry** — Live temperature (°C / °F) and relative humidity (%) via single-wire bit-banged DHT11 with checksum validation.
- **Prioritized Alert Engine** — Deterministic alarm priority (`FIRE` → `GAS LEAK` → `OBSTACLE` → `SAFE`) with blinking-border OLED alerts, active buzzer, and Red/Green status LEDs.
- **Power-On Self-Test** — 3-second OLED boot screen (`v1.0`) followed by an automated LED check on startup.

---

## System Architecture

```mermaid
flowchart LR
    subgraph Sensors["Sensor Inputs"]
        FL["Flame Sensor (DO)"]
        MQ["MQ-2 Gas Sensor (DO)"]
        US["HC-SR04 Ultrasonic"]
        DH["DHT11 Temp & Humidity"]
    end

    subgraph MCU["STM32F103C8T6 (72 MHz)"]
        CORE["500 ms Control Loop\nGPIO · TIM1 (1 MHz) · I2C1 (400 kHz)"]
    end

    subgraph Outputs["Alerts & UI"]
        OLED["SSD1306 OLED (128x64)"]
        BUZ["Active Buzzer"]
        LED["Red / Green Status LEDs"]
    end

    DBG["ST-LINK V2 (SWD)"] -. "PA13 / PA14" .-> CORE

    FL -- "PB0 (active-LOW)" --> CORE
    MQ -- "PB1 (active-LOW)" --> CORE
    US -- "PA8 ECHO / PA9 TRIG" --> CORE
    DH -- "PB9 (1-Wire)" --> CORE

    CORE -- "PB6 SCL / PB7 SDA" --> OLED
    CORE -- "PA10" --> BUZ
    CORE -- "PA11 / PA12" --> LED
```

---

## Hardware (Bill of Materials)

| # | Component | Qty | Role | Approx. Cost (Tk.) |
|:-:|:---|:---:|:---|---:|
| 1 | STM32F103C8T6 (Blue Pill) | 1 | Main microcontroller (GPIO, TIM1, I2C1) | 250 – 350 |
| 2 | ST-LINK V2 Programmer | 1 | SWD flashing & debugging | 300 – 450 |
| 3 | DHT11 Sensor | 1 | Ambient temperature & humidity | 120 – 150 |
| 4 | HC-SR04 Ultrasonic Sensor | 1 | Distance & obstacle detection | 90 – 120 |
| 5 | Flame Sensor Module (DO) | 1 | Direct flame detection (digital out) | 60 – 70 |
| 6 | MQ-2 Gas / Smoke Sensor (DO) | 1 | Smoke & flammable gas detection (digital out) | 140 – 160 |
| 7 | 0.96" SSD1306 I2C OLED (128×64) | 1 | Live telemetry & alert display | 250 – 350 |
| 8 | Active Buzzer | 1 | Audible alarm | 30 – 50 |
| 9 | Red LED | 1 | Warning state indicator | ~10 |
| 10 | Green LED | 1 | Safe state indicator | ~10 |
| 11 | 220 Ω Resistor | 2 | Current-limiting resistors for LEDs | ~15 |
| 12 | Breadboard (830-point) | 1 | Prototyping base | ~140 |
| 13 | Jumper Wires | As needed | Module interconnections | ~185 |

**Estimated Total Cost:** **Tk. 1,595 – 2,085** *(prices vary by vendor and component grade)*.

> [!NOTE]
> Both the **MQ-2** and **flame sensor** modules are read via their **digital (`DO`) outputs only**. No ADC wiring is required in this version; leave any `AO` pins unconnected.

---

## Pinout & Wiring

### Master Pin Map (`Core/Src/main.c`)

| STM32 Pin | Mode / Peripheral | Connected To | Direction | Active State / Notes |
|:---:|:---|:---|:---:|:---|
| `PA8` | GPIO Input, Pull-down | HC-SR04 `ECHO` | Input | Echo pulse width timed via `TIM1`\* |
| `PA9` | GPIO Output (PP, High) | HC-SR04 `TRIG` | Output | 10 µs trigger pulse |
| `PA10` | GPIO Output (PP, High) | Active Buzzer (`+`) | Output | Active-HIGH (`SET` = ON), initialized LOW |
| `PA11` | GPIO Output (PP, Low) | Red LED Anode (via 220 Ω) | Output | Active-HIGH (`SET` = ON), initialized LOW |
| `PA12` | GPIO Output (PP, Low) | Green LED Anode (via 220 Ω) | Output | Active-HIGH (`SET` = ON), initialized HIGH |
| `PA13` | `SYS_JTMS-SWDIO` | ST-LINK V2 `SWDIO` | Bidirectional | Debug/flash — do not repurpose |
| `PA14` | `SYS_JTCK-SWCLK` | ST-LINK V2 `SWCLK` | Input | Debug/flash — do not repurpose |
| `PB0` | GPIO Input, Pull-up | Flame Sensor `DO` | Input | Active-LOW (`RESET` = flame detected) |
| `PB1` | GPIO Input, Pull-up | MQ-2 Gas Sensor `DO` | Input | Active-LOW (`RESET` = gas/smoke detected) |
| `PB6` | `I2C1_SCL` (400 kHz) | SSD1306 OLED `SCL` | Clock | Fast mode; add 4.7 kΩ pull-up if absent |
| `PB7` | `I2C1_SDA` (400 kHz) | SSD1306 OLED `SDA` | Data | Fast mode; add 4.7 kΩ pull-up if absent |
| `PB9` | GPIO Output ↔ Input, Pull-up | DHT11 `DATA` | Bidirectional | Bit-banged single-wire, idle HIGH |
| `PD0` / `PD1` | `RCC_OSC_IN` / `OUT` | On-board 8 MHz HSE Crystal | — | System clock source via PLL (`72 MHz`) |

\* *Although STM32F103C8T6 `PA8` is used with an internal pull-down here, using a resistor voltage divider (e.g., **1 kΩ + 2 kΩ**) on the `ECHO` line is recommended when powering the HC-SR04 from **5 V** to step the signal down to ~3.3 V.*

> [!NOTE]
> **`331.ioc` Synchronized:** `PB1` (MQ-2 input with pull-up), `PA8` pull-down, `PA9` high speed, `PA10`'s initial `RESET` state, `PA12`'s initial `SET` state, and `PB9`'s output parameters are all synced in [`331.ioc`](331.ioc) to match `MX_GPIO_Init()` in [`Core/Src/main.c`](Core/Src/main.c).

### Power & Module Wiring Checklist

| Module | Connections | Practical Notes |
|:---|:---|:---|
| **Power Rails** | `3V3` rail, common `GND`, optional `5V` rail (from ST-LINK/USB) | All module grounds must share a common `GND` rail. |
| **DHT11** | `VCC → 3V3`, `GND → GND`, `DATA → PB9` | Add a 4.7 kΩ–10 kΩ pull-up resistor between `DATA` and `VCC` if your breakout omits one. |
| **HC-SR04** | `VCC → 5V` (or `3V3`), `GND → GND`, `TRIG → PA9`, `ECHO → PA8` | Use a 1 kΩ / 2 kΩ divider on `ECHO` if powered at 5 V. |
| **Flame Sensor** | `VCC → 3V3`, `GND → GND`, `DO → PB0` (`AO` unused) | Adjust sensitivity with the onboard potentiometer. |
| **MQ-2 Gas Sensor** | `VCC → 3V3` or `5V` (per module), `GND → GND`, `DO → PB1` (`AO` unused) | Allow **1–2 minutes** warm-up after power-on; tune threshold via the onboard potentiometer. |
| **SSD1306 OLED** | `VCC → 3V3`, `GND → GND`, `SCL → PB6`, `SDA → PB7` | Firmware I2C address: `0x78` (7-bit `0x3C`) in [`Core/Inc/ssd1306.h`](Core/Inc/ssd1306.h). |
| **Buzzer & LEDs** | Buzzer `+ → PA10` / `− → GND`; Red `PA11 → 220 Ω → GND`; Green `PA12 → 220 Ω → GND` | Respect LED polarity (longer leg = anode). |
| **ST-LINK V2** | `SWDIO → PA13`, `SWCLK → PA14`, `GND → GND`, `3V3 → 3V3` (optional) | Power from ST-LINK `3V3` only when no conflicting supply is attached. |

---

## Firmware Architecture

### Toolchain & MCU Configuration

| Setting | Value |
|:---|:---|
| **IDE / Toolchain** | STM32CubeIDE (GCC) |
| **CubeMX / Firmware** | STM32CubeMX `6.15.0` · `STM32Cube FW_F1 V1.8.7` |
| **System Clock** | `72 MHz` (8 MHz HSE crystal × PLL `9`, APB1 `36 MHz`, APB2 `72 MHz`) |
| **Memory Config** | Stack `0x400` · Heap `0x200` · Linker [`STM32F103C8TX_FLASH.ld`](STM32F103C8TX_FLASH.ld) |
| **Sampling Loop** | Non-blocking `HAL_GetTick()` check every `500 ms` (`HAL_Delay(10)` idle) |

### Repository Structure

```text
├── 331.ioc                                  # STM32CubeMX configuration file
├── Core/
│   ├── Inc/
│   │   ├── fonts.h                          # Bitmap font declarations (7x10, 11x18)
│   │   ├── main.h                           # Application header
│   │   ├── ssd1306.h                        # SSD1306 OLED driver config (I2C addr 0x78)
│   │   ├── stm32f1xx_hal_conf.h             # HAL module selection
│   │   └── stm32f1xx_it.h                   # Interrupt header
│   ├── Src/
│   │   ├── fonts.c                          # Font glyph data
│   │   ├── main.c                           # Sensor drivers, alarm logic, OLED UI, HAL init
│   │   ├── ssd1306.c                        # SSD1306 I2C OLED driver
│   │   ├── stm32f1xx_hal_msp.c              # Peripheral MSP initialization
│   │   └── stm32f1xx_it.c                   # Interrupt handlers
│   └── Startup/
│       └── startup_stm32f103c8tx.s          # Reset handler & vector table
├── Drivers/                                 # CMSIS & STM32F1xx HAL drivers
├── Debug/                                   # Debug build artifacts (.elf, .hex, .bin, .map)
├── Release/                                 # Release build configuration/artifacts
├── STM32F103C8TX_FLASH.ld                   # Flash/RAM linker script
└── Smart_Fire_Gas_Environment_Safety_Monitoring_System_Project_Proposal_.pdf
```

### Peripherals Used

| Peripheral | Configuration | Purpose |
|:---|:---|:---|
| `GPIO` | Mixed input/output (Ports A & B) | Digital sensor reads, buzzer/LED drive, DHT11 bit-banging |
| `TIM1` | Internal clock, Prescaler `71` → **1 MHz (1 µs/tick)**, Period `65535` | `microDelay()` for DHT11 timing & HC-SR04 echo measurement |
| `I2C1` | Fast Mode (`400 kHz`), 7-bit addressing | Framebuffer transfers to SSD1306 OLED |
| `SysTick` | 1 ms tick (`HAL_GetTick()`) | 500 ms polling schedule & sensor timeouts |
| `SWD` | `PA13` / `PA14` | In-circuit flashing & debugging via ST-LINK V2 |

### Sensor Acquisition Details

- **Flame (`PB0`) & MQ-2 (`PB1`):** Read directly via `HAL_GPIO_ReadPin()` with inverted logic (`!HAL_GPIO_ReadPin(...)`) since both modules output active-LOW on detection.
- **HC-SR04 (`PA9` TRIG, `PA8` ECHO):** Sends a `10 µs` pulse using `TIM1`, waits up to `10 ms` for the rising edge, resets `TIM1` on the rising edge to prevent 16-bit wrap-around, waits up to `40 ms` for the falling edge (using wrap-safe `HAL_GetTick()` subtraction), computes `Distance (cm) = (echoUs * 34) / 2000`, and validates `1–400 cm`. Flags `obstacleDetected = 1` when `Distance < 50 cm`.
- **DHT11 (`PB9`):** Polled at `≥ 1.5 s` intervals (`DHT11_READ_INTERVAL_MS`) while keeping the last valid reading between polls. Drives `LOW` for `20 ms`, snaps `HIGH` and switches to pull-up input to avoid bus contention, verifies the handshake and all 40 bits using `TIM1` microsecond timeouts, and commits readings only if the 8-bit checksum `(uint8_t)(RHI + RHD + TCI + TCD) == SUM` passes and bytes are in range (`RHI` in `1..100`, `RHD`/`TCD` in `0..9`, `TCI <= 100`). Temperature is converted to Fahrenheit in exact integer tenths.

### Startup & Control Flow

1. **Initialization:** `HAL_Init()` → `SystemClock_Config()` (72 MHz) → `MX_GPIO_Init()`, `MX_I2C1_Init()`, `MX_TIM1_Init()` → start `TIM1`, drive `DHT11` idle HIGH, initialize SSD1306.
2. **Boot Screen:** Displays `Smart Fire, / Gas & Env / Monitor / v1.0` for **3 seconds**.
3. **LED Self-Test:** Red ON (`500 ms`) → both LEDs OFF (`500 ms`) → Green ON.
4. **Main Loop (every `500 ms`):** `ReadAllSensors()` → `ControlIndicators()` → `UpdateDisplay()`.

### Alert Priority & Decision Matrix

Alerts are evaluated in strict priority order on the OLED, while **any** active condition asserts the warning outputs:

| Priority | Condition | Red LED | Green LED | Buzzer | OLED Display |
|:---:|:---|:---:|:---:|:---:|:---|
| 1 | `fireDetected` (`PB0 == LOW`) | ON | OFF | ON | `!! FIRE !!` / `EVACUATE!` (+ `+GAS` if active) + blinking border\* |
| 2 | `gasDetected` (`PB1 == LOW`) | ON | OFF | ON | `GAS LEAK!` / `DETECTED!` + blinking border\* |
| 3 | `obstacleDetected` (`Distance < 50 cm`) | ON | OFF | ON | `OBSTACLE!` / `Dist: <N>cm` / `Fire/Gas: OK` + blinking border\* |
| 4 | None active | OFF | ON | OFF | Live telemetry + `System: SAFE` |

\* *In alert views, live temperature/humidity/distance stay visible at the bottom of the screen, and the 1-pixel border toggles every 5 refresh cycles (~2.5 s).*

### OLED Screen Layouts

```text
  Normal (SAFE) Screen          Alert Screen (e.g. Fire)
┌──────────────────────┐      ┌──────────────────────┐
│ Dist: 124cm          │      │      !! FIRE !!      │
│ Temp: 28.0C          │      │      EVACUATE!       │
│ Hum: 62.0%           │      │                      │
│ F: 82.4F             │      │ T:28C H:62%          │
│ System: SAFE         │      │ D:124cm              │
└──────────────────────┘      └──────────────────────┘
```

---

## Getting Started (Build & Flash)

1. **Install** [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html) (includes GCC ARM toolchain and ST-LINK drivers).
2. **Clone** this repository:
   ```bash
   git clone https://github.com/MdRakibul726/Smart-Fire-Gas-and-Environment-Safety-Monitoring-System-Using-STM32F103C8T6.git
   ```
3. **Import** into STM32CubeIDE: `File` → `Open Projects from File System...` → select the cloned folder.
4. **Connect** the ST-LINK V2 programmer to the Blue Pill SWD header (`PA13 = SWDIO`, `PA14 = SWCLK`, `GND`, `3V3`).
5. **Build** the project using the **Build** button (hammer icon) — generates `.elf` / `.hex` / `.bin` inside `Debug/`.
6. **Flash** via `Run` → `Run As` → `STM32 C/C++ Application` (or `Debug`).
7. **Reset / Power-cycle** the board and verify the boot screen and LED self-test.

---

## Verification & Testing

| Test Case | Procedure | Expected Behavior |
|:---|:---|:---|
| **Power-on self-test** | Apply power / press reset | OLED boot screen (`v1.0`, 3 s) → Red LED ON (0.5 s) → both OFF (0.5 s) → Green LED ON |
| **Safe baseline** | Keep all sensors clear | Green LED ON, buzzer OFF, OLED shows live `Dist`, `Temp`, `Hum`, `F`, and `System: SAFE` |
| **Flame trigger** | Briefly bring a lit flame near sensor (safely) | Red LED ON, buzzer ON, OLED shows `!! FIRE !!` / `EVACUATE!` |
| **Gas trigger** | Expose MQ-2 to unlit lighter gas or alcohol swab | Red LED ON, buzzer ON, OLED shows `GAS LEAK!` / `DETECTED!` |
| **Obstacle trigger** | Place an object `< 50 cm` from HC-SR04 | Red LED ON, buzzer ON, OLED shows `OBSTACLE!` with live distance and `Fire/Gas: OK` |
| **Env. accuracy** | Compare with a reference thermo-hygrometer | Within DHT11 rated tolerance (`±2 °C`, `±5% RH`) |

---

## Troubleshooting

| Symptom | Likely Cause | Resolution |
|:---|:---|:---|
| **OLED stays blank** | Incorrect I2C wiring, missing pull-ups, or address mismatch | Verify `PB6 = SCL`, `PB7 = SDA`, `3V3`/`GND`, and address `0x78` (7-bit `0x3C`) in [`Core/Inc/ssd1306.h`](Core/Inc/ssd1306.h). |
| **DHT11 reads `--.-`** | Wiring/pull-up issue or bad checksum | Check `PB9` and add a 4.7 kΩ–10 kΩ pull-up resistor if your breakout omits one. Firmware polls DHT11 every **1.5 s** and falls back to `--.-` on timeout, checksum mismatch, or out-of-range bytes. |
| **Distance stuck at `---cm` or `0`** | Swapped `TRIG`/`ECHO`, loose wire, or 5 V echo level | Confirm `PA9 = TRIG`, `PA8 = ECHO`, and add a resistor divider if powering HC-SR04 at 5 V. |
| **Flame/Gas always active** | Potentiometer threshold set too sensitive | Turn the onboard trimmer potentiometer to raise the trigger threshold; let MQ-2 warm up 1–2 min. |
| **Flame/Gas never triggers** | Threshold too low or `AO` wired instead of `DO` | Adjust potentiometer and verify `DO` (not `AO`) connects to `PB0` / `PB1`. |
| **ST-LINK cannot connect** | SWD wiring or missing USB driver | Recheck `PA13`/`PA14`/`GND`/`3V3`, hold RESET while connecting if needed, and verify ST-LINK driver installation. |

---

## Roadmap

- [ ] Add a **Yellow warning LED** (e.g., on `PB10`) to realize the full 3-tier `SAFE` / `WARNING` / `CRITICAL` scheme from the proposal.
- [ ] Read **MQ-2 analog (`AO`)** via `ADC1` for quantitative gas-concentration thresholds (ppm estimation / multi-level alerts).
- [ ] Add **wireless telemetry or data logging** (UART, Bluetooth, or ESP8266/ESP32 Wi-Fi bridge).
- [ ] Add a **physical mute / acknowledge button** to silence the buzzer temporarily.
- [x] Sync `PB1`, `PA8` pull-down, and `PA10` initial state into `331.ioc` so CubeMX regeneration is clean.
- [ ] Add **regulated battery power** support for standalone portable deployment.

---

## Documentation & Credits

- **Project Proposal:** [`Smart_Fire_Gas_Environment_Safety_Monitoring_System_Project_Proposal_.pdf`](Smart_Fire_Gas_Environment_Safety_Monitoring_System_Project_Proposal_.pdf)
- **Firmware Entry Point:** [`Core/Src/main.c`](Core/Src/main.c)
- **Academic Context:** Developed for **CSE331L — Microprocessor Interfacing & Embedded Systems Lab**, Department of ECE, North South University (**Summer 2026**, Section 08, Group 10), for academic and educational use.
- **Third-Party Libraries:**
  - STM32F1xx HAL & CMSIS drivers — STMicroelectronics.
  - SSD1306 OLED & font driver ([`ssd1306.h`](Core/Inc/ssd1306.h) / [`ssd1306.c`](Core/Src/ssd1306.c)) — originally by Tilen Majerle and modified for STM32F1 by Alexander Lutsai (GPLv3).
