# Adaptive Frequency-Based Priority Load Shedding for Industrial Power Systems

[![Platform](https://img.shields.io/badge/MCU-ESP32%20DevKit%20V1%20%7C%208086%20ALP-00979D.svg)](#3-circuit-diagram--hardware-design)
[![Isolation](https://img.shields.io/badge/Isolation-H11D1%205.3kV%20RMS-orange.svg)](#3-circuit-diagram--hardware-design)
[![Telemetry](https://img.shields.io/badge/Telemetry-SSD1306%20OLED%20%2B%20Python%20UART-green.svg)](#6-experimental-outputs--results)

An autonomous **Dual-Microprocessor Adaptive Under-Frequency Load Shedding (AUFLS)** testbed integrating an **H11D1 opto-isolated zero-crossing detection circuit**, dual **ESP32 DevKit V1** microcontrollers (grid disturbance synthesizer + supervisory controller), an **8086 Assembly Language Program (ALP)** interfaced with **8255 PPI** and **8253 PIT**, a **4-channel opto-isolated relay array**, **SSD1306 OLED** diagnostics, and a **Python UART telemetry ground station**.

> **Full Project Report:** [docs/Adaptive_Frequency_Load_Shedding_Comprehensive_Report.pdf](docs/Adaptive_Frequency_Load_Shedding_Comprehensive_Report.pdf)

---

## Table of Contents

1. [What We Tried to Establish (Motivation & Problem)](#1-what-we-tried-to-establish-motivation--problem)
2. [What We Built (System Architecture & Block Diagram)](#2-what-we-built-system-architecture--block-diagram)
3. [Circuit Diagram & Hardware Design](#3-circuit-diagram--hardware-design)
4. [Adaptive Algorithm & Flowchart](#4-adaptive-algorithm--flowchart)
5. [Repository Structure & Source Code](#5-repository-structure--source-code)
6. [Experimental Outputs & Results](#6-experimental-outputs--results)
7. [How It Is Useful (Industrial & Practical Impact)](#7-how-it-is-useful-industrial--practical-impact)
8. [Getting Started](#8-getting-started)

---

## 1. What We Tried to Establish (Motivation & Problem)

Electrical power networks maintain a nominal frequency of **50.00 Hz** when active power generation $P_m(t)$ balances total electrical demand $P_e(t)$ and losses. When a generator trips or a large industrial load surges ($\Delta P = P_m - P_e < 0$), synchronous rotor kinetic energy is drawn down according to the **Power System Swing Equation**:

$$2H \cdot \frac{df}{dt} = \frac{P_m - P_e}{S_{\text{base}}} = \Delta P_{\text{pu}}, \qquad \text{ROCOF} = \left.\frac{df}{dt}\right|_{t=0^+} = \frac{f_0 \cdot \Delta P}{2 \cdot H \cdot S_{\text{base}}}$$

Conventional static Under-Frequency Load Shedding (**ANSI 81U**) relays rely on fixed frequency thresholds and intentional **150–300 ms** definite-time delays. In modern low-inertia grids, this causes three critical vulnerabilities:
1. **Definite-Time Blindness:** Under steep Rate of Change of Frequency ($\text{ROCOF} < -1.5\text{ Hz/s}$), frequency drops $0.3\text{–}0.5\text{ Hz}$ during the fixed relay delay alone, risking cascading blackouts (such as the July 2012 India blackout and August 2019 UK National Grid event).
2. **Over-Shedding:** Rigid feeder blocks shed excess demand during mild contingencies, causing unnecessary factory shutdowns and over-frequency swings.
3. **Indiscriminate Tripping:** Conventional relays disconnect entire feeders without distinguishing between deferrable utilities and critical production machinery.

### Engineering Objectives Established
- **Sub-Cycle Zero-Crossing Frequency Sensing:** Continuously measure grid frequency ($47.00\text{–}50.00\text{ Hz}$) with sub-millihertz resolution and $< 2.0\text{ }\mu\text{s}$ edge-capture jitter.
- **Real-Time Discrete ROCOF Estimation:** Compute $\frac{df}{dt}$ over a **100 ms sliding observation window** using a **5-tap moving median filter** to anticipate disturbance severity before deep frequency nadir occurs.
- **3-Tier Priority Shedding + Hard-Locked Critical Feeder:** Stage shedding across non-critical, semi-critical, and emergency auxiliary loads while keeping the **Critical Production Feeder 100% hard-locked online**.
- **5.3 kV Galvanic Optical Isolation:** Isolate the disturbance source from the 3.3 V supervisory MCU using an **H11D1** optocoupler.
- **Anti-Chattering Hysteresis Restoration:** Enforce a **15.0-second** lockout requiring $f \ge 49.80\text{ Hz}$ and $\frac{df}{dt} \ge 0\text{ Hz/s}$ prior to sequential load restoration.
- **Dual-Layer Telemetry & 8086 Microprocessor Integration:** Provide local **SSD1306 OLED** diagnostics, **115,200 bps UART** Python CSV logging, and an **8086 Assembly (8255 PPI / 8253 PIT)** controller implementation.

---

## 2. What We Built (System Architecture & Block Diagram)

The prototype is partitioned into five integrated subsystems:
1. **Grid Disturbance Emulation Subsystem:** **ESP32 #1** reads a precision **$10\text{ k}\Omega$ rotary potentiometer** on `ADC1_CH6` (`GPIO 34`) and synthesizes a variable $47.00\text{–}50.00\text{ Hz}$ square wave on `GPIO 25`.
2. **Galvanic Optical Isolation Stage:** An **H11D1 phototransistor optocoupler** ($5,300\text{ V RMS}$ isolation, $V_{\text{CEO}} = 300\text{ V DC}$) driven via a $330\text{ }\Omega$ input resistor and $4.7\text{ k}\Omega$ collector pull-up delivers a clean $3.3\text{ V}$ CMOS signal.
3. **Core Supervisory Intelligence (ESP32 #2):** Dual-core FreeRTOS partitioning—`GPIO 18` falling-edge ISR captures 1 MHz timer ticks ($\Delta t$ in $\mu\text{s}$), filters frequency, evaluates ROCOF, and executes composite trip logic.
4. **Staged Relay Actuation & Industrial Load Hierarchy:**
   - **Stage 1 — Non-Critical Deferrable (`GPIO 26`, Relay 1):** 12 V 21 W Lamp / HVAC & heating emulator
   - **Stage 2 — Semi-Critical Flexible (`GPIO 27`, Relay 2):** 12 V DC Shunt Motor / cooling pump emulator
   - **Stage 3 — Emergency Auxiliary (`GPIO 14`, Relay 3):** $50\text{ }\Omega$ 50 W Ceramic Resistor Bank
   - **Critical Production Feeder (Hardwired 100% Online):** 12 V Industrial DC Motor with Flywheel (zero relay contacts in its supply path)
5. **Real-Time Telemetry & Supervisory Ground Station:** Local **128x64 I2C SSD1306 OLED** (`GPIO 21`/`22`, 400 kHz) + **115,200 bps UART** streaming `$UFLS` telemetry frames to a **Python CSV logger**.

### System Architecture

```mermaid
flowchart LR
    A["Grid Synthesizer<br/>ESP32 #1 + 10k Pot<br/>47.00 - 50.00 Hz"] -->|"GPIO 25 -> 330R"| B["H11D1 Optocoupler<br/>5.3 kV RMS Isolation<br/>4.7k Pull-Up"]
    B -->|"GPIO 18 Falling-Edge ISR"| C["Supervisory Controller<br/>ESP32 #2 Dual-Core<br/>1 MHz Timer + ROCOF"]
    C -->|"GPIO 26, 27, 14"| D["4-Ch 5V Relay Module<br/>Active-LOW Opto-Isolated"]
    D --> E1["Stage 1: Deferrable<br/>12V 21W Lamp / HVAC"]
    D --> E2["Stage 2: Semi-Critical<br/>12V DC Cooling Pump"]
    D --> E3["Stage 3: Auxiliary<br/>50 Ohm 50W Resistor Bank"]
    P["12V 5A DC Supply<br/>+ LM2596 5V/3.3V"] -->|"Hard-Locked Bus"| E4["CRITICAL FEEDER<br/>12V Industrial DC Motor<br/>100% Online"]
    P --> D
    C <-->|"I2C 400 kHz"| F["SSD1306 128x64 OLED<br/>+ Red/Green LEDs"]
    C -->|"UART 115,200 bps"| G["Python Ground Station<br/>Live Console + CSV Log"]
```

---

## 3. Circuit Diagram & Hardware Design

![Complete Interconnection Schematic Circuit Diagram](docs/images/circuit_diagram.png)

### Pin-to-Pin Interfacing Matrix

| Peripheral Unit | Device Pin | MCU / Rail | Bus / Signal Type | Function |
| :--- | :--- | :--- | :--- | :--- |
| **H11D1 Optocoupler** | Anode (Pin 1) | `GPIO 25` (ESP32 #1) | Digital PWM Output | Synthetic grid square wave via $330\text{ }\Omega$ |
| **H11D1 Optocoupler** | Cathode (Pin 2) | `GND` (ESP32 #1) | Ground Return | Disturbance generator reference ground |
| **H11D1 Optocoupler** | Collector (Pin 5) | `GPIO 18` (ESP32 #2) | Digital Input (ISR) | Zero-crossing capture via $4.7\text{ k}\Omega$ pull-up |
| **H11D1 Optocoupler** | Emitter (Pin 4) | `GND` (ESP32 #2) | Ground Return | Supervisory controller signal ground |
| **10 kΩ Potentiometer** | Wiper | `GPIO 34` (ESP32 #1) | Analog Input (`ADC1_CH6`) | Manual grid frequency disturbance dial |
| **SSD1306 OLED** | `SDA` / `SCL` | `GPIO 21` / `GPIO 22` (ESP32 #2) | I2C (400 kHz) | Local real-time telemetry display |
| **SSD1306 OLED** | `VCC` / `GND` | `3.3V` / `GND` Rail | DC Power | Display logic supply |
| **4-Ch Relay Module** | `IN1` (Stage 1) | `GPIO 26` (ESP32 #2) | Active-LOW Output | Stage 1 Non-Critical load trip |
| **4-Ch Relay Module** | `IN2` (Stage 2) | `GPIO 27` (ESP32 #2) | Active-LOW Output | Stage 2 Semi-Critical load trip |
| **4-Ch Relay Module** | `IN3` (Stage 3) | `GPIO 14` (ESP32 #2) | Active-LOW Output | Stage 3 Emergency Auxiliary load trip |
| **4-Ch Relay Module** | `VCC` / `GND` | `5.0V` / `GND` Rails | DC Power | Relay coil excitation supply |
| **Status LED Array** | Red LEDs 1–3 | `GPIO 32`, `33`, `15` (ESP32 #2) | Digital Outputs | Visual trip indicators (Stages 1, 2, 3) |
| **Status LED Array** | Green LED | Hardwired `VCC` | Power Rail Indicator | Confirms Critical Feeder 100% online |
| **Critical Feeder** | Direct Anode | Hard-Locked Power Bus | Hardwired Rail | Permanently energized continuous DC motor |

### Hardware Bill of Materials (BOM)

| Item | Component | Key Specifications | Qty |
| :--- | :--- | :--- | :---: |
| 1 | ESP32 DevKit V1 (Supervisory Core) | Xtensa Dual-Core LX6 @ 240 MHz, 520 KB SRAM, 4 MB Flash | 1 |
| 2 | ESP32 DevKit V1 (Disturbance Synthesizer) | Xtensa Dual-Core LX6 @ 240 MHz, 12-bit ADC, Hardware PWM | 1 |
| 3 | H11D1 Optocoupler IC | 5.3 kV RMS galvanic isolation, $V_{\text{CEO}} = 300\text{ V}$ | 1 |
| 4 | 4-Channel 5 V Relay Module | Songle SRD-05VDC-SL-C, 10 A @ 250 VAC / 30 VDC, opto-isolated | 1 |
| 5 | SSD1306 OLED Display | 0.96" Monochrome 128x64, I2C @ 400 kHz, 3.3 V | 1 |
| 6 | 10 kΩ Precision Potentiometer | Multi-turn cermet trimmer, linear taper | 1 |
| 7 | Physical Load Feeder Emulators | 12 V DC Shunt Motor, 12 V 21 W Lamp, $50\text{ }\Omega$ 50 W Resistor Bank | 3 |
| 8 | Critical Feeder Motor Emulator | 12 V Industrial DC Motor with Flywheel | 1 |
| 9 | LM2596 DC-DC Buck Regulator | 12 V DC input, regulated 5.0 V / 3.3 V output @ 3 A max | 1 |
| 10 | Driver BJTs & Flyback Diodes | 2N2222 NPN Transistors, 1N4007 Diodes (1 A, 1000 V PIV) | 4 |
| 11 | Prototyping & Wiring Harness | FR4 Breadboards, 22 AWG Jumpers, Screw Terminal Blocks | 1 |

---

## 4. Adaptive Algorithm & Flowchart

Each priority tier evaluates a **composite Boolean trip criterion** combining static frequency thresholds with dynamic ROCOF awareness:

$$\Psi_{\text{stage}}(k) = \left[f[k] \le f_{\text{threshold}}\right] \;\lor\; \left[\left(\frac{df}{dt}\right)[k] < \text{ROCOF}_{\text{threshold}}\right]$$

- **Stage 1 (Non-Critical Deferrable):** $f \le 49.50\text{ Hz}$ OR $\text{ROCOF} < -0.50\text{ Hz/s}$
- **Stage 2 (Semi-Critical Flexible):** $f \le 49.00\text{ Hz}$ OR $\text{ROCOF} < -1.00\text{ Hz/s}$
- **Stage 3 (Emergency Auxiliary):** $f \le 48.50\text{ Hz}$ OR $\text{ROCOF} < -1.50\text{ Hz/s}$
- **Critical Production Feeder:** Permanently locked **100% ONLINE**
- **Hysteresis Restoration:** Requires $f \ge 49.80\text{ Hz}$ AND $\text{ROCOF} \ge 0.00\text{ Hz/s}$ sustained for **15.0 seconds** before reclosing loads sequentially (`Stage 3 -> Stage 2 -> Stage 1`), preventing contactor chattering and cold-load inrush.

### Closed-Loop Firmware & Adaptive Shedding Workflow

```mermaid
flowchart TD
    S(["START / POWER-ON"]) --> I["Initialize 240 MHz Clock, Relays HIGH,<br/>GPIO 18 Falling-Edge ISR, OLED & UART"]
    I --> C["Zero-Crossing Capture (ISR)<br/>dt = t_now - t_last (us)<br/>f = 1,000,000 / dt"]
    C --> F["5-Tap Moving Median Filter<br/>+ 100 ms Sliding-Window ROCOF (df/dt)"]
    F --> D3{"f <= 48.50 Hz OR<br/>df/dt < -1.50 Hz/s?"}
    D3 -- "Yes" --> T3["Trip Stages 1, 2 & 3<br/>(Relays 1-3 OPEN in 8.4 ms)"]
    D3 -- "No" --> D2{"f <= 49.00 Hz OR<br/>df/dt < -1.00 Hz/s?"}
    D2 -- "Yes" --> T2["Trip Stages 1 & 2<br/>(Relays 1-2 OPEN in 12.6 ms)"]
    D2 -- "No" --> D1{"f <= 49.50 Hz OR<br/>df/dt < -0.50 Hz/s?"}
    D1 -- "Yes" --> T1["Trip Stage 1<br/>(Relay 1 OPEN in 18.2 ms)"]
    D1 -- "No" --> R{"f >= 49.80 Hz AND<br/>df/dt >= 0.00 Hz/s?"}
    R -- "Sustained > 15.0 s" --> REST["Sequential Restoration<br/>Reclose Stage 3 -> 2 -> 1"]
    R -- "No / Timing" --> TEL
    T3 --> TEL["Critical Feeder Hard-Locked 100% ONLINE<br/>Refresh SSD1306 OLED & Stream $UFLS UART"]
    T2 --> TEL
    T1 --> TEL
    REST --> TEL
    TEL --> C
```

### Multi-Stage Priority Decision Matrix

| State | Frequency Condition ($f$) | ROCOF Condition ($df/dt$) | Relay Status | Feeder / Operational Status |
| :--- | :--- | :--- | :--- | :--- |
| **S0 (Nominal)** | $49.80 \le f \le 50.20\text{ Hz}$ | $\|df/dt\| < 0.10\text{ Hz/s}$ | Relays 1, 2, 3 CLOSED | All Feeders 100% ONLINE |
| **S1 (Mild Drift)** | $49.50 < f < 49.80\text{ Hz}$ | $-0.50 \le df/dt < -0.10\text{ Hz/s}$ | Relays 1, 2, 3 CLOSED | All Feeders ONLINE (Thresholds Armed) |
| **S2 (Stage 1 Trip)** | $f \le 49.50\text{ Hz}$ | $df/dt < -0.50\text{ Hz/s}$ | Relay 1 OPEN; 2, 3 CLOSED | Stage 1 SHED; S2, S3, Crit ONLINE |
| **S3 (Stage 2 Trip)** | $f \le 49.00\text{ Hz}$ | $df/dt < -1.00\text{ Hz/s}$ | Relays 1 & 2 OPEN; 3 CLOSED | Stages 1 & 2 SHED; S3 & Crit ONLINE |
| **S4 (Stage 3 Trip)** | $f \le 48.50\text{ Hz}$ | $df/dt < -1.50\text{ Hz/s}$ | Relays 1, 2, 3 OPEN | Stages 1, 2, 3 SHED; CRITICAL PROTECTED |
| **S5 (Emergency Trip)** | $f > 49.00\text{ Hz}$ (Severe) | $df/dt < -1.80\text{ Hz/s}$ | Instantaneous Relays 1–3 OPEN | Predictive Emergency Trip; Critical Protected |
| **S6 (Stabilization)** | $f \ge 49.80\text{ Hz}$ | $df/dt \ge 0.00\text{ Hz/s}$ | Maintains Tripped States | Anti-Chattering Timer Running (15.0 s Lock) |
| **S7 (Restoration)** | $f \ge 49.80\text{ Hz}$ ($t > 15\text{ s}$) | Steady state | Sequential Reclosing | Full Nominal Operation Restored |

---

## 5. Repository Structure & Source Code

```text
adaptive-frequency-load-shedding/
├── README.md
├── .gitignore
├── docs/
│   ├── Adaptive_Frequency_Load_Shedding_Comprehensive_Report.pdf
│   └── images/
│       ├── block_diagram.png
│       ├── circuit_diagram.png
│       ├── flowchart.png
│       ├── results_graph.png
│       ├── oled_screenshot.png
│       └── terminal_screenshot.png
├── firmware/
│   ├── esp32_supervisory/
│   │   └── esp32_supervisory.ino      # Listing 7.3: ESP32 Embedded C++ Production Firmware
│   └── 8086_alp/
│       └── ufls_8086_controller.asm   # Listing 7.2: 8086 ALP (8255 PPI / 8253 PIT)
└── software/
    └── ground_station/
        ├── ground_station_logger.py   # Listing 7.1: Python UART Telemetry & CSV Logger
        └── requirements.txt
```

- **ESP32 Supervisory Firmware** ([`firmware/esp32_supervisory/esp32_supervisory.ino`](firmware/esp32_supervisory/esp32_supervisory.ino)): Hardware falling-edge ISR (`opto_zero_crossing_isr`), 5-point moving median filter, 100 ms sliding-window ROCOF calculation, composite 3-stage shedding, 15 s hysteresis restoration, SSD1306 I2C OLED rendering, and `$UFLS` UART streaming.
- **8086 Assembly Language Program** ([`firmware/8086_alp/ufls_8086_controller.asm`](firmware/8086_alp/ufls_8086_controller.asm)): Port-mapped I/O via 8255 PPI (`PORT_A` scaled frequency, `PORT_B` signed ROCOF, `PORT_C` relay control word with Bit 3 Critical Feeder hard-lock `OR CURR_RELAY, 08H`).
- **Python Ground Station Logger** ([`software/ground_station/ground_station_logger.py`](software/ground_station/ground_station_logger.py)): Connects over UART (`115200` baud), parses `$UFLS` frames, prints live status/alerts, and logs timestamped telemetry to CSV.

---

## 6. Experimental Outputs & Results

Across **100+ simulated contingency test runs** (synthetic decay rates from $-0.10\text{ Hz/s}$ to $-2.50\text{ Hz/s}$):

### Dynamic Frequency Trajectory & Staged Shedding Response
During a simulated **25% active power deficit**, Stage 1 sheds in **18.2 ms** upon crossing $49.50\text{ Hz}$ at $-0.85\text{ Hz/s}$, Stage 2 sheds in **12.6 ms** at $49.00\text{ Hz}$, arresting the frequency decline at a nadir of **$48.35\text{ Hz}$** while the **Critical Feeder stays flat at 100% online availability**.

![Dynamic System Frequency and Staged Feeder Actuation Waveforms](docs/images/results_graph.png)

### Local OLED & Remote Python Telemetry Outputs

| SSD1306 0.96" OLED Telemetry | Python Supervisory Ground Station Console |
| :---: | :---: |
| ![SSD1306 OLED Output](docs/images/oled_screenshot.png) | ![Python Ground Station Console](docs/images/terminal_screenshot.png) |

### Quantitative Performance Compliance Matrix

| Operating Metric / Parameter | Measured Value | Target Specification | Status |
| :--- | :--- | :--- | :--- |
| Steady-State Frequency Accuracy | **49.998 Hz ($\pm 0.005\text{ Hz}$ error)** | $< 0.020\text{ Hz}$ Max Error | Exceeds Spec |
| Zero-Crossing Edge-Capture Jitter | **1.84 µs** | $< 10.0\text{ }\mu\text{s}$ | High Precision |
| Electronic Decision Latency (Pre-Relay) | **< 15 µs** (12.1 µs logic + opto) | Sub-millisecond | 10,000x faster than legacy |
| Stage 1 Shedding Latency ($\text{ROCOF} < -0.50\text{ Hz/s}$) | **18.2 ms** | $< 30.0\text{ ms}$ | Sub-Cycle Trip |
| Stage 2 Shedding Latency ($f \le 49.00\text{ Hz}$) | **12.6 ms** | $< 25.0\text{ ms}$ | High Speed |
| Stage 3 Emergency Latency ($\text{ROCOF} < -1.50\text{ Hz/s}$) | **8.4 ms** | $< 15.0\text{ ms}$ | Ultra-Fast |
| Galvanic Optical Isolation | **5,300 V RMS** (1 min rating) | $> 2,500\text{ V RMS}$ | Galvanic Safe |
| SSD1306 OLED Refresh Rate | **20.0 Hz** (50 ms interval) | $\ge 10.0\text{ Hz}$ | Fluid Graphics |
| UART Telemetry Packet Loss (115,200 bps) | **0.00%** (0 lost / 10k frames) | $< 0.05\%$ Loss | Lossless Stream |
| Protected Critical Feeder Availability | **100.00%** (0.0 ms disruption) | 100.00% Mandatory | Zero Downtime |
| Anti-Chattering Hysteresis Precision | **15.02 s** | $15.00 \pm 0.50\text{ s}$ | Deadband Stable |
| Over-Shedding Prevention Rate | **42.8% reduction** vs. static UFLS | $> 30.0\%$ reduction | Highly Efficient |
| Arresting Time Advantage vs. ANSI 81U | **140 ms faster** response | — | Prevents deep nadir |

---

## 7. How It Is Useful (Industrial & Practical Impact)

- **Protects Continuous Industrial Manufacturing:** Hard-locked priority segregation keeps high-value CNC lines, SCADA servers, cleanroom HVAC, and continuous process motors running uninterrupted while shedding only deferrable loads (heating, peripheral lighting, auxiliary banks).
- **Supports Low-Inertia Renewable Grids:** As solar PV and wind inverters displace synchronous spinning inertia ($H$ drops), ROCOF rises sharply. Predictive $\frac{df}{dt}$ tripping arrests frequency collapse **140 ms faster** than conventional ANSI 81U definite-time relays.
- **Prevents Over-Shedding & Contactor Damage:** Adaptive tiered shedding cuts unnecessary load disconnection by **42.8%**, and the 15 s dual-variable hysteresis lockout prevents mechanical contactor chattering and cold-load inrush surges.
- **Dramatic Cost Reduction:** Prototype hardware cost is **under \$45** (and **under \$150** for an industrial-scaled board) compared to **>\$3,500 per feeder bay** for proprietary commercial ANSI 81U relays, making distributed protection viable for industrial microgrids and captive power plants.
- **Sustainability Alignment:** Supports **UN SDG 7** (Affordable and Clean Energy), **SDG 9** (Industry, Innovation, and Infrastructure), and **SDG 12** (Responsible Consumption and Production).

---

## 8. Getting Started

### ESP32 Supervisory Firmware
1. Open [`firmware/esp32_supervisory/esp32_supervisory.ino`](firmware/esp32_supervisory/esp32_supervisory.ino) in Arduino IDE (or PlatformIO).
2. Install required libraries: `Adafruit GFX Library` and `Adafruit SSD1306`.
3. Select board **ESP32 Dev Module** and flash to the supervisory ESP32 (#2).

### Python Ground Station Telemetry Logger
```bash
cd software/ground_station
pip install -r requirements.txt
python ground_station_logger.py --port COM4 --baud 115200
```
Logs are saved automatically to `./telemetry_logs/ufls_telemetry_<timestamp>.csv`.

### 8086 Assembly Language Program
Assemble and simulate [`firmware/8086_alp/ufls_8086_controller.asm`](firmware/8086_alp/ufls_8086_controller.asm) using MASM/TASM or `emu8086` with virtual 8255 PPI ports `0F0H`–`0F6H`.
