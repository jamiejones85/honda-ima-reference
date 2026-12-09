# Honda IMA Firmware & CAN Reference (CR-Z Lithium, CR-Z NiMH, Insight)

This document consolidates the firmware reverse-engineering findings from decrypted OEM firmware images (not included in this repository), unpacked using a Python 3 port of [jpancotti/rwd-xray](https://github.com/jpancotti/rwd-xray).

> [!NOTE]
> All values, ROM addresses, table dimensions, CAN IDs, DLCs, and checksum rules below were observed directly in the decrypted binaries. Scaling factors (e.g., `10 W/LSB`, `0.05 V/LSB`, `Q5 = 1/32 A/LSB`) are cross-verified across matching physical tables across platforms; unlabelled internal RAM flags/bytes are explicitly marked as unlabelled rather than inferred.

---

## 1. Firmware Inventory & ECU Architectures

All 37 `.rwd`/`.RWD` files use Honda `0x5A` (`Z`) container format, decrypt with `(((i ^ k2) - k0) + k1) & 0xFF`, and every decrypted `.bin` passes the 8-bit sum-to-zero check (`sum(bytes) & 0xFF == 0x00`).

| Group | Part Number | ECU Role (`CAN Addr`) | CPU Architecture | Key | Size (Load Base) | Notes / Calibration Span |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **CR-Z Lithium** | `1K001-RTW-A220` (6MT) | DMCM (`0x04`) | Renesas V850 (LE) | `0x123456` | `0x6c000` (442,368 B, `0x10000`) | `0x18800..0x27680` |
| **CR-Z Lithium** | `1K001-RTW-A720` (CVT) | DMCM (`0x04`) | Renesas V850 (LE) | `0x123456` | `0x6c000` (442,368 B, `0x10000`) | `0x18800..0x27680` |
| **CR-Z Lithium** | `1K101-RTW-A230` (6MT) | BECM (`0x03`) | Renesas V850 (LE) | `0x234567` | `0x70000` (458,752 B, `0x10000`) | `0x10200..0x13340` |
| **CR-Z Lithium** | `1K101-RTW-A730` (CVT) | BECM (`0x03`) | Renesas V850 (LE) | `0x234567` | `0x70000` (458,752 B, `0x10000`) | `0x10200..0x13340` |
| **CR-Z NiMH** | `1K001-RTW-A110` | DMCM (`0x04`) | Renesas V850 (LE) | `0x011223` | `0x6c000` (442,368 B, `0x10000`) | `0x18800..0x26680` |
| **CR-Z NiMH** | `1K001-RTW-J120` | DMCM (`0x04`) | Renesas V850 (LE) | `0x234567` | `0x6c000` (442,368 B, `0x10000`) | `0x18800..0x26680` |
| **CR-Z NiMH** | `1K101-RTW-A040`/`A120`/`A540`/`A620`/`J110` | BECM (`0x03`) | Renesas M32R (BE) | varies | `0x50000` (327,680 B, `0x10000`) | `0x10400..0x15527` |
| **Insight** | `1K001-RBJ-A040`/`A530`/`J540` | DMCM (`0x04`) | Renesas V850 (LE) | varies | `0x6c000` (442,368 B, `0x10000`) | `0x18800..0x26500` |
| **Insight** | `1K101-RBJ-A060`/`A550`/`A620`/`J550` | BECM (`0x03`) | Renesas M32R (BE) | varies | `0x50000` (327,680 B, `0x10000`) | `0x10400..0x15527` |
| **Insight PCM (1 MB)** | `37805-RBJ-3090`/`4050`/`A560`/`L560`, `A430`/`T520`, `L440` | ECM/PCM (`0x11`) | Renesas SH-2E (`SH7058` BE) | `0x2a6cd7` | `0xf8000` (1,015,808 B, `0x8000`) | HCAN2 `0xFFFFD000` / `0xFFFFD800` |
| **Insight PCM (2 MB)** | `37805-RBJ-A030`/`T030`, `A120`/`P130`/`Q120`, `L040`/`L130` | PCM (`0x0E`, `PCM -PowertrainCtrl`) | Renesas SH-2A (`SH7059`/`SH725xx` BE) | `0x2a6cd7` | `0x1f0000` (2,031,616 B, `0x10000`) | HCAN2 `0xFFFFC000` / `0xFFFFC800` |
| **Insight CVT (512 KB)** | `37806-RBJ-3090`/`A560`, `A430`/`A670`/`T530` | CVT TCM (`0x1D`) | Renesas SH-2E (`SH7055` BE) | `0x2a6cd7` | `0x78000` (491,520 B, `0x8000`) | Calibration variants differ by 8–16 B within sibling pairs |

> [!TIP]
> On M32R NiMH/Insight BECM (`1K101-RTW-A040` vs. `1K101-RBJ-A550`), the code section (`0x15528..0x60000`) is byte-for-byte identical; only 401 calibration bytes differ.

---

## 2. Motor Control Parameters (`1K001` — DMCM)

### 2.1 Operating Envelope (Voltage & Speed)
| Parameter | CR-Z Lithium (`A220`/`A720`) | CR-Z NiMH (`A110`) & Insight (`A040`) |
| :--- | :--- | :--- |
| **DC Bus Voltage Breakpoints** (`0.05 V/LSB`) | **108.0 V / 144.0 V / 172.0 V** (`2160 / 2880 / 3440`) | **84.0 V / 95.0 V / 111.7 V / 134.4 V** (`1680 / 1900 / 2234 / 2688`) |
| **Field-Weakening Voltage Axis** (`0.01 V/LSB`) | **50.0 – 250.0 V** (`[50, 108, 144, 172, 200, 250] V`) | **0.0 – 170.0 V** (`[0, 50, 84, 111.7, 134.4, 170] V`) |
| **RPM Range (Assist / Regen)** | **90 – 7000 RPM** / **500 – 7500 RPM** | **90 – 6300 RPM** / **500 – 6300 RPM** |

### 2.2 Assist & Regen Power Limits vs. RPM & Bus Voltage
* **CR-Z Lithium** (`1K001-RTW-A220-M1` 6MT & `1K001-RTW-A720-M1` CVT, `10 W/LSB`):
  * **Assist Limit (`0x1a30c`, 16×6)**:
    * **108.0 V**: `0.94 kW` (90 RPM) → **11.09 kW peak** (1500 RPM) → `8.71 kW` (7000 RPM).
    * **144.0–172.0 V**: `0.94 kW` (90 RPM) → `4.97 kW` (500 RPM) → `9.22 kW` (1000 RPM) → **15.24 kW peak** (2000 RPM) → `12.25 kW` (7000 RPM).
  * **Regen Limit (`0x1a320`, 16×6)** — *the only calibration table that differs between 6MT (`A220`) and CVT (`A720`)*:
    * **108.0 V**: peaks at **−10.09 kW** (2000 RPM) → `−5.95 kW` (7000–7500 RPM).
    * **144.0–172.0 V**: peaks at **−13.59 kW** (1500–2500 RPM) → `−5.95 kW` (7000–7500 RPM).
    * **Low-RPM cut**: 6MT (`A220`) restricts regen to `−0.34 kW` (500–650 RPM) and `−4.00 kW` (850 RPM); CVT (`A720`) holds `−5.24 kW` (500 RPM) and `−11.40 kW` (1250 RPM).
* **CR-Z NiMH** (`1K001-RTW-A110-M1`) & **Insight** (`1K001-RBJ-A040-M1`, `1 W/LSB`):
  * **Assist Limit (`0x18bf4` CR-Z / `0x18ae8` Insight, 16×6)**: **8.31 kW peak** @ 84.0 V (1500 RPM); **10.00 kW peak** @ 111.7–134.4 V (1500–3000 RPM), tapering to `6.76 kW` at 6300 RPM.
  * **Regen Limit (`0x18c08` CR-Z / `0x18afc` Insight, 16×6)**: **−10.09 kW peak** @ 84.0 V (2000 RPM); **−14.00 kW peak** @ 134.4 V (1500–2000 RPM), tapering to `−6.47 kW` at 6300 RPM.

### 2.3 FOC Phase Current (`Id`/`Iq`), Torque & Field Weakening
Current axes and LUT outputs scale at **`1/32 A/LSB` (Q5)** (confirmed by the `30×20` loss maps at `0x1e778` stepping in `320` = `10 A` increments up to `290 A` on CR-Z Lithium and `348 A` on CR-Z NiMH at `0x1a114`):
* **MTPA `Id`/`Iq` vs. Torque Maps** (CR-Z Lithium `0x2118c..0x21308`, torque axis `0..140.00 Nm` at `0.01 Nm/LSB`):
  * **Torque clamp**: saturates at **100.00 Nm** (`10000` raw; `105–140 Nm` rows are flat).
  * **Peak Assist Current** (`0x2118c`, `0x21254`): `Id = −95.7 A` (`−3061`), `Iq = +169.8 A` (`+5432`) → **|I| ≈ 194.9 A**.
  * **Peak Regen Current** (`0x211f0`, `0x212b8`): `Id = −78.0 A` (`−2496`), `Iq = −174.7 A` (`−5591`) → **|I| ≈ 191.3 A**.
* **Field-Weakening Current Map** (`0x188a4` CR-Z Lithium / `0x188b0` NiMH, `8×6` RPM × Vbus):
  * CR-Z Lithium: onset above `2000 RPM @ 108 V` (up to `168.8 A` @ 7000 RPM), `3000 RPM @ 144 V` (`139.7 A` @ 7000 RPM), `4000 RPM @ 172 V` (`116.9 A` @ 7000 RPM).
  * CR-Z NiMH / Insight: up to `133.8 A` (`4281/32`) @ 84 V / 6300 RPM.

---

## 3. Battery Voltage, Current & Power Limits (`1K101` — BECM)

### 3.1 CR-Z Lithium (`1K101-RTW-A230` / `A730`, 40S Li-ion)
* **Pack Voltage Scalars (`0.05 V/LSB`)**: **108.0 V** min (`2160` @ `0x12bf6`), **144.0 V** nominal (`2880` @ `0x11abe`), **172.0 V** max (`3440` @ `0x12bfe`).
* **Pack OCV vs. SOC (`0x11280`, `0.05 V/LSB`)**: `105.2 V` (0% SOC) → `142.8 V` (40%) → `153.4 V` (60%) → `168.0 V` (100%).
* **Dynamic Cell Voltage Limits (`0.2 mV/LSB` cell / `21000` = `4.200 V/cell`)**:
  * **Upper Limit (`0x12768`, 16×16 Temp × Charge)**: **4.200 V/cell** (`21000`, `168.0 V` pack) ceiling, tapering to **3.975 V/cell** (`19875`) at `+55°C` / low charge current.
  * **Lower Limit (`0x129ec`, 16×16 Temp × Discharge)**: **2.700 V/cell** (`13500`, `108.0 V` pack) floor, rising up to **3.255 V/cell** (`16275`) at light load / cold temp.
* **Discharge Power Limits (`0x120c0`, `0x120d4`, `0x120e8` — three `16×8` Temp × SOC maps, `10 W/LSB`)**:
  * **Peak**: **22.00 kW** (`2200`) at `25–45°C` and `60–70% SOC` (down to `40% SOC` in short-term map `0x120e8`).
  * **Cutoffs**: `0 kW` at **≤24% SOC**, **≤−30°C**, or **≥60°C**; `2.00 kW` (`0x120c0`/`0x120d4`) or `6.60 kW` (`0x120e8`) at `52–54°C`.
* **Charge (Regen) Power Limits (`0x12490`, `0x124a4`, `0x124b8` — three `16×8` Temp × SOC maps, `10 W/LSB`)**:
  * **Peak**: **−20.00 kW** (`−2000`) at `25–45°C` and `25–40% SOC` (up to `60% SOC` in `0x124b8`).
  * **Cutoffs**: `0 kW` at **≥76% SOC**, **≤−30°C**, or **≥55°C**; `−2.00 kW` at `52–54°C`.
* **Current Axes**: `±200.0 A` (`0x10e16`) and `±150.0 A` I²R thermal table (`0x10ea6`), `0.1 A/LSB`.

### 3.2 CR-Z NiMH & Insight (`1K101-RTW-A040` / `1K101-RBJ-A550`, 84S NiMH)
* **Cell Voltage Limits (`1 mV/cell`)**:
  * **Upper Charge Limits (`0x10694`, `0x106a8`, `0x106f8`, 16×16)**: `1.674–1.777 V/cell` at `0 W` (`140.6–149.3 V` pack), rising to **1.900 V/cell** (`0x106f8`) / **2.000 V/cell** (`0x10694`/`0x106a8`, `168.0 V` pack) under high regen or cold temps.
  * **Lower Discharge Limits (`0x10454`, `0x106bc`, `0x106d0`, 16×16)**: **1.000 V/cell** hard floor (`84.0 V` pack) in `0x106bc`/`0x106d0`, and **1.095 V/cell** (`92.0 V` pack) in `0x10454`.
  * **OCV Curve (`0x140e2`)**: `1.228 – 1.484 V/cell` (`103.2 – 124.7 V` pack).
* **Charge & Discharge Power Limits (`1 W/LSB`)**:
  * **Charge Map vs. Temp & SOC (`0x10400` / `0x10414`, 16×8 — identical on CR-Z NiMH & Insight)**: peaks at **−10.00 kW** (`0x10400`) / **−10.70 kW** (`0x10414`) at `25–45°C` and `≤70% SOC`; `−10.10 kW` at `75% SOC`; `−5.00 kW` at `79% SOC`; **0 W at ≥80% SOC**, **≤−30°C**, or **≥55°C** (`−1.20 kW` at `50–54°C`).
  * **Temp Capability Curves (`0x1058c` charge / `0x10598` discharge)**: Charge `−0.55 kW` (−40°C) → `−2.96 kW` (0°C) → `−6.67 kW` (25°C) → **−12.58 kW** (≥35°C); Discharge `0.67 kW` (−40°C) → `4.85 kW` (0°C) → `13.45 kW` (25°C) → **18.19 kW** (≥35°C).

---

## 4. CAN Bus Message Tables

Both ECUs have two 11-bit CAN controllers: **Bus 0 (`F-CAN`)** for the vehicle powertrain network and **Bus 1 (`I-CAN`)** for the internal IMA hybrid network (ECM ↔ DMCM ↔ BECM).

### 4.1 BECM (`1K101`) Message Table
| Bus | Dir | CAN ID | NiMH / Insight (DLC) | Lithium (DLC) | RX Slot (Li) | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **F-CAN (0)** | **TX** | `0x143` | 4 | — | — | NiMH/Insight BECM F-CAN TX (`0x4c474`) |
| **F-CAN (0)** | **TX** | `0x166` | 4 | — | — | NiMH/Insight BECM F-CAN TX (`0x4c460`) |
| **F-CAN (0)** | **TX** | `0x1E2` | — | **4** | — | **Lithium-only** F-CAN TX (`0x28e42`) |
| **F-CAN (0)** | **TX** | `0x38A` | — | **4** | — | **Lithium-only** F-CAN TX (`0x28e72`) |
| **F-CAN (0)** | **TX** | `0x53E` | — | **5** | — | **Lithium-only** F-CAN TX (`0x28e5a`) |
| **F-CAN (0)** | **TX** | `0x7A1` | 8 | 8 | — | Telemetry / calibration TX |
| **F-CAN (0)** | **RX** | `0x158` | 8 | 8 | 1 | Vehicle / wheel speed |
| **F-CAN (0)** | **RX** | `0x191` | 7 | 7 | 2 | Transmission / gear |
| **F-CAN (0)** | **RX** | `0x21E` | 7 | 7 | 3 | Climate / gauge / vehicle status |
| **F-CAN (0)** | **RX** | `0x324` | 8 | 8 | 4 | Coolant / ambient temperature |
| **F-CAN (0)** | **RX** | `0x17C` | 8 | 8 | 12 | Engine RPM / throttle |
| **F-CAN (0)** | **RX** | `0x221` | **3** | **4** | 13 | **DLC changed 3 → 4 on Lithium** |
| **F-CAN (0)** | **RX** | `0x42E` | — | **3** | 20 | **Lithium-only** F-CAN RX |
| **F-CAN (0)** | **RX** | `0x7A0` | 8 | 8 | — | Telemetry / calibration RX |
| **I-CAN (1)** | **TX** | `0x169` | 8 | 8 | — | BECM → DMCM (consumed by Lithium DMCM) |
| **I-CAN (1)** | **TX** | `0x179` | 8 | 8 | — | BECM → DMCM (charge/discharge limits) |
| **I-CAN (1)** | **TX** | `0x231` | 7 | 7 | — | BECM I-CAN TX |
| **I-CAN (1)** | **TX** | `0x261` | 5 | 7 / 5 | — | BECM I-CAN TX (2 DLC variants in Lithium) |
| **I-CAN (1)** | **TX** | `0x307` | 5 | 5 | — | BECM I-CAN TX |
| **I-CAN (1)** | **TX** | `0x501` | — | **8** | — | **Lithium-only** I-CAN TX (`0x29a5c`) |
| **I-CAN (1)** | **TX/RX** | `0x111` | 7 | 7 | 9 | Registered in BECM CAN1 setup (`r6=2`) & RX slot 9; TX by DMCM |
| **I-CAN (1)** | **TX/RX** | `0x141` | 8 | 8 | 10 | Registered in BECM CAN1 setup (`r6=2`) & RX slot 10; TX by DMCM |
| **I-CAN (1)** | **RX** | `0x115` | 8 | 8 | 5 | ECM → BECM & DMCM |
| **I-CAN (1)** | **RX** | `0x17D` | 8 | 8 | 6 | ECM → BECM & DMCM |
| **I-CAN (1)** | **RX** | `0x24F` | 3 | 3 | 7 | ECM / IMA → BECM |
| **I-CAN (1)** | **RX** | `0x318` | 7 | 7 | 8 | ECM → BECM & DMCM |
| **I-CAN (1)** | **RX** | `0x19C` | 8 | 8 | 11 | DMCM → BECM |
| **I-CAN (1)** | **RX** | `0x143` | — | **4** | (slot) | **Lithium** DMCM → BECM (`0x2b60e`) |
| **I-CAN (1)** | **RX** | `0x201`–`0x204` | — | **8 each** | 14, 15, 18, 19 | **Lithium-only** (4 BMS cell-module monitor frames) |
| **I-CAN (1)** | **RX** | `0x2D5`, `0x2FC` | — | 0 each | 16, 17 | Lithium zero-DLC / placeholder slots |

### 4.2 DMCM (`1K001`) Message Table
| Bus | Dir | CAN ID | Insight (DLC) | CR-Z NiMH (DLC) | CR-Z Lithium (DLC) | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **F-CAN (0)** | **TX** | `0x313` | — | — | **6** (reg) / **2** (send) | **Lithium-only** DMCM F-CAN TX (`0x5cd48`, `0x5c2a2`) |
| **F-CAN (0)** | **TX** | `0x143` | *(I-CAN)* | *(I-CAN)* | **4** | Registered on F-CAN in Lithium (`0x5cd54`) |
| **F-CAN (0)** | **TX** | `0x7A1` | 8 | 8 | 8 | Telemetry / calibration TX |
| **F-CAN (0)** | **RX** | `0x158` | 8 | 8 | 8 | Vehicle / wheel speed |
| **F-CAN (0)** | **RX** | `0x17C` | — | 8 | 8 | Engine RPM / throttle *(absent in Insight `A040`)* |
| **F-CAN (0)** | **RX** | `0x191` | 7 | 7 | 7 | Transmission / gear |
| **F-CAN (0)** | **RX** | `0x324` | 8 | 8 | 8 | Coolant / ambient temperature |
| **F-CAN (0)** | **RX** | `0x7A0` | 8 | 8 | 8 | Telemetry / calibration RX |
| **I-CAN (1)** | **TX** | `0x111` | yes (`0x5c512`) | yes (`0x607f6`) | yes (`0x5bf16`) | DMCM → ECM & BECM (DLC 7) |
| **I-CAN (1)** | **TX** | `0x141` | yes (`0x5c620`) | yes (`0x60904`) | yes (`0x5c074`) | DMCM → ECM & BECM (DLC 8) |
| **I-CAN (1)** | **TX** | `0x19C` | yes (`0x5c722`) | yes (`0x60a08`) | yes (`0x5c182`) | DMCM → BECM (DLC 8) |
| **I-CAN (1)** | **TX** | `0x143` | yes (`0x5c864`) | yes (`0x60b44`) | yes (`0x5c354`) | DMCM status/data (DLC 4) |
| **I-CAN (1)** | **RX** | `0x115` | 8 | 8 | 8 | ECM → DMCM (slot 2) |
| **I-CAN (1)** | **RX** | `0x17D` | 8 | 8 | 8 | ECM → DMCM (slot 3) |
| **I-CAN (1)** | **RX** | `0x318` | 7 | 7 | 7 | ECM → DMCM (slot 4) |
| **I-CAN (1)** | **RX** | `0x179` | 8 | 8 | 8 | BECM → DMCM (slot 5) |
| **I-CAN (1)** | **RX** | `0x169` | — | — | **8** | **Lithium-only** DMCM RX from BECM (slot 8) |

### 4.3 PCM (`37805-RBJ-A030`, 2 MB Combined) Message Table (`0x0d033a..0x0d0622`)
| Bus | Dir | CAN IDs & DLCs | Notes |
| :--- | :--- | :--- | :--- |
| **F-CAN (0)** | **TX** | `0x04D`(8), `0x059`(3), `0x05F`(8), `0x136`(8), `0x13A`(8), `0x13F`(8), `0x161`(8), `0x191`(8 / 7), `0x1CF`(8), `0x1DC`(4), `0x320`(5), `0x324`(8), `0x384`(7), `0x385`(8), `0x3D7`(8), `0x40C`(8), `0x454`(6), `0x465`(8), `0x6C1`(1), `0x7A1`(8) | Combined `PCM -PowertrainCtrl` also transmits `0x191` directly (8 or 7 B variant) |
| **F-CAN (0)** | **RX** | `0x059`(8), `0x069`(8), `0x06C`(7), `0x074`(8), `0x143`(4), `0x166`(4), `0x1AA`(8), `0x21E`(7), `0x221`(3), `0x294`(8), `0x428`(7), `0x7A0`(8) | `0x7A0` registered with `r4=1` |
| **I-CAN (1)** | **TX** | `0x115`(8), `0x17D`(8), `0x318`(7), `0x24F`(3) | Commands/keepalives to DMCM & BECM (`0x318` every 10 cycles; `0x24F` every 4 cycles) |
| **I-CAN (1)** | **RX** | `0x111`(7), `0x141`(8), `0x169`(8), `0x179`(8), `0x231`(7), `0x261`(5), `0x307`(5) | Feedback/status from DMCM & BECM |

### 4.4 CVT TCM (`37806-RBJ-3090`, 512 KB) Message Table (`0x02c260..0x02c35c`)
| Bus | Dir | CAN IDs & DLCs | Notes |
| :--- | :--- | :--- | :--- |
| **F-CAN (0)** | **TX** | `0x158`(8), `0x161`(8), `0x191`(7), `0x7A1`(8) | Separate CVT TCM transmits `0x191` (DLC 7) |
| **F-CAN (0)** | **RX** | `0x17C`(8), `0x1A4`(8), `0x1B0`(7), `0x1D0`(8), `0x221`(3), `0x428`(7), `0x7A0`(8) | `0x7A0` registered with `r4=1` |
| **I-CAN (1)** | **TX** | `0x13D`(8), `0x147`(8), `0x41B`(3) | CVT I-CAN broadcasts |
| **I-CAN (1)** | **RX** | `0x115`(8), `0x12F`(8), `0x141`(8), `0x14B`(8), `0x14D`(7), `0x173`(8), `0x179`(8), `0x17D`(8), `0x318`(7), `0x383`(8) | Consumes ECM/PCM + DMCM + BECM I-CAN frames |

### 4.5 29-bit UDS / HDS Diagnostic IDs
* **Broadcast / Functional RX**: `0x18DB33F1`, `0x18DBEFF1`, `0x18DB21F1`, `0x18DB2FF1` *(1 MB `37805` also references `0x18DB23F1`)*
* **BECM (`1K101`, addr `0x03`) Physical**: `0x18DA03F1` (Tester → BECM) / `0x18DAF103` (BECM → Tester)
* **DMCM (`1K001`, addr `0x04`) Physical**: `0x18DA04F1` (Tester → DMCM) / `0x18DAF104` (DMCM → Tester)
* **PCM / ECM 1 MB (`37805`, addr `0x11`) Physical**: `0x18DA11F1` (Tester → PCM) / `0x18DAF111` (PCM → Tester)
* **PCM Combined 2 MB (`37805`, addr `0x0E`) Physical**: `0x18DA0EF1` (Tester → PCM) / `0x18DAF10E` (PCM → Tester) *(built dynamically from `0x18DA00F1`/`0x18DAF100` + `0x0E` at `0x395e1`)*
* **CVT TCM (`37806`, addr `0x1D`) Physical**: `0x18DA1DF1` (Tester → CVT) / `0x18DAF11D` (CVT → Tester)

---

## 5. Firmware-Verified Frame Layouts & Honda 4-bit Checksum

### 5.1 Honda 4-bit Checksum Formula
Verified identically in BECM (`0x289f4`) and DMCM (`0x5bf52`, `0x5c0b4`, `0x5c2d0`, `0x5c38a`):
1. Zero out the lower 4 bits (`0x0F`) of the final byte (`data[-1] &= 0xF0`).
2. Sum every nibble (high nibble `b >> 4` and low nibble `b & 0xF`) of all bytes in the frame, plus the 3 nibbles of the 11-bit CAN ID (`(id >> 8) & 0xF`, `(id >> 4) & 0xF`, `id & 0xF`).
3. Compute `chk = (16 - ((nibble_sum + id_nibble_sum + 8) % 16)) % 16` and store `data[-1] |= chk`.
4. **Validation invariant**: `(nibble_sum(final_frame) + id_nibble_sum(can_id)) % 16 == 8`.

```python
def honda_checksum(can_id: int, data_without_chk: list[int]) -> int:
    s = sum((b >> 4) + (b & 0xF) for b in data_without_chk)
    id_sum = ((can_id >> 8) & 0xF) + ((can_id >> 4) & 0xF) + (can_id & 0xF)
    return (16 - ((s + id_sum + 8) % 16)) % 16
```

### 5.2 Disassembled Frame Layouts
| CAN ID | DLC | Byte Layout (Verified from V850 Disassembly) | Rolling Counter |
| :--- | :--- | :--- | :--- |
| **`0x179`** (BECM `0x29102..0x29268`) | 8 | **B0..B1**: Discharge power limit (`int16 BE`, `10 W/LSB`, `gp+2518`)<br>**B2..B3**: Charge/regen power limit (`int16 BE`, `10 W/LSB`, `gp+2516`)<br>**B4**: Status flags (`0x51fd0`, `gp+2374`/`gp+2599`)<br>**B5**: Status byte (`gp+2515`)<br>**B6**: Packed status flags (`0x51fd0`)<br>**B7**: `[7:4]` counter/status bits (`gp+2600`), `[3:0]` Honda checksum | 2-bit (`0..3`) |
| **`0x169`** (BECM `0x2900c..0x290f6`, Li) | 8 | **B0..B1**: Secondary power/limit word (`int16 BE`, `10 W/LSB`, `gp+3358`)<br>**B2..B3**: Short-term discharge limit (`int16 BE`, `10 W/LSB`, `gp+3362`)<br>**B4..B5**: Short-term charge limit (`int16 BE`, `10 W/LSB`, `gp+3360`)<br>**B6**: Packed status flags (`0x51fd0`, `gp+3352..3356`)<br>**B7**: `[5:4]` counter (`gp+2598 & 3`), `[3:0]` Honda checksum | 2-bit (`B7[5:4]`) |
| **`0x111`** (DMCM `0x5be90..0x5bf8a`) | 7 | **B0..B1**: `B0[7]` flag (`gp+5068 != 0`), remaining 15 bits BE (`gp+5074 & 0x7FFF`)<br>**B2..B3**: `int16 BE` (`gp+5072`)<br>**B4**: Unlabelled status byte (`gp+5069`)<br>**B5**: Unlabelled status byte (`gp+5070`)<br>**B6**: `[7:6]` flags (`gp+5740`, `gp+7346`), `[5:4]` counter (`gp+3173 & 3`), `[3:0]` Honda checksum | 2-bit (`B6[5:4]`) |
| **`0x141`** (DMCM `0x5bf8e..0x5c0ec`) | 8 | **B0..B1**: `int16 BE` (`gp+5078 >> 1`)<br>**B2..B3**: `int16 BE` (`gp+5080 >> 1`)<br>**B4..B5**: `int16 BE` (`gp+5082 >> 1`)<br>**B6**: `[7:5]` flags, `[4:0]` status (`gp+5077 & 0x1F`)<br>**B7**: `[7:6]` flags (`gp+2408`, `gp+21172`), `[5:4]` counter (`gp+3174 & 3`), `[3:0]` Honda checksum | 2-bit (`B7[5:4]`) |
| **`0x143`** (DMCM `0x5c30c..0x5c3d6`) | 4 | **B0**: Unlabelled byte (`gp+3570`)<br>**B1**: Unlabelled byte (`gp+3567`)<br>**B2**: Unlabelled byte (`gp+5563`)<br>**B3**: `[7:6]` flags (`gp+3412`, `gp+2408`), `[5:4]` counter (`gp+3170 & 3`), `[3:0]` Honda checksum | 2-bit (`B3[5:4]`) |
| **`0x313`** (DMCM `0x5c264..0x5c302`, Li) | 2 | **B0**: `0x80` if `gp+2678 != 0` else `0x00` *(sent every 10th cycle)*<br>**B1**: `[5:4]` counter (`gp+3172 & 3`), `[3:0]` Honda checksum | 2-bit (`B1[5:4]`) |

### 5.3 DMCM (`1K001`) I-CAN RX Command & Keepalive Layouts
Decoded from `1K001-RTW-A220-M1` (CR-Z Lithium) and verified identically in `1K001-RTW-A110-M1` (CR-Z NiMH):

| CAN ID | DLC | Disassembly Offset | Byte Layout & Scaling |
| :--- | :--- | :--- | :--- |
| **`0x115`** (ECM → DMCM) | 8 | `0x5f9dc` (Li)<br>`0x5dfaa` (NiMH)<br>`0x5b950` (ctrl)<br>`0x1a668`/`0x18f20` (LUT) | **B0**: Mode byte (`0x00` standby/off; `0x21` active torque control checked at `0x5b9aa`)<br>**B1..B2**: Target torque (`int16 BE`, **`0.02 Nm/LSB`**, `+` = assist, `−` = regen). Firmware shifts `<< 1` (`0.01 Nm/LSB` at `gp+5024`), multiplies by `2.56` (`0x1a574` = `42949673 / 2²⁴`) → Q8 `1/256 Nm/LSB` at `gp+4540`, clamps against dynamic limits, then scales `(val * 100) >> 8` → `0.01 Nm/LSB` matching the `0..100.00 Nm` MTPA LUT clamp (`±5000` raw = `±100.00 Nm`)<br>**B3..B4**: Unused by DMCM (`0x00, 0x00`)<br>**B5**: Command flags — bit 0 (`0x01`) enable (`gp+5017`, `0` selects `0x1a668` idx 0 OFF), bit 1 (`0x02`) selects idx 2 (`mode 0x24`, submode `1`), bit 3 (`0x08`) selects idx 3 (`mode 0x24`, submode `2`), bit 6 (`0x40`) status flag (`gp+5015`)<br>**B6**: Unlabelled byte (`gp+5019`, default `0x00`)<br>**B7**: `[5:4]` 2-bit rolling counter (`gp+4987`), `[3:0]` Honda checksum |
| **`0x17D`** (ECM → DMCM) | 8 | `0x5fb1c` | **B0..B1**: Engine RPM (`uint16 BE`, `gp+5056`/`5058`)<br>**B2**: 7 status/interlock bits (`0x40..0x01` → `gp+5046..5055`; timeout defaults: bit 2 = 1, bit 3 = 0)<br>**B3**: Temperature (`T_C + 40`; firmware computes `B3 * 10 - 400` → `gp+5060`)<br>**B4**: Status/interlock bits (`0x40`, `0x08`, `0x02` → `gp+5047, 5053, 5052`)<br>**B5..B6**: Unused (`0x00, 0x00`)<br>**B7**: Bit 6 (`0x40` → `gp+5045`), `[5:4]` rolling counter (`gp+4988`), `[3:0]` Honda checksum |
| **`0x318`** (ECM → DMCM) | 7 | `0x5fc0c` | **B0**: `gp+5066`, **B1**: `gp+5065`, **B2..B4**: Unused (`0x00`), **B5**: `gp+5064`, **B6**: `[5:4]` rolling counter (`gp+4989`), `[3:0]` Honda checksum |
| **`0x179`** (BECM → DMCM) | 8 | `0x5fab4` (Li)<br>`0x63dbc` (NiMH) | **B0..B1**: Discharge power limit (`int16 BE`, `10 W/LSB`)<br>**B2..B3**: Charge power limit (`int16 BE`, `10 W/LSB`, negative)<br>**B4** bit 6 (`0x40` → `gp+5043`), **B5** (`gp+5044`), **B6** bit 3 (`0x08` → `gp+5041`), **B7**: `[7:6]` flags (`gp+5042`, `gp+5040`), `[5:4]` rolling counter (`gp+4990`), `[3:0]` Honda checksum |
| **`0x169`** (BECM → DMCM, Li) | 8 | `0x5fc5c` | **B0..B1**: Secondary power limit (`int16 BE`, `10 W/LSB`)<br>**B2..B3**: Short-term discharge limit (`int16 BE`, `10 W/LSB`)<br>**B4..B5**: Short-term charge limit (`int16 BE`, `10 W/LSB`, negative)<br>**B6**: Status flags (`0x00`), **B7**: `[5:4]` rolling counter (`gp+4993`), `[3:0]` Honda checksum |

> [!NOTE]
> **PCM-side TX builder confirmations (`37805-RBJ-A030`, `0xd5050..0xd5300`)**:
> - `0x115`: sets `B7[7]` (`0x80`) when `0xFFF97266 != 0` and computes the Honda 4-bit checksum via `0x000c1da8`.
> - `0x17D`: populates `B5..B6` with a 16-bit word from `0xFFF94DBA` (ignored by the DMCM; likely consumed by BECM/CVT) alongside RPM (`B0..B1`), temp (`B3`), and bit-packed `B2`/`B4`.
> - `0x318` transmits once every **10 cycles** (`@(173, gbr)` limit `9`) and `0x24F` transmits once every **4 cycles** (`@(170, gbr)` limit `3`).

> [!NOTE]
> `0x17D` B2/B4 and `0x179` B4..B6 carry OEM vehicle interlock bitfields. On a bench or gateway setup where full factory ECM/BECM keepalive is absent, capture live `0x17D` and `0x179` frames from the target vehicle first to confirm any active interlock bit polarities before testing under load.

---

## 6. Example CAN Messages (Demonstration)

> [!CAUTION]
> In the demonstration frames below, unlabelled flag/status bytes (`B4..B6` on `0x179`, `B6` on `0x169`, `B4..B5` on `0x111`, etc.) are populated with `0x00` (or demo placeholders) solely to illustrate valid packing and Honda 4-bit checksum computation. Always capture live traffic on the target vehicle before injecting frames onto a live CAN bus.

### 6.1 `0x179` — CR-Z Lithium BECM → DMCM Power Limits (`candump` format)

1. **Normal Operation (`25°C`, `60% SOC`: `+22.00 kW` discharge / `−20.00 kW` charge, rolling counter `0..3`)**
   * `B0..B1 = 0x0898` (`+2200` × 10 W = `+22.00 kW`), `B2..B3 = 0xF830` (`−2000` × 10 W = `−20.00 kW`)
```text
can1  179   [8]  08 98 F8 30 00 00 00 04
can1  179   [8]  08 98 F8 30 00 00 00 13
can1  179   [8]  08 98 F8 30 00 00 00 22
can1  179   [8]  08 98 F8 30 00 00 00 31
```
2. **Hot Battery Derating (`52°C`, `60% SOC`: `+2.00 kW` discharge / `−2.00 kW` charge, counter `0`)**
   * `B0..B1 = 0x00C8` (`+200` × 10 W = `+2.00 kW`), `B2..B3 = 0xFF38` (`−200` × 10 W = `−2.00 kW`)
```text
can1  179   [8]  00 C8 FF 38 00 00 00 0A
```
3. **High-SOC Regen Cutoff (`25°C`, `76% SOC`: `+22.00 kW` discharge / `0.00 kW` charge, counter `1`)**
```text
can1  179   [8]  08 98 00 00 00 00 00 1D
```
4. **Low-SOC Assist Cutoff (`25°C`, `24% SOC`: `0.00 kW` discharge / `−20.00 kW` charge, counter `2`)**
```text
can1  179   [8]  00 00 F8 30 00 00 00 2B
```

### 6.2 `0x169` — CR-Z Lithium BECM → DMCM Short-Term Power Limits
1. **Normal Peak (`25°C`, `60% SOC`: `22.00 kW` / `22.00 kW` / `−20.00 kW`, counter `0`)**
```text
can1  169   [8]  08 98 08 98 F8 30 00 0C
```
2. **Hot Short-Term Derating (`52°C`, `60% SOC`: `6.60 kW` / `6.60 kW` / `−2.00 kW`, counter `1`)**
```text
can1  169   [8]  02 94 02 94 FF 38 00 10
```

### 6.3 `0x111`, `0x141`, `0x143`, and `0x313` — DMCM Demonstration Frames
```text
# 0x111 (DLC 7, I-CAN): idle zeroed (ctr=0) and demo values (w0=0x0400, w1=-500, ctr=1)
can1  111   [7]  00 00 00 00 00 00 05
can1  111   [7]  04 00 FE 0C 00 00 17

# 0x141 (DLC 8, I-CAN): zeroed (ctr=0) and demo words (1500, 300, -100, ctr=2)
can1  141   [8]  00 00 00 00 00 00 00 02
can1  141   [8]  05 DC 01 2C FF 9C 00 20

# 0x143 (DLC 4, I-CAN/F-CAN): zeroed (ctr=0) and demo status (0x12 0x34 0x56, flag=0x80, ctr=3)
can1  143   [4]  00 00 00 00
can1  143   [4]  12 34 56 B0

# 0x313 (DLC 2, Lithium F-CAN): flag clear (ctr=0) and flag 0x80 set (ctr=1)
can0  313   [2]  00 01
can0  313   [2]  80 18
```

### 6.4 29-bit UDS Diagnostic Examples (ISO-TP Single Frame)
```text
# BECM (1K101) TesterPresent request & positive response
can0  18DA03F1   [8]  02 3E 00 AA AA AA AA AA
can0  18DAF103   [8]  02 7E 00 55 55 55 55 55

# DMCM (1K001) TesterPresent request & positive response
can0  18DA04F1   [8]  02 3E 00 AA AA AA AA AA
can0  18DAF104   [8]  02 7E 00 55 55 55 55 55
```

### 6.5 `0x115` — ECM → DMCM Torque Command Examples (`candump` format)
All frames below satisfy the Honda 4-bit checksum invariant (`B7[5:4]` = rolling counter, `B7[3:0]` = checksum):
```text
# Standby / inverter disabled (0.00 Nm, B0=0x00, B5=0x00, ctr=0)
can1  115   [8]  00 00 00 00 00 00 00 01

# Active +10.00 Nm assist (B0=0x21, raw=+500 = 0x01F4, B5=0x01, ctr=0..1)
can1  115   [8]  21 01 F4 00 00 01 00 09
can1  115   [8]  21 01 F4 00 00 01 00 18

# Active -10.00 Nm regen (B0=0x21, raw=-500 = 0xFE0C, B5=0x01, ctr=2)
can1  115   [8]  21 FE 0C 00 00 01 00 22
```
