# Honda IMA Reference & DTC Diagnostic Tools

Technical reference and Python 3 diagnostic utilities for Honda Integrated Motor Assist (IMA) hybrid powertrains (**CR-Z Lithium**, **CR-Z NiMH**, and **Insight**), covering the **DMCM** (`1K001`, CAN `0x04`), **BECM** (`1K101`, CAN `0x03`), **PCM/ECM** (`37805`, CAN `0x11`/`0x0E`), and **CVT TCM** (`37806`, CAN `0x1D`) modules.

> [!NOTE]
> Proprietary Honda OEM firmware archives and decrypted `.rwd`/`.bin` images are intentionally excluded from this repository.

## Contents

- **[HONDA_IMA_REFERENCE.md](HONDA_IMA_REFERENCE.md)** — Consolidated firmware analysis covering:
  - ECU architectures (Renesas V850 LE, M32R BE, SH-2E `SH7055`/`SH7058`, and SH-2A `SH7059`) and calibration spans
  - DMCM (`1K001`) motor control limits, assist/regen power maps, FOC `Id`/`Iq` torque limits, and field-weakening curves
  - BECM (`1K101`) pack/cell voltage limits, OCV curves, and thermal/SOC charge & discharge power limits
  - F-CAN (`Bus 0`), I-CAN (`Bus 1`), and 29-bit UDS/HDS diagnostic CAN message tables (DMCM, BECM, PCM, and CVT)
  - Disassembled frame layouts, Honda 4-bit CAN checksum algorithm, and verified `candump` example frames
- **`diag_tools/`** — Python 3 29-bit CAN ISO-TP (ISO 15765-2) DTC query and clear toolkit:
  - `diag_tools/honda_isotp.py` — 29-bit CAN ISO-TP transport, UDS (`0x19` / `0x14`) & OBD-II (`0x03` / `0x04` / `0x07` / `0x0A`) services, `python-can` backend, and offline `MockHondaTransport`
  - `diag_tools/query_dtcs.py` — Query BECM (`0x03`), DMCM (`0x04`), PCM (`0x11`/`0x0E`), and CVT (`0x1D`) DTCs (`--module becm|dmcm|pcm|pcm_2m|cvt|ima|all`)
  - `diag_tools/clear_dtcs.py` — Clear DTCs with pre/post verification and automatic UDS `0x14` → OBD-II `0x04` fallback (for modules such as the CR-Z Lithium BECM that omit UDS `0x14`)
  - `diag_tools/motor_control.py` — Standalone bench motor control & ECM/BECM keepalive emulator (`0x115`, `0x17D`, `0x318`, `0x179`, `0x169`) with Honda 4-bit checksums, torque ramping, safety clamps, and `MockDmcmBenchTransport`
  - `diag_tools/requirements.txt` — Runtime dependency (`python-can>=4.0.0`)

## Quickstart

### Offline Mock Verification (no CAN hardware required)

```bash
python3 diag_tools/query_dtcs.py --mock --module all --verbose
python3 diag_tools/query_dtcs.py --mock --module all --supported --json
python3 diag_tools/query_dtcs.py --mock --module pcm_2m --supported
python3 diag_tools/clear_dtcs.py --mock --module all --yes --verbose
python3 diag_tools/motor_control.py --mock --platform lithium --enable --torque 10.0 --duration 1.0 --verbose
```

### Live Vehicle / Bench CAN Bus

Install `python-can`:

```bash
pip install -r diag_tools/requirements.txt
```

Query and clear DTCs over a 500 kbps CAN interface (e.g. `socketcan` `can0`, `slcan`, `pcan`, `kvaser`):

```bash
python3 diag_tools/query_dtcs.py --interface socketcan --channel can0 --bitrate 500000 --module all --supported
python3 diag_tools/clear_dtcs.py --interface socketcan --channel can0 --bitrate 500000 --module all --method auto
```

Standalone bench motor control (I-CAN 500 kbps — **isolated bench / disconnected factory ECM only**; see HV safety warning in [`diag_tools/motor_control.py`](diag_tools/motor_control.py)):

```bash
# Standby keepalive only (safe default, 0 Nm disabled)
python3 diag_tools/motor_control.py --interface socketcan --channel can1 --platform lithium --duration 10

# Interactive bench torque console (requires explicit HV safety flag)
python3 diag_tools/motor_control.py --interface socketcan --channel can1 --platform lithium --interactive --max-torque 15.0 --i-understand-hv-safety
```
