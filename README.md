# Honda IMA Reference & DTC Diagnostic Tools

Technical reference and Python 3 diagnostic utilities for Honda Integrated Motor Assist (IMA) hybrid powertrains (**CR-Z Lithium**, **CR-Z NiMH**, and **Insight**), covering the **DMCM** (`1K001`, CAN `0x04`) and **BECM** (`1K101`, CAN `0x03`) modules.

> [!NOTE]
> Proprietary Honda OEM firmware archives and decrypted `.rwd`/`.bin` images are intentionally excluded from this repository.

## Contents

- **[HONDA_IMA_REFERENCE.md](HONDA_IMA_REFERENCE.md)** — Consolidated firmware analysis covering:
  - ECU architectures (Renesas V850 LE and M32R BE) and calibration spans
  - DMCM (`1K001`) motor control limits, assist/regen power maps, FOC `Id`/`Iq` torque limits, and field-weakening curves
  - BECM (`1K101`) pack/cell voltage limits, OCV curves, and thermal/SOC charge & discharge power limits
  - F-CAN (`Bus 0`), I-CAN (`Bus 1`), and 29-bit UDS/HDS diagnostic CAN message tables
  - Disassembled frame layouts, Honda 4-bit CAN checksum algorithm, and verified `candump` example frames
- **`diag_tools/`** — Python 3 29-bit CAN ISO-TP (ISO 15765-2) DTC query and clear toolkit:
  - `diag_tools/honda_isotp.py` — 29-bit CAN ISO-TP transport, UDS (`0x19` / `0x14`) & OBD-II (`0x03` / `0x04` / `0x07` / `0x0A`) services, `python-can` backend, and offline `MockHondaTransport`
  - `diag_tools/query_dtcs.py` — Query BECM (`0x18DA03F1`/`0x18DAF103`) and DMCM (`0x18DA04F1`/`0x18DAF104`) DTCs
  - `diag_tools/clear_dtcs.py` — Clear DTCs with pre/post verification and automatic UDS `0x14` → OBD-II `0x04` fallback (for modules such as the CR-Z Lithium BECM that omit UDS `0x14`)
  - `diag_tools/requirements.txt` — Runtime dependency (`python-can>=4.0.0`)

## Quickstart

### Offline Mock Verification (no CAN hardware required)

```bash
python3 diag_tools/query_dtcs.py --mock --module all --verbose
python3 diag_tools/query_dtcs.py --mock --module all --supported --json
python3 diag_tools/clear_dtcs.py --mock --module all --yes --verbose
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
