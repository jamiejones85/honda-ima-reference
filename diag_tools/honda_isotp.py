"""Honda IMA 29-bit CAN / ISO-TP (ISO 15765-2) & UDS/OBD-II diagnostic helpers.

Module addressing and diagnostic service behavior verified against decrypted
Honda CR-Z (Lithium & NiMH) and Insight BECM (`1K101`), DMCM (`1K001`),
PCM (`37805-RBJ-*`), and CVT TCM (`37806-RBJ-*`) firmware:
  - BECM (`1K101`):        0x18DA03F1 (TX) / 0x18DAF103 (RX)
  - DMCM (`1K001`):        0x18DA04F1 (TX) / 0x18DAF104 (RX)
  - PCM / ECM 1MB (`0x11`): 0x18DA11F1 (TX) / 0x18DAF111 (RX)
  - PCM Combined (`0x0E`):  0x18DA0EF1 (TX) / 0x18DAF10E (RX)
  - CVT TCM (`0x1D`):       0x18DA1DF1 (TX) / 0x18DAF11D (RX)
  - Functional broadcast:   0x18DB33F1
"""

from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple


FUNC_BROADCAST_ID = 0x18DB33F1

MODULES: Dict[str, Dict[str, object]] = {
    "becm": {
        "name": "BECM (1K101 - Battery Energy Control Module)",
        "tx_id": 0x18DA03F1,
        "rx_id": 0x18DAF103,
    },
    "dmcm": {
        "name": "DMCM (1K001 - Drive Motor Control Module)",
        "tx_id": 0x18DA04F1,
        "rx_id": 0x18DAF104,
    },
    "pcm": {
        "name": "PCM / ECM (37805 1MB - SH7058)",
        "tx_id": 0x18DA11F1,
        "rx_id": 0x18DAF111,
    },
    "pcm_2m": {
        "name": "PCM Combined (37805 2MB - SH-2A)",
        "tx_id": 0x18DA0EF1,
        "rx_id": 0x18DAF10E,
    },
    "cvt": {
        "name": "CVT TCM (37806 - SH7055)",
        "tx_id": 0x18DA1DF1,
        "rx_id": 0x18DAF11D,
    },
    "ecm": {
        "name": "ECM (Generic PGM-FI 0x10)",
        "tx_id": 0x18DA10F1,
        "rx_id": 0x18DAF110,
    },
}


def resolve_module_targets(module: str) -> List[str]:
    """Expand a CLI module selector into concrete MODULES keys."""
    if module == "ima":
        return ["becm", "dmcm"]
    if module in ("all", "broadcast"):
        return ["becm", "dmcm", "pcm", "cvt"]
    return [module]

UDS_NRC: Dict[int, str] = {
    0x10: "generalReject",
    0x11: "serviceNotSupported",
    0x12: "subFunctionNotSupported",
    0x13: "incorrectMessageLengthOrInvalidFormat",
    0x14: "responseTooLong",
    0x21: "busyRepeatRequest",
    0x22: "conditionsNotCorrect",
    0x24: "requestSequenceError",
    0x31: "requestOutOfRange",
    0x33: "securityAccessDenied",
    0x35: "invalidKey",
    0x36: "exceededNumberOfAttempts",
    0x37: "requiredTimeDelayNotExpired",
    0x70: "uploadDownloadNotAccepted",
    0x71: "transferDataSuspended",
    0x72: "generalProgrammingFailure",
    0x78: "requestCorrectlyReceivedResponsePending",
    0x7E: "subFunctionNotSupportedInActiveSession",
    0x7F: "serviceNotSupportedInActiveSession",
}

# DTCs observed in Honda CR-Z Lithium BECM ROM (0x13140..0x131c8)
HONDA_IMA_DTCS: Dict[str, str] = {
    "P0040": "O2 Sensor Signals Swapped",
    "P0041": "O2 Sensor Signals Swapped",
    "P0420": "Catalyst System Efficiency Below Threshold",
    "P0562": "System Voltage Low",
    "P062F": "Internal Control Module EEPROM Error",
    "P06B1": "Sensor Power Supply A Circuit Low",
    "P0700": "Transmission Control System (MIL Request)",
    "P0847": "Transmission Fluid Pressure Sensor/Switch B Circuit Low",
    "P0A1B": "Drive Motor A Control Module",
    "P0A27": "Hybrid Battery Power Off Circuit",
    "P0A7E": "Hybrid Battery Pack Over Temperature",
    "P0A7F": "Hybrid Battery Pack Deterioration",
    "P0A94": "DC/DC Converter / IMA Inverter Performance",
    "P0A9C": "Hybrid Battery Temperature Sensor A Range/Performance",
    "P0A9D": "Hybrid Battery Temperature Sensor A Circuit Low",
    "P0A9E": "Hybrid Battery Temperature Sensor A Circuit High",
    "P0AA6": "Hybrid Battery Voltage System Isolation Fault",
    "P0AA7": "Hybrid Battery Voltage Isolation Sensor Circuit",
    "P0AC0": "Hybrid Battery Pack Current Sensor Circuit Range/Performance",
    "P0AC1": "Hybrid Battery Pack Current Sensor Circuit Low",
    "P0AC2": "Hybrid Battery Pack Current Sensor Circuit High",
    "P0AC6": "Hybrid Battery Temperature Sensor B Range/Performance",
    "P0AC7": "Hybrid Battery Temperature Sensor B Circuit Low",
    "P0AC8": "Hybrid Battery Temperature Sensor B Circuit High",
    "P0ACB": "Hybrid Battery Temperature Sensor C Range/Performance",
    "P0ACC": "Hybrid Battery Temperature Sensor C Circuit Low",
    "P0ACD": "Hybrid Battery Temperature Sensor C Circuit High",
    "P0AE1": "Hybrid Battery Precharge Contactor Circuit",
    "P0AE9": "Hybrid Battery Temperature Sensor D Range/Performance",
    "P0AEA": "Hybrid Battery Temperature Sensor D Circuit Low",
    "P0AEB": "Hybrid Battery Temperature Sensor D Circuit High",
    "P0B0F": "Hybrid Battery Pack Voltage Sensor A Range/Performance",
    "P0B10": "Hybrid Battery Pack Voltage Sensor A Circuit Low",
    "P0B11": "Hybrid Battery Pack Voltage Sensor A Circuit High",
    "P0B26": "Hybrid Battery Pack Voltage Sense Circuit",
    "P0B3B": "Hybrid Battery Pack Voltage Sense Circuit",
    "P0DA8": "Hybrid Battery System Internal Fault",
    "P1446": "Battery Module Voltage Deviation / Deterioration",
    "P1447": "Battery Module Voltage / State-of-Charge Fault",
    "P1448": "Battery Module Cooling Fan / Over-Temperature Fault",
    "P1586": "Battery Current / Voltage Sensor Correlation Fault",
    "P15A4": "Hybrid Battery Cell Voltage Monitor Fault",
    "P15C4": "Hybrid Battery Energy Control Module Internal Fault",
    "P1673": "IMA System / BECM Internal Checksum or Memory Fault",
    "P16C3": "IMA Control Module Communication / Internal Fault",
    "U0029": "Vehicle Communication Bus A Performance",
    "U0038": "Vehicle Communication Bus B Performance",
    "U0100": "Lost Communication With ECM/PCM",
    "U0155": "Lost Communication With Instrument Panel Cluster",
    "U0164": "Lost Communication With HVAC Control Module",
    "U029A": "Lost Communication With Hybrid Battery Pack Sensor Module",
    "U0312": "Software Incompatibility With Battery Energy Control Module",
    "U1204": "F-CAN Communication Bus Off / Timeout",
    "U1220": "I-CAN Communication Error (BECM / DMCM)",
    "U1221": "I-CAN Communication Timeout",
}

_DTC_PREFIX = ("P", "C", "B", "U")

_STATUS_FLAG_NAMES = (
    (0x01, "testFailed"),
    (0x02, "testFailedThisOperationCycle"),
    (0x04, "pending"),
    (0x08, "confirmed"),
    (0x10, "testNotCompletedSinceLastClear"),
    (0x20, "testFailedSinceLastClear"),
    (0x40, "testNotCompletedThisOperationCycle"),
    (0x80, "warningIndicatorRequested"),
)


class NegativeResponseError(RuntimeError):
    """Raised when an ECU returns a UDS/OBD Negative Response (0x7F)."""

    def __init__(self, sid: int, nrc: int):
        self.sid = sid
        self.nrc = nrc
        self.nrc_name = UDS_NRC.get(nrc, "unknown")
        super().__init__(f"Negative response to SID 0x{sid:02X}: NRC 0x{nrc:02X} ({self.nrc_name})")


@dataclass
class CanFrame:
    arb_id: int
    data: bytes
    is_extended: bool = True


@dataclass
class DtcRecord:
    code: str
    raw_bytes: bytes
    ftb: Optional[str] = None
    status: Optional[int] = None
    status_flags: List[str] = field(default_factory=list)
    description: str = ""
    source: str = "UDS 0x19"

    def to_dict(self) -> Dict[str, object]:
        return {
            "code": self.code,
            "ftb": self.ftb,
            "raw": self.raw_bytes.hex().upper(),
            "status": f"0x{self.status:02X}" if self.status is not None else None,
            "status_flags": self.status_flags,
            "description": self.description,
            "source": self.source,
        }


def decode_dtc_2byte(b0: int, b1: int) -> str:
    """Decode a 2-byte SAE J2012 DTC (e.g. 0x0A, 0x7F -> 'P0A7F')."""
    prefix = _DTC_PREFIX[(b0 >> 6) & 0x03]
    digit1 = (b0 >> 4) & 0x03
    digit2 = b0 & 0x0F
    return f"{prefix}{digit1:X}{digit2:X}{b1:02X}"


def decode_dtc_3byte(b0: int, b1: int, b2: int) -> Tuple[str, str]:
    """Decode an ISO 14229 3-byte DTC into (SAE code, FTB hex string)."""
    return decode_dtc_2byte(b0, b1), f"{b2:02X}"


def decode_status_flags(status: int) -> List[str]:
    """Return active ISO 14229 status flag names for a DTC status byte."""
    return [name for mask, name in _STATUS_FLAG_NAMES if status & mask]


class BaseTransport:
    def send(self, frame: CanFrame) -> None:
        raise NotImplementedError

    def recv(self, timeout: float = 1.0) -> Optional[CanFrame]:
        raise NotImplementedError

    def drain(self) -> None:
        while self.recv(timeout=0.0) is not None:
            pass

    def close(self) -> None:
        pass


class PythonCanTransport(BaseTransport):
    """python-can transport configured for 29-bit extended Honda diagnostic CAN."""

    def __init__(self, interface: str = "socketcan", channel: str = "can0", bitrate: int = 500000, **kwargs):
        try:
            import can  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "python-can is not installed. Install it with: pip install python-can"
            ) from exc

        self._can = can
        bus_kwargs = {"interface": interface, "channel": channel, "bitrate": bitrate, **kwargs}
        self._bus = can.interface.Bus(**bus_kwargs)

    def send(self, frame: CanFrame) -> None:
        msg = self._can.Message(
            arbitration_id=frame.arb_id,
            data=frame.data,
            is_extended_id=frame.is_extended,
        )
        self._bus.send(msg)

    def recv(self, timeout: float = 1.0) -> Optional[CanFrame]:
        msg = self._bus.recv(timeout=timeout)
        if msg is None:
            return None
        return CanFrame(
            arb_id=msg.arbitration_id,
            data=bytes(msg.data),
            is_extended=bool(msg.is_extended_id),
        )

    def close(self) -> None:
        self._bus.shutdown()


class MockHondaTransport(BaseTransport):
    """Offline ISO-TP simulator modeling Honda BECM (`1K101`) & DMCM (`1K001`).

    Emulates:
      - Multi-frame ISO-TP segmentation (FF -> FC -> CF) when payloads exceed 7 bytes.
      - BECM: UDS `0x19` (01/02/0A), OBD `0x03`/`0x07`/`0x04`, UDS `0x14` -> NRC `0x11`.
      - DMCM: UDS `0x19` (01/02/0A), OBD `0x03`/`0x07`/`0x04`, UDS `0x14` -> `0x54`.
      - Functional broadcast on `0x18DB33F1`.
    """

    def __init__(self, pad_byte: int = 0xAA):
        self.pad_byte = pad_byte
        self._rx_queue: deque[CanFrame] = deque()
        self._pending_tx_segments: Dict[Tuple[int, int], List[CanFrame]] = {}
        self._rx_assemblies: Dict[int, Dict[str, object]] = {}

        # Sample pre-loaded DTCs: BECM has 3 (triggers multi-frame ISO-TP!), DMCM has 1
        self._dtcs: Dict[str, List[Tuple[bytes, int]]] = {
            "becm": [
                (bytes.fromhex("0A7F00"), 0x2F),  # P0A7F confirmed + pending + testFailed
                (bytes.fromhex("144800"), 0x2C),  # P1448 confirmed + pending
                (bytes.fromhex("C15500"), 0x28),  # U0155 confirmed
            ],
            "dmcm": [
                (bytes.fromhex("0A9400"), 0x2F),  # P0A94 confirmed + pending + testFailed
            ],
            "pcm": [
                (bytes.fromhex("042000"), 0x2F),  # P0420 confirmed + pending + testFailed
            ],
            "pcm_2m": [
                (bytes.fromhex("D20400"), 0x28),  # U1204 confirmed
            ],
            "cvt": [
                (bytes.fromhex("070000"), 0x2F),  # P0700 confirmed + pending + testFailed
                (bytes.fromhex("084700"), 0x2C),  # P0847 confirmed + pending
            ],
            "ecm": [],
        }
        self._avail_mask = 0x4E

    def _pad(self, raw: Sequence[int]) -> bytes:
        b = bytes(raw)
        if len(b) < 8:
            b += bytes([self.pad_byte]) * (8 - len(b))
        return b[:8]

    def _enqueue_isotp_payload(self, resp_id: int, req_id: int, payload: bytes) -> None:
        if len(payload) <= 7:
            frame = CanFrame(resp_id, self._pad([len(payload)] + list(payload)), True)
            self._rx_queue.append(frame)
            return

        total = len(payload)
        ff = CanFrame(
            resp_id,
            bytes([0x10 | ((total >> 8) & 0x0F), total & 0xFF]) + payload[:6],
            True,
        )
        cfs: List[CanFrame] = []
        idx = 6
        sn = 1
        while idx < total:
            chunk = payload[idx : idx + 7]
            cfs.append(CanFrame(resp_id, self._pad([0x20 | (sn & 0x0F)] + list(chunk)), True))
            idx += 7
            sn = (sn + 1) & 0x0F
        self._pending_tx_segments[(req_id, resp_id)] = cfs
        self._rx_queue.append(ff)

    def _handle_uds_request(self, mod: str, payload: bytes) -> Optional[bytes]:
        if not payload:
            return None
        sid = payload[0]

        if sid == 0x3E:  # TesterPresent
            return bytes([0x7E, payload[1] if len(payload) > 1 else 0x00])
        if sid == 0x10:  # DiagnosticSessionControl
            sub = payload[1] if len(payload) > 1 else 0x01
            return bytes([0x50, sub, 0x00, 0x32, 0x01, 0xF4])

        if sid == 0x19:  # ReadDTCInformation
            if len(payload) < 2:
                return bytes([0x7F, 0x19, 0x13])
            sub = payload[1]
            dtcs = self._dtcs[mod]
            if sub == 0x01:  # reportNumberOfDTCByStatusMask
                mask = payload[2] if len(payload) > 2 else 0xFF
                cnt = sum(1 for _, st in dtcs if st & mask)
                return bytes([0x59, 0x01, self._avail_mask, 0x01, (cnt >> 8) & 0xFF, cnt & 0xFF])
            if sub == 0x02:  # reportDTCByStatusMask
                mask = payload[2] if len(payload) > 2 else 0xFF
                out = bytearray([0x59, 0x02, self._avail_mask])
                for dtc3, st in dtcs:
                    if st & mask:
                        out.extend(dtc3)
                        out.append(st)
                return bytes(out)
            if sub == 0x0A:  # reportSupportedDTC
                out = bytearray([0x59, 0x0A, self._avail_mask])
                supported_map = {
                    "becm": ["0A2700", "0A7E00", "0A7F00", "0A9400", "144800", "C15500"],
                    "dmcm": ["0A9400", "0A1B00", "C10000"],
                    "pcm": ["042000", "056200", "D20400"],
                    "pcm_2m": ["042000", "070000", "D20400"],
                    "cvt": ["070000", "084700", "D20400"],
                    "ecm": ["042000", "056200"],
                }
                sample_supported = supported_map.get(mod, [])
                active = {d: st for d, st in dtcs}
                for h in sample_supported:
                    b3 = bytes.fromhex(h)
                    out.extend(b3)
                    out.append(active.get(b3, 0x00))
                return bytes(out)
            return bytes([0x7F, 0x19, 0x12])

        if sid in (0x03, 0x07, 0x0A):  # OBD Read DTCs (stored / pending / permanent)
            dtcs = self._dtcs[mod]
            if sid == 0x03:
                filt = [d[:2] for d, st in dtcs if st & 0x08]
            elif sid == 0x07:
                filt = [d[:2] for d, st in dtcs if st & 0x04]
            else:
                filt = []
            out = bytearray([sid + 0x40, len(filt)])
            for d2 in filt:
                out.extend(d2)
            return bytes(out)

        if sid == 0x14:  # ClearDiagnosticInformation (UDS)
            # Reflect firmware quirk: BECM omits 0x14 from UDS table -> NRC 0x11
            if mod == "becm":
                return bytes([0x7F, 0x14, 0x11])
            self._dtcs[mod].clear()
            return bytes([0x54])

        if sid == 0x04:  # OBD Clear/Reset Emission-Related Diagnostic Information
            self._dtcs[mod].clear()
            return bytes([0x44])

        return bytes([0x7F, sid, 0x11])

    def send(self, frame: CanFrame) -> None:
        pci = (frame.data[0] >> 4) & 0x0F
        if pci == 0x3:  # Flow Control from tester -> flush pending CFs for matching ECU
            for (req_id, resp_id), cfs in list(self._pending_tx_segments.items()):
                if req_id == frame.arb_id:
                    for cf in cfs:
                        self._rx_queue.append(cf)
                    del self._pending_tx_segments[(req_id, resp_id)]
            return

        payload: Optional[bytes] = None
        if pci == 0x0:
            length = frame.data[0] & 0x0F
            payload = frame.data[1 : 1 + length]
        elif pci == 0x1:
            total = ((frame.data[0] & 0x0F) << 8) | frame.data[1]
            self._rx_assemblies[frame.arb_id] = {"total": total, "buf": bytearray(frame.data[2:8])}
            # Send FlowControl back to tester (use matching rx_id)
            tx_to_rx = {int(v["tx_id"]): int(v["rx_id"]) for v in MODULES.values()}
            resp_id = tx_to_rx.get(frame.arb_id)
            if resp_id is not None:
                self._rx_queue.append(CanFrame(resp_id, self._pad([0x30, 0x00, 0x00]), True))
            return
        elif pci == 0x2:
            asm = self._rx_assemblies.get(frame.arb_id)
            if asm is None:
                return
            buf = asm["buf"]  # type: ignore[assignment]
            buf.extend(frame.data[1:8])
            total = asm["total"]  # type: ignore[assignment]
            if len(buf) >= total:
                payload = bytes(buf[:total])
                del self._rx_assemblies[frame.arb_id]
            else:
                return

        if payload is None:
            return

        tx_map = {int(v["tx_id"]): (k, int(v["rx_id"])) for k, v in MODULES.items()}
        if frame.arb_id in tx_map:
            targets = [tx_map[frame.arb_id]]
        elif frame.arb_id == FUNC_BROADCAST_ID:
            targets = [(k, int(MODULES[k]["rx_id"])) for k in ("becm", "dmcm", "pcm", "cvt")]
        else:
            return

        for mod, resp_id in targets:
            resp = self._handle_uds_request(mod, payload)
            if resp is not None:
                self._enqueue_isotp_payload(resp_id, frame.arb_id, resp)

    def recv(self, timeout: float = 1.0) -> Optional[CanFrame]:
        if self._rx_queue:
            return self._rx_queue.popleft()
        return None


class IsoTpClient:
    """Minimal dependency-free ISO-TP (ISO 15765-2) client over 29-bit CAN."""

    def __init__(self, transport: BaseTransport, pad_byte: int = 0xAA, verbose: bool = False):
        self.transport = transport
        self.pad_byte = pad_byte
        self.verbose = verbose

    def _pad(self, raw: Sequence[int]) -> bytes:
        b = bytes(raw)
        if len(b) < 8:
            b += bytes([self.pad_byte]) * (8 - len(b))
        return b[:8]

    def _send_frame(self, arb_id: int, raw: Sequence[int]) -> None:
        frame = CanFrame(arb_id=arb_id, data=self._pad(raw), is_extended=True)
        if self.verbose:
            print(f"  TX 0x{frame.arb_id:08X} [{len(frame.data)}] {frame.data.hex(' ').upper()}")
        self.transport.send(frame)

    def _recv_frame(self, expected_ids: Sequence[int], deadline: float) -> Optional[CanFrame]:
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            frame = self.transport.recv(timeout=min(remaining, 0.25))
            if frame is None:
                return None
            if frame.arb_id in expected_ids:
                if self.verbose:
                    print(f"  RX 0x{frame.arb_id:08X} [{len(frame.data)}] {frame.data.hex(' ').upper()}")
                return frame

    def _send_isotp(self, tx_id: int, rx_id: int, payload: bytes, timeout: float) -> None:
        if len(payload) <= 7:
            self._send_frame(tx_id, [len(payload)] + list(payload))
            return

        total = len(payload)
        self._send_frame(tx_id, [0x10 | ((total >> 8) & 0x0F), total & 0xFF] + list(payload[:6]))

        deadline = time.monotonic() + timeout
        fc = None
        while time.monotonic() < deadline:
            f = self._recv_frame([rx_id], deadline)
            if f is None:
                break
            if ((f.data[0] >> 4) & 0x0F) == 0x3:
                fc = f
                break
        if fc is None:
            raise TimeoutError(f"Timed out waiting for ISO-TP Flow Control on 0x{rx_id:08X}")

        bs = fc.data[1]
        st_min = fc.data[2]
        st_sec = (st_min / 1000.0) if st_min <= 0x7F else ((st_min - 0xF0) / 10000.0 if 0xF1 <= st_min <= 0xF9 else 0.0)

        idx = 6
        sn = 1
        sent_in_block = 0
        while idx < total:
            chunk = payload[idx : idx + 7]
            self._send_frame(tx_id, [0x20 | (sn & 0x0F)] + list(chunk))
            idx += 7
            sn = (sn + 1) & 0x0F
            sent_in_block += 1
            if st_sec > 0 and idx < total:
                time.sleep(st_sec)
            if bs > 0 and sent_in_block >= bs and idx < total:
                sent_in_block = 0
                dl = time.monotonic() + timeout
                while True:
                    f = self._recv_frame([rx_id], dl)
                    if f is None:
                        raise TimeoutError("Timed out waiting for subsequent ISO-TP Flow Control")
                    if ((f.data[0] >> 4) & 0x0F) == 0x3:
                        break

    def _recv_isotp_one(self, tx_id: int, rx_ids: Sequence[int], deadline: float) -> Optional[Tuple[int, bytes]]:
        assemblies: Dict[int, Tuple[int, bytearray, int]] = {}
        while True:
            frame = self._recv_frame(rx_ids, deadline)
            if frame is None:
                return None
            if not frame.data:
                continue
            pci = (frame.data[0] >> 4) & 0x0F
            if pci == 0x0:
                length = frame.data[0] & 0x0F
                return frame.arb_id, frame.data[1 : 1 + length]
            if pci == 0x1:
                total = ((frame.data[0] & 0x0F) << 8) | frame.data[1]
                buf = bytearray(frame.data[2:8])
                if len(buf) >= total:
                    return frame.arb_id, bytes(buf[:total])
                assemblies[frame.arb_id] = (total, buf, 1)
                self._send_frame(tx_id, [0x30, 0x00, 0x00])
            elif pci == 0x2 and frame.arb_id in assemblies:
                total, buf, expected_sn = assemblies[frame.arb_id]
                sn = frame.data[0] & 0x0F
                if sn != expected_sn:
                    raise RuntimeError(
                        f"ISO-TP sequence error on 0x{frame.arb_id:08X}: got {sn}, expected {expected_sn}"
                    )
                buf.extend(frame.data[1:8])
                if len(buf) >= total:
                    del assemblies[frame.arb_id]
                    return frame.arb_id, bytes(buf[:total])
                assemblies[frame.arb_id] = (total, buf, (expected_sn + 1) & 0x0F)

    def request(self, tx_id: int, rx_id: int, payload: bytes, timeout: float = 2.0) -> bytes:
        """Send an ISO-TP request and wait for the positive or final negative response."""
        self.transport.drain()
        self._send_isotp(tx_id, rx_id, payload, timeout)
        req_sid = payload[0]

        for _ in range(6):  # allow up to 5 ResponsePending (NRC 0x78) cycles
            deadline = time.monotonic() + timeout
            res = self._recv_isotp_one(tx_id, [rx_id], deadline)
            if res is None:
                raise TimeoutError(f"No ISO-TP response from 0x{rx_id:08X} for SID 0x{req_sid:02X}")
            _, resp = res
            if len(resp) >= 3 and resp[0] == 0x7F and resp[1] == req_sid and resp[2] == 0x78:
                continue
            if len(resp) >= 3 and resp[0] == 0x7F and resp[1] == req_sid:
                raise NegativeResponseError(req_sid, resp[2])
            return resp
        raise TimeoutError(f"Exceeded ResponsePending retries on 0x{rx_id:08X}")

    def request_functional(
        self,
        payload: bytes,
        rx_ids: Sequence[int],
        timeout: float = 1.2,
    ) -> Dict[int, bytes]:
        """Send a functional broadcast request on 0x18DB33F1 and collect replies."""
        self.transport.drain()
        self._send_frame(FUNC_BROADCAST_ID, [len(payload)] + list(payload))
        responses: Dict[int, bytes] = {}
        deadline = time.monotonic() + timeout
        while len(responses) < len(rx_ids):
            res = self._recv_isotp_one(FUNC_BROADCAST_ID, rx_ids, deadline)
            if res is None:
                break
            rid, resp = res
            responses[rid] = resp
        return responses


def read_dtc_count_uds(client: IsoTpClient, module_key: str, status_mask: int = 0xFF) -> Tuple[int, int]:
    """Query UDS 0x19 0x01 (reportNumberOfDTCByStatusMask). Returns (avail_mask, count)."""
    mod = MODULES[module_key]
    resp = client.request(int(mod["tx_id"]), int(mod["rx_id"]), bytes([0x19, 0x01, status_mask & 0xFF]))
    if len(resp) < 6 or resp[0] != 0x59 or resp[1] != 0x01:
        raise RuntimeError(f"Unexpected 0x19 0x01 response: {resp.hex(' ').upper()}")
    return resp[2], (resp[4] << 8) | resp[5]


def read_dtcs_uds(
    client: IsoTpClient,
    module_key: str,
    status_mask: int = 0xFF,
    subfunction: int = 0x02,
) -> Tuple[int, List[DtcRecord]]:
    """Query UDS 0x19 0x02 (by mask) or 0x19 0x0A (supported DTCs)."""
    mod = MODULES[module_key]
    req = bytes([0x19, 0x0A]) if subfunction == 0x0A else bytes([0x19, subfunction, status_mask & 0xFF])
    resp = client.request(int(mod["tx_id"]), int(mod["rx_id"]), req)
    if len(resp) < 3 or resp[0] != 0x59 or resp[1] != subfunction:
        raise RuntimeError(f"Unexpected 0x19 0x{subfunction:02X} response: {resp.hex(' ').upper()}")

    avail_mask = resp[2]
    records: List[DtcRecord] = []
    body = resp[3:]
    for i in range(0, len(body) - (len(body) % 4), 4):
        b0, b1, b2, st = body[i : i + 4]
        code, ftb = decode_dtc_3byte(b0, b1, b2)
        records.append(
            DtcRecord(
                code=code,
                raw_bytes=bytes([b0, b1, b2]),
                ftb=ftb,
                status=st,
                status_flags=decode_status_flags(st),
                description=HONDA_IMA_DTCS.get(code, ""),
                source=f"UDS 0x19 0x{subfunction:02X}",
            )
        )
    return avail_mask, records


def read_dtcs_obd(
    client: IsoTpClient,
    module_key: str,
    modes: Sequence[int] = (0x03, 0x07, 0x0A),
) -> List[DtcRecord]:
    """Query OBD-II DTC modes (0x03 stored, 0x07 pending, 0x0A permanent)."""
    mod = MODULES[module_key]
    mode_labels = {0x03: "OBD Mode 03 (Stored)", 0x07: "OBD Mode 07 (Pending)", 0x0A: "OBD Mode 0A (Permanent)"}
    records: List[DtcRecord] = []

    for mode in modes:
        try:
            resp = client.request(int(mod["tx_id"]), int(mod["rx_id"]), bytes([mode]))
        except NegativeResponseError:
            continue
        if not resp or resp[0] != (mode + 0x40):
            continue
        # Handle both [SID+40, count, dtc...] and [SID+40, dtc...] layouts
        data = resp[2:] if len(resp) >= 2 and len(resp) == 2 + 2 * resp[1] else resp[1:]
        for i in range(0, len(data) - (len(data) % 2), 2):
            b0, b1 = data[i], data[i + 1]
            if b0 == 0 and b1 == 0:
                continue
            code = decode_dtc_2byte(b0, b1)
            records.append(
                DtcRecord(
                    code=code,
                    raw_bytes=bytes([b0, b1]),
                    status_flags=["pending"] if mode == 0x07 else (["permanent"] if mode == 0x0A else ["confirmed"]),
                    description=HONDA_IMA_DTCS.get(code, ""),
                    source=mode_labels.get(mode, f"OBD 0x{mode:02X}"),
                )
            )
    return records


def clear_dtcs(client: IsoTpClient, module_key: str, method: str = "auto") -> str:
    """Clear DTCs on a module using UDS 0x14 and/or OBD-II Mode 0x04.

    Returns a short human-readable summary of the method that succeeded.
    """
    mod = MODULES[module_key]
    tx_id = int(mod["tx_id"])
    rx_id = int(mod["rx_id"])

    if method in ("auto", "uds"):
        try:
            resp = client.request(tx_id, rx_id, bytes([0x14, 0xFF, 0xFF, 0xFF]))
            if resp and resp[0] == 0x54:
                return "UDS 0x14 FF FF FF -> 0x54"
        except NegativeResponseError as err:
            if method == "uds" or err.nrc not in (0x11, 0x12, 0x7F):
                raise

    resp = client.request(tx_id, rx_id, bytes([0x04]))
    if resp and resp[0] == 0x44:
        return "OBD Mode 0x04 -> 0x44"
    raise RuntimeError(f"Unexpected clear response from {module_key}: {resp.hex(' ').upper()}")
