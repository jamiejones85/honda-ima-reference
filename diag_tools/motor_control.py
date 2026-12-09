#!/usr/bin/env python3
"""Standalone bench motor control utility for Honda IMA DMCM (1K001).

================================================================================
HIGH-VOLTAGE & ROTATING-MACHINERY SAFETY WARNING
================================================================================
This script transmits I-CAN command and keepalive frames directly to the Honda
IMA Drive Motor Control Module (DMCM, part 1K001) for CR-Z Lithium
(1K001-RTW-A220/A720) and CR-Z NiMH / Insight (1K001-RTW-A110, 1K001-RBJ-A040).

ONLY use this tool on:
  1. An isolated bench setup with mechanical load/safety guarding, OR
  2. A dedicated CAN gateway with the vehicle safely immobilized on jack stands
     and the factory ECM disconnected from the I-CAN bus.

NEVER inject 0x115 / 0x17D / 0x318 / 0x179 / 0x169 onto a live bus alongside
an active factory ECM or BECM (doing so creates bus contention and unpredictable
torque commands). Positive torque (+Nm) commands motoring/assist; negative
torque (-Nm) commands regenerative braking.
================================================================================
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import queue
import signal
import struct
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

try:
    import can  # type: ignore
except ImportError:
    can = None


CAN_ID_CMD_115 = 0x115  # ECM -> DMCM torque & mode command (DLC 8)
CAN_ID_ECM_17D = 0x17D  # ECM -> DMCM engine RPM / temp / flags (DLC 8)
CAN_ID_ECM_318 = 0x318  # ECM -> DMCM keepalive / status (DLC 7)
CAN_ID_BECM_179 = 0x179  # BECM -> DMCM power limits & interlocks (DLC 8)
CAN_ID_BECM_169 = 0x169  # BECM -> DMCM Lithium short-term limits (DLC 8)

CAN_ID_DMCM_111 = 0x111  # DMCM -> ECM/BECM status (DLC 7)
CAN_ID_DMCM_141 = 0x141  # DMCM -> ECM/BECM telemetry (DLC 8)
CAN_ID_DMCM_143 = 0x143  # DMCM -> ECM/BECM status (DLC 4)
CAN_ID_DMCM_19C = 0x19C  # DMCM -> BECM status (DLC 8)

TORQUE_LSB_NM = 0.02
MAX_FIRMWARE_TORQUE_NM = 100.0

PLATFORM_DEFAULTS: Dict[str, Dict[str, Any]] = {
    "lithium": {
        "name": "CR-Z Lithium (1K001-RTW-A220 / A720)",
        "discharge_limit_w": 15000,
        "charge_limit_w": -13500,
        "send_0x169": True,
    },
    "nimh": {
        "name": "CR-Z NiMH / Insight (1K001-RTW-A110 / 1K001-RBJ-A040)",
        "discharge_limit_w": 10000,
        "charge_limit_w": -10000,
        "send_0x169": False,
    },
}


def honda_checksum(can_id: int, data_without_chk: Sequence[int]) -> int:
    """Compute the Honda 4-bit CAN checksum for an 11-bit CAN frame."""
    if not data_without_chk:
        raise ValueError("Frame must contain at least 1 byte")
    buf = list(data_without_chk)
    buf[-1] &= 0xF0
    nibble_sum = sum(((b >> 4) & 0xF) + (b & 0xF) for b in buf)
    id_sum = ((can_id >> 8) & 0xF) + ((can_id >> 4) & 0xF) + (can_id & 0xF)
    return (16 - ((nibble_sum + id_sum + 8) % 16)) % 16


def verify_honda_checksum(can_id: int, data: Sequence[int]) -> bool:
    """Return True if the frame satisfies (nibble_sum(data) + nibble_sum(id)) % 16 == 8."""
    if not data:
        return False
    nibble_sum = sum(((b >> 4) & 0xF) + (b & 0xF) for b in data)
    id_sum = ((can_id >> 8) & 0xF) + ((can_id >> 4) & 0xF) + (can_id & 0xF)
    return ((nibble_sum + id_sum) % 16) == 8


def _finalize_frame(can_id: int, buf: List[int], counter: int, upper_flags: int = 0x00) -> bytes:
    """Pack 2-bit rolling counter in [5:4], optional [7:6] flags, and Honda checksum in [3:0]."""
    buf[-1] = (upper_flags & 0xC0) | ((counter & 0x03) << 4)
    buf[-1] |= honda_checksum(can_id, buf)
    return bytes(buf)


def encode_0x115(
    torque_nm: float,
    enable: bool,
    counter: int,
    mode_byte: int = 0x21,
    special_mode: int = 0,
    b5_extra: int = 0,
    b6: int = 0,
) -> bytes:
    """Encode 0x115 (ECM -> DMCM torque & mode command, DLC 8).

    Verified from 1K001-RTW-A220-M1 (0x5f9dc) and 1K001-RTW-A110-M1 (0x5dfaa):
      B0: Mode byte (0x00 standby, 0x21 active torque control)
      B1..B2: Torque target (int16 BE, 0.02 Nm/LSB, clamped to +/-100.00 Nm)
      B3..B4: Unused (0x00, 0x00)
      B5: Enable & submode flags (bit 0 = enable, bit 1/3 select 0x1a668 idx 2/3, bit 6 status)
      B6: Unlabelled byte (default 0x00)
      B7: [5:4] rolling counter (0..3), [3:0] Honda 4-bit checksum
    """
    if not enable:
        b0 = 0x00
        raw_torque = 0
        b5 = b5_extra & ~0x0B
    else:
        clamped_nm = max(-MAX_FIRMWARE_TORQUE_NM, min(MAX_FIRMWARE_TORQUE_NM, torque_nm))
        raw_torque = int(round(clamped_nm / TORQUE_LSB_NM))
        raw_torque = max(-5000, min(5000, raw_torque))
        b0 = mode_byte & 0xFF
        mode_bits = 0x01
        if special_mode == 1:
            mode_bits |= 0x02
        elif special_mode == 2:
            mode_bits |= 0x08
        b5 = (mode_bits | b5_extra) & 0xFF

    b1, b2 = struct.pack(">h", raw_torque)
    buf = [b0, b1, b2, 0x00, 0x00, b5, b6 & 0xFF, 0x00]
    return _finalize_frame(CAN_ID_CMD_115, buf, counter)


def encode_0x17d(
    rpm: int,
    temp_c: int,
    counter: int,
    b2: int = 0,
    b4: int = 0,
    b56: int = 0,
    b7_flags: int = 0,
) -> bytes:
    """Encode 0x17D (ECM -> DMCM status frame, DLC 8) per 0x5fb1c and PCM 0xd5150."""
    rpm_clamped = max(0, min(0xFFFF, int(rpm)))
    temp_raw = max(0, min(255, int(temp_c) + 40))
    b0, b1 = struct.pack(">H", rpm_clamped)
    b5, b6 = struct.pack(">H", int(b56) & 0xFFFF)
    buf = [b0, b1, b2 & 0xFF, temp_raw, b4 & 0xFF, b5, b6, 0x00]
    return _finalize_frame(CAN_ID_ECM_17D, buf, counter, upper_flags=b7_flags & 0x40)


def encode_0x318(counter: int, b0: int = 0, b1: int = 0, b5: int = 0) -> bytes:
    """Encode 0x318 (ECM -> DMCM keepalive frame, DLC 7) per 0x5fc0c."""
    buf = [b0 & 0xFF, b1 & 0xFF, 0x00, 0x00, 0x00, b5 & 0xFF, 0x00]
    return _finalize_frame(CAN_ID_ECM_318, buf, counter)


def encode_0x179(
    discharge_limit_w: int,
    charge_limit_w: int,
    counter: int,
    b4: int = 0,
    b5: int = 0,
    b6: int = 0,
    b7_flags: int = 0,
) -> bytes:
    """Encode 0x179 (BECM -> DMCM power limits & interlocks, DLC 8) per 0x5fab4."""
    dis_raw = max(-32768, min(32767, int(round(discharge_limit_w / 10.0))))
    chg_raw = max(-32768, min(32767, int(round(charge_limit_w / 10.0))))
    b0, b1, b2, b3 = struct.pack(">hh", dis_raw, chg_raw)
    buf = [b0, b1, b2, b3, b4 & 0xFF, b5 & 0xFF, b6 & 0xFF, 0x00]
    return _finalize_frame(CAN_ID_BECM_179, buf, counter, upper_flags=b7_flags & 0xC0)


def encode_0x169(
    discharge_limit_w: int,
    charge_limit_w: int,
    counter: int,
    secondary_limit_w: Optional[int] = None,
    b6: int = 0,
) -> bytes:
    """Encode 0x169 (Lithium BECM -> DMCM short-term power limits, DLC 8) per 0x5fc5c."""
    sec_w = discharge_limit_w if secondary_limit_w is None else secondary_limit_w
    sec_raw = max(-32768, min(32767, int(round(sec_w / 10.0))))
    dis_raw = max(-32768, min(32767, int(round(discharge_limit_w / 10.0))))
    chg_raw = max(-32768, min(32767, int(round(charge_limit_w / 10.0))))
    b0, b1, b2, b3, b4, b5 = struct.pack(">hhh", sec_raw, dis_raw, chg_raw)
    buf = [b0, b1, b2, b3, b4, b5, b6 & 0xFF, 0x00]
    return _finalize_frame(CAN_ID_BECM_169, buf, counter)


def decode_dmcm_frame(can_id: int, data: bytes) -> Optional[Dict[str, Any]]:
    """Decode known DMCM TX telemetry frames (0x111, 0x141, 0x143, 0x19C)."""
    chk_ok = verify_honda_checksum(can_id, data)
    if can_id == CAN_ID_DMCM_111 and len(data) == 7:
        w0_flag = bool(data[0] & 0x80)
        w0_val = struct.unpack_from(">H", data, 0)[0] & 0x7FFF
        w1 = struct.unpack_from(">h", data, 2)[0]
        return {
            "id": can_id,
            "checksum_ok": chk_ok,
            "counter": (data[6] >> 4) & 0x03,
            "active_flag": w0_flag,
            "w0": w0_val,
            "w1": w1,
            "b4": data[4],
            "b5": data[5],
            "b6_flags": (data[6] >> 6) & 0x03,
        }
    if can_id == CAN_ID_DMCM_141 and len(data) == 8:
        w0, w1, w2 = struct.unpack_from(">hhh", data, 0)
        return {
            "id": can_id,
            "checksum_ok": chk_ok,
            "counter": (data[7] >> 4) & 0x03,
            "w0": w0,
            "w1": w1,
            "w2": w2,
            "status_byte": data[6],
            "b7_flags": (data[7] >> 6) & 0x03,
        }
    if can_id == CAN_ID_DMCM_143 and len(data) == 4:
        return {
            "id": can_id,
            "checksum_ok": chk_ok,
            "counter": (data[3] >> 4) & 0x03,
            "b0": data[0],
            "b1": data[1],
            "b2": data[2],
            "b3_flags": (data[3] >> 6) & 0x03,
        }
    if can_id == CAN_ID_DMCM_19C and len(data) == 8:
        return {
            "id": can_id,
            "checksum_ok": chk_ok,
            "counter": (data[7] >> 4) & 0x03,
            "raw_hex": data.hex(" ").upper(),
        }
    return None


class CanTransport:
    """Abstract 11-bit standard CAN transport."""

    def send(self, can_id: int, data: bytes) -> None:
        raise NotImplementedError

    def recv(self, timeout_s: float = 0.002) -> Optional[Tuple[int, bytes]]:
        raise NotImplementedError

    def close(self) -> None:
        pass


class CanBusTransport(CanTransport):
    """Live CAN bus transport backed by python-can (standard 11-bit frames)."""

    def __init__(self, interface: str, channel: str, bitrate: int) -> None:
        if can is None:
            raise RuntimeError(
                "python-can is not installed. Run 'pip install -r diag_tools/requirements.txt' "
                "or pass --mock for offline testing."
            )
        self.bus = can.interface.Bus(interface=interface, channel=channel, bitrate=bitrate)

    def send(self, can_id: int, data: bytes) -> None:
        assert can is not None
        msg = can.Message(arbitration_id=can_id, data=data, is_extended_id=False)
        self.bus.send(msg)

    def recv(self, timeout_s: float = 0.002) -> Optional[Tuple[int, bytes]]:
        msg = self.bus.recv(timeout=timeout_s)
        if msg is None or msg.is_extended_id:
            return None
        return int(msg.arbitration_id), bytes(msg.data)

    def close(self) -> None:
        self.bus.shutdown()


class MockDmcmBenchTransport(CanTransport):
    """Offline simulated DMCM bench unit validating Honda checksums, counters, and torque."""

    def __init__(self, platform: str = "lithium") -> None:
        self.platform = platform
        self.last_counters: Dict[int, int] = {}
        self.bad_checksums = 0
        self.rx_counts: Dict[int, int] = {}
        self.tx_counter = 0
        self.enabled = False
        self.mode_byte = 0x00
        self.commanded_torque_nm = 0.0
        self.discharge_limit_w = 0
        self.charge_limit_w = 0
        self.short_term_discharge_w = 0
        self.short_term_charge_w = 0
        self.ecm_rpm = 0
        self.ecm_temp_c = 25
        self._out_queue: "queue.Queue[Tuple[int, bytes]]" = queue.Queue()

    def send(self, can_id: int, data: bytes) -> None:
        self.rx_counts[can_id] = self.rx_counts.get(can_id, 0) + 1
        if not verify_honda_checksum(can_id, data):
            self.bad_checksums += 1
            return

        ctr_idx = len(data) - 1
        ctr = (data[ctr_idx] >> 4) & 0x03
        self.last_counters[can_id] = ctr

        if can_id == CAN_ID_CMD_115 and len(data) == 8:
            self.mode_byte = data[0]
            raw_torque = struct.unpack_from(">h", data, 1)[0]
            enable_bit = bool(data[5] & 0x01)
            self.enabled = enable_bit and (self.mode_byte == 0x21)
            if self.enabled:
                self.commanded_torque_nm = max(
                    -MAX_FIRMWARE_TORQUE_NM,
                    min(MAX_FIRMWARE_TORQUE_NM, raw_torque * TORQUE_LSB_NM),
                )
            else:
                self.commanded_torque_nm = 0.0
            self._emit_dmcm_telemetry()
        elif can_id == CAN_ID_BECM_179 and len(data) == 8:
            dis_raw, chg_raw = struct.unpack_from(">hh", data, 0)
            self.discharge_limit_w = dis_raw * 10
            self.charge_limit_w = chg_raw * 10
        elif can_id == CAN_ID_BECM_169 and len(data) == 8:
            _, dis_raw, chg_raw = struct.unpack_from(">hhh", data, 0)
            self.short_term_discharge_w = dis_raw * 10
            self.short_term_charge_w = chg_raw * 10
        elif can_id == CAN_ID_ECM_17D and len(data) == 8:
            self.ecm_rpm = struct.unpack_from(">H", data, 0)[0]
            self.ecm_temp_c = int(data[3]) - 40

    def _emit_dmcm_telemetry(self) -> None:
        ctr = self.tx_counter & 0x03
        self.tx_counter = (self.tx_counter + 1) & 0x03

        # 0x111: reflect active flag & torque feedback word (0.01 Nm/LSB in w1)
        trq_001 = int(round(self.commanded_torque_nm * 100.0))
        b01 = struct.pack(">H", (0x8000 if self.enabled else 0x0000) | (1000 if self.enabled else 0))
        b23 = struct.pack(">h", trq_001)
        f111 = _finalize_frame(CAN_ID_DMCM_111, [b01[0], b01[1], b23[0], b23[1], 0x01 if self.enabled else 0x00, 0x00, 0x00], ctr)
        self._out_queue.put((CAN_ID_DMCM_111, f111))

        # 0x141: report simulated RPM, torque word, and DC bus voltage word
        bus_v_word = 1440  # 144.0 V * 10
        p141 = list(struct.pack(">hhh", self.ecm_rpm, trq_001, bus_v_word))
        p141.extend([0x01 if self.enabled else 0x00, 0x00])
        f141 = _finalize_frame(CAN_ID_DMCM_141, p141, ctr)
        self._out_queue.put((CAN_ID_DMCM_141, f141))

    def recv(self, timeout_s: float = 0.002) -> Optional[Tuple[int, bytes]]:
        try:
            return self._out_queue.get(timeout=min(timeout_s, 0.001))
        except queue.Empty:
            return None


@dataclass
class BenchConfig:
    platform: str = "lithium"
    max_torque_nm: float = 15.0
    ramp_rate_nm_s: float = 10.0
    rate_hz: float = 100.0
    discharge_limit_w: int = 15000
    charge_limit_w: int = -13500
    ecm_rpm: int = 0
    ecm_temp_c: int = 25
    cmd_mode: int = 0x21
    special_mode: int = 0
    x115_b5_extra: int = 0
    x17d_b2: int = 0
    x17d_b4: int = 0
    x17d_b56: int = 0
    x17d_b7_flags: int = 0
    x318_divider: int = 10
    x179_b4: int = 0
    x179_b5: int = 0
    x179_b6: int = 0
    x179_b7_flags: int = 0
    send_becm: bool = True
    send_ecm_aux: bool = True
    verbose: bool = False


@dataclass
class BenchState:
    enabled: bool = False
    target_torque_nm: float = 0.0
    current_torque_nm: float = 0.0
    ecm_rpm: int = 0
    ecm_temp_c: int = 25
    counters: Dict[int, int] = field(default_factory=dict)
    tick: int = 0
    tx_frames: int = 0
    latest_telemetry: Dict[int, Dict[str, Any]] = field(default_factory=dict)


class BenchController:
    """Coordinates cyclic I-CAN frame transmission, torque ramping, and safe shutdown."""

    def __init__(self, transport: CanTransport, config: BenchConfig) -> None:
        self.transport = transport
        self.config = config
        self.state = BenchState(ecm_rpm=config.ecm_rpm, ecm_temp_c=config.ecm_temp_c)
        self._lock = threading.Lock()
        self._stop_event = threading.Event()

    def _next_counter(self, can_id: int) -> int:
        ctr = self.state.counters.get(can_id, 0)
        self.state.counters[can_id] = (ctr + 1) & 0x03
        return ctr

    def clamp_torque(self, torque_nm: float) -> float:
        limit = min(MAX_FIRMWARE_TORQUE_NM, abs(self.config.max_torque_nm))
        return max(-limit, min(limit, torque_nm))

    def set_command(self, enabled: Optional[bool] = None, target_torque_nm: Optional[float] = None) -> float:
        with self._lock:
            if enabled is not None:
                self.state.enabled = enabled
                if not enabled:
                    self.state.target_torque_nm = 0.0
                    self.state.current_torque_nm = 0.0
            if target_torque_nm is not None:
                clamped = self.clamp_torque(target_torque_nm)
                self.state.target_torque_nm = clamped
            return self.state.target_torque_nm

    def set_ecm_params(self, rpm: Optional[int] = None, temp_c: Optional[int] = None) -> None:
        with self._lock:
            if rpm is not None:
                self.state.ecm_rpm = max(0, min(8000, rpm))
            if temp_c is not None:
                self.state.ecm_temp_c = max(-40, min(150, temp_c))

    def get_snapshot(self) -> Tuple[bool, float, float, int, int, Dict[int, Dict[str, Any]]]:
        with self._lock:
            return (
                self.state.enabled,
                self.state.target_torque_nm,
                self.state.current_torque_nm,
                self.state.ecm_rpm,
                self.state.tx_frames,
                dict(self.state.latest_telemetry),
            )

    def _transmit(self, can_id: int, payload: bytes) -> None:
        self.transport.send(can_id, payload)
        self.state.tx_frames += 1
        if self.config.verbose:
            print(f"TX 0x{can_id:03X} [{len(payload)}] {payload.hex(' ').upper()}")

    def step(self, dt_s: float) -> None:
        """Advance ramp by dt_s, send one cycle of I-CAN frames, and drain RX telemetry."""
        with self._lock:
            if self.state.enabled:
                delta = self.state.target_torque_nm - self.state.current_torque_nm
                max_step = max(0.0, self.config.ramp_rate_nm_s * dt_s)
                if abs(delta) <= max_step:
                    self.state.current_torque_nm = self.state.target_torque_nm
                elif delta > 0:
                    self.state.current_torque_nm += max_step
                else:
                    self.state.current_torque_nm -= max_step
                cmd_torque = self.state.current_torque_nm
            else:
                self.state.current_torque_nm = 0.0
                cmd_torque = 0.0

            f115 = encode_0x115(
                torque_nm=cmd_torque,
                enable=self.state.enabled,
                counter=self._next_counter(CAN_ID_CMD_115),
                mode_byte=self.config.cmd_mode,
                special_mode=self.config.special_mode,
                b5_extra=self.config.x115_b5_extra,
            )
            self._transmit(CAN_ID_CMD_115, f115)

            if self.config.send_ecm_aux:
                f17d = encode_0x17d(
                    rpm=self.state.ecm_rpm,
                    temp_c=self.state.ecm_temp_c,
                    counter=self._next_counter(CAN_ID_ECM_17D),
                    b2=self.config.x17d_b2,
                    b4=self.config.x17d_b4,
                    b56=self.config.x17d_b56,
                    b7_flags=self.config.x17d_b7_flags,
                )
                self._transmit(CAN_ID_ECM_17D, f17d)

                divider = max(1, int(self.config.x318_divider))
                if (self.state.tick % divider) == 0:
                    f318 = encode_0x318(counter=self._next_counter(CAN_ID_ECM_318))
                    self._transmit(CAN_ID_ECM_318, f318)

            if self.config.send_becm:
                f179 = encode_0x179(
                    discharge_limit_w=self.config.discharge_limit_w,
                    charge_limit_w=self.config.charge_limit_w,
                    counter=self._next_counter(CAN_ID_BECM_179),
                    b4=self.config.x179_b4,
                    b5=self.config.x179_b5,
                    b6=self.config.x179_b6,
                    b7_flags=self.config.x179_b7_flags,
                )
                self._transmit(CAN_ID_BECM_179, f179)

                if PLATFORM_DEFAULTS[self.config.platform]["send_0x169"]:
                    f169 = encode_0x169(
                        discharge_limit_w=self.config.discharge_limit_w,
                        charge_limit_w=self.config.charge_limit_w,
                        counter=self._next_counter(CAN_ID_BECM_169),
                    )
                    self._transmit(CAN_ID_BECM_169, f169)

            self.state.tick += 1

        while True:
            rx = self.transport.recv(timeout_s=0.0)
            if rx is None:
                break
            rx_id, rx_data = rx
            decoded = decode_dmcm_frame(rx_id, rx_data)
            if decoded is not None:
                with self._lock:
                    self.state.latest_telemetry[rx_id] = decoded
                if self.config.verbose and rx_id in (CAN_ID_DMCM_111, CAN_ID_DMCM_141):
                    print(f"RX 0x{rx_id:03X} [{len(rx_data)}] {rx_data.hex(' ').upper()} -> {decoded}")

    def safe_shutdown(self) -> None:
        """Zero torque, disable inverter, and send 5 explicit standby 0x115 frames."""
        with self._lock:
            self.state.enabled = False
            self.state.target_torque_nm = 0.0
            self.state.current_torque_nm = 0.0
            for _ in range(5):
                f115 = encode_0x115(
                    torque_nm=0.0,
                    enable=False,
                    counter=self._next_counter(CAN_ID_CMD_115),
                )
                self._transmit(CAN_ID_CMD_115, f115)
                time.sleep(0.01)


def _confirm_hv_safety(args: argparse.Namespace) -> bool:
    """Require explicit HV safety acknowledgement before sending live enable commands."""
    if args.mock or args.i_understand_hv_safety:
        return True
    if not args.enable and not args.interactive:
        return True
    if not sys.stdin.isatty():
        print(
            "ERROR: Live torque enable requires --i-understand-hv-safety when stdin is not interactive.",
            file=sys.stderr,
        )
        return False
    print(
        "\n[SAFETY CHECK] Live DMCM bus control selected on "
        f"{args.interface}:{args.channel} ({PLATFORM_DEFAULTS[args.platform]['name']}).\n"
        "Ensure high-voltage isolation / mechanical immobilization and no factory ECM contention."
    )
    reply = input("Type YES to continue: ").strip()
    return reply == "YES"


def _run_interactive(controller: BenchController, initial_enable: bool, initial_torque: float) -> int:
    """Run cyclic TX/RX in a background thread with an interactive stdin console."""
    controller.set_command(enabled=initial_enable, target_torque_nm=initial_torque if initial_enable else 0.0)
    period_s = 1.0 / max(10.0, controller.config.rate_hz)

    def tx_loop() -> None:
        next_t = time.monotonic()
        while not controller._stop_event.is_set():
            controller.step(period_s)
            next_t += period_s
            sleep_s = next_t - time.monotonic()
            if sleep_s > 0:
                controller._stop_event.wait(sleep_s)
            else:
                next_t = time.monotonic()

    worker = threading.Thread(target=tx_loop, daemon=True)
    worker.start()
    print(
        "Interactive DMCM bench console ready. Commands:\n"
        "  enable          Enable torque command mode (0x21, B5 bit0=1)\n"
        "  disable | stop  Zero torque and switch 0x115 to standby\n"
        "  t <Nm>          Set target torque in Nm (clamped to +/-max-torque)\n"
        "  rpm <val>       Set simulated 0x17D engine RPM\n"
        "  status          Show current state and latest DMCM telemetry\n"
        "  q | quit        Ramp down, disable, and exit"
    )
    try:
        while not controller._stop_event.is_set():
            try:
                line = input("dmcm> ")
            except EOFError:
                break
            parts = line.strip().split()
            if not parts:
                continue
            cmd = parts[0].lower()
            if cmd in ("q", "quit", "exit"):
                break
            if cmd == "enable":
                controller.set_command(enabled=True)
                print("Inverter command ENABLED (target torque maintained/clamped).")
            elif cmd in ("disable", "stop"):
                controller.set_command(enabled=False, target_torque_nm=0.0)
                print("Inverter command DISABLED (standby 0.00 Nm).")
            elif cmd == "t" and len(parts) == 2:
                try:
                    req = float(parts[1])
                except ValueError:
                    print("Invalid torque value.")
                    continue
                clamped = controller.set_command(target_torque_nm=req)
                if abs(clamped - req) > 1e-6:
                    print(f"Target torque clamped to {clamped:+.2f} Nm (max-torque={controller.config.max_torque_nm:.2f} Nm).")
                else:
                    print(f"Target torque set to {clamped:+.2f} Nm.")
            elif cmd == "rpm" and len(parts) == 2:
                try:
                    controller.set_ecm_params(rpm=int(parts[1]))
                    print(f"Simulated 0x17D RPM set to {controller.state.ecm_rpm}.")
                except ValueError:
                    print("Invalid RPM value.")
            elif cmd == "status":
                en, tgt, cur, rpm, txc, telem = controller.get_snapshot()
                print(
                    f"enabled={en} target={tgt:+.2f} Nm actual_cmd={cur:+.2f} Nm "
                    f"rpm={rpm} tx_frames={txc}"
                )
                for cid in sorted(telem):
                    print(f"  0x{cid:03X}: {telem[cid]}")
            else:
                print("Unknown command. Use: enable, disable, stop, t <Nm>, rpm <val>, status, q")
    finally:
        controller._stop_event.set()
        worker.join(timeout=1.0)
        controller.safe_shutdown()
    return 0


def _run_timed(controller: BenchController, enable: bool, torque_nm: float, duration_s: float) -> int:
    """Execute timed torque run: ramp up -> hold -> ramp down -> safe disable."""
    period_s = 1.0 / max(10.0, controller.config.rate_hz)
    target = controller.clamp_torque(torque_nm) if enable else 0.0
    if enable and abs(target - torque_nm) > 1e-6:
        print(
            f"NOTE: Requested torque {torque_nm:+.2f} Nm clamped to safety limit {target:+.2f} Nm "
            f"(--max-torque {controller.config.max_torque_nm:.2f} Nm)."
        )

    controller.set_command(enabled=enable, target_torque_nm=target)
    start_t = time.monotonic()
    try:
        while not controller._stop_event.is_set():
            elapsed = time.monotonic() - start_t
            if duration_s > 0 and elapsed >= duration_s:
                break
            controller.step(period_s)
            time.sleep(period_s)

        # Ramp gracefully back to 0.0 Nm before disabling if torque is nonzero
        _, _, cur, _, _, _ = controller.get_snapshot()
        if enable and abs(cur) > 0.05:
            controller.set_command(target_torque_nm=0.0)
            ramp_start = time.monotonic()
            max_ramp_s = abs(cur) / max(1.0, controller.config.ramp_rate_nm_s) + 0.25
            while not controller._stop_event.is_set():
                _, _, cur, _, _, _ = controller.get_snapshot()
                if abs(cur) <= 0.02 or (time.monotonic() - ramp_start) >= max_ramp_s:
                    break
                controller.step(period_s)
                time.sleep(period_s)
    finally:
        controller.safe_shutdown()
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Honda IMA DMCM (1K001) bench motor control & I-CAN emulator over 11-bit CAN.",
    )
    parser.add_argument(
        "--platform",
        choices=["lithium", "nimh"],
        default="lithium",
        help="Target IMA platform (lithium = CR-Z Li; nimh = CR-Z NiMH / Insight)",
    )
    parser.add_argument("--enable", action="store_true", help="Enable active torque command mode (B0=0x21, B5 bit0=1)")
    parser.add_argument("--torque", type=float, default=0.0, help="Target torque in Nm (+ assist, - regen; default: 0.0)")
    parser.add_argument("--max-torque", type=float, default=15.0, help="Symmetric safety torque clamp in Nm (default: 15.0, max: 100.0)")
    parser.add_argument("--ramp-rate", type=float, default=10.0, help="Torque ramp rate in Nm/s (default: 10.0)")
    parser.add_argument("--duration", type=float, default=5.0, help="Hold duration in seconds (0 = until Ctrl+C; default: 5.0)")
    parser.add_argument("--rate-hz", type=float, default=100.0, help="CAN transmit loop rate in Hz (default: 100.0)")
    parser.add_argument("--discharge-limit-w", type=int, default=None, help="Simulated 0x179/0x169 discharge power limit (W)")
    parser.add_argument("--charge-limit-w", type=int, default=None, help="Simulated 0x179/0x169 regen/charge limit (W, negative)")
    parser.add_argument("--ecm-rpm", type=int, default=0, help="Simulated 0x17D engine RPM (default: 0)")
    parser.add_argument("--ecm-temp-c", type=int, default=25, help="Simulated 0x17D temperature in degC (default: 25)")
    parser.add_argument("--cmd-mode", type=lambda x: int(x, 0), default=0x21, help="0x115 B0 mode byte (default: 0x21)")
    parser.add_argument("--special-mode", type=int, choices=[0, 1, 2], default=0, help="0x115 B5 submode bits: 0=normal, 1=bit1, 2=bit3")
    parser.add_argument("--x115-b5-extra", type=lambda x: int(x, 0), default=0x00, help="Extra OR mask for 0x115 B5 flags")
    parser.add_argument("--x17d-b2", type=lambda x: int(x, 0), default=0x00, help="Raw 0x17D B2 status/interlock byte")
    parser.add_argument("--x17d-b4", type=lambda x: int(x, 0), default=0x00, help="Raw 0x17D B4 status/interlock byte")
    parser.add_argument("--x17d-b56", type=lambda x: int(x, 0), default=0x0000, help="Raw 0x17D B5..B6 uint16 BE word (default: 0x0000)")
    parser.add_argument("--x17d-b7-flags", type=lambda x: int(x, 0), default=0x00, help="Raw 0x17D B7[7:6] flag mask")
    parser.add_argument("--x318-divider", type=int, default=10, help="Transmit 0x318 every N cycles (default: 10 per PCM 0xd5222)")
    parser.add_argument("--x179-b4", type=lambda x: int(x, 0), default=0x00, help="Raw 0x179 B4 status/interlock byte")
    parser.add_argument("--x179-b5", type=lambda x: int(x, 0), default=0x00, help="Raw 0x179 B5 status byte")
    parser.add_argument("--x179-b6", type=lambda x: int(x, 0), default=0x00, help="Raw 0x179 B6 status/interlock byte")
    parser.add_argument("--x179-b7-flags", type=lambda x: int(x, 0), default=0x00, help="Raw 0x179 B7[7:6] flag mask")
    parser.add_argument("--no-becm", action="store_true", help="Do not transmit simulated BECM 0x179/0x169 frames")
    parser.add_argument("--no-ecm-aux", action="store_true", help="Do not transmit simulated ECM 0x17D/0x318 frames")
    parser.add_argument("--interactive", action="store_true", help="Open interactive bench console while streaming frames")
    parser.add_argument("--interface", default="socketcan", help="python-can interface (default: socketcan)")
    parser.add_argument("--channel", default="can1", help="CAN channel (default: can1 for I-CAN)")
    parser.add_argument("--bitrate", type=int, default=500000, help="CAN bus bitrate in bps (default: 500000)")
    parser.add_argument("--mock", action="store_true", help="Run against built-in offline MockDmcmBenchTransport")
    parser.add_argument("--verbose", action="store_true", help="Print every TX and decoded RX CAN frame")
    parser.add_argument(
        "--i-understand-hv-safety",
        action="store_true",
        help="Required acknowledgement for non-interactive live --enable runs",
    )
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if not _confirm_hv_safety(args):
        print("Aborted by user / missing HV safety acknowledgement.", file=sys.stderr)
        return 2

    defaults = PLATFORM_DEFAULTS[args.platform]
    discharge_w = defaults["discharge_limit_w"] if args.discharge_limit_w is None else args.discharge_limit_w
    charge_w = defaults["charge_limit_w"] if args.charge_limit_w is None else args.charge_limit_w

    config = BenchConfig(
        platform=args.platform,
        max_torque_nm=min(MAX_FIRMWARE_TORQUE_NM, abs(args.max_torque)),
        ramp_rate_nm_s=max(0.1, abs(args.ramp_rate)),
        rate_hz=args.rate_hz,
        discharge_limit_w=discharge_w,
        charge_limit_w=charge_w,
        ecm_rpm=args.ecm_rpm,
        ecm_temp_c=args.ecm_temp_c,
        cmd_mode=args.cmd_mode,
        special_mode=args.special_mode,
        x115_b5_extra=args.x115_b5_extra,
        x17d_b2=args.x17d_b2,
        x17d_b4=args.x17d_b4,
        x17d_b56=args.x17d_b56,
        x17d_b7_flags=args.x17d_b7_flags,
        x318_divider=args.x318_divider,
        x179_b4=args.x179_b4,
        x179_b5=args.x179_b5,
        x179_b6=args.x179_b6,
        x179_b7_flags=args.x179_b7_flags,
        send_becm=not args.no_becm,
        send_ecm_aux=not args.no_ecm_aux,
        verbose=args.verbose,
    )

    transport: CanTransport = (
        MockDmcmBenchTransport(platform=args.platform)
        if args.mock
        else CanBusTransport(interface=args.interface, channel=args.channel, bitrate=args.bitrate)
    )
    controller = BenchController(transport, config)

    def _on_signal(_signum: int, _frame: Any) -> None:
        controller._stop_event.set()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        if args.interactive:
            rc = _run_interactive(controller, args.enable, args.torque)
        else:
            rc = _run_timed(controller, args.enable, args.torque, args.duration)
    finally:
        transport.close()

    _, _, _, _, tx_frames, telem = controller.get_snapshot()
    if isinstance(transport, MockDmcmBenchTransport):
        print(
            f"[MOCK SUMMARY] platform={args.platform} tx_frames={tx_frames} "
            f"bad_checksums={transport.bad_checksums} final_enabled={transport.enabled} "
            f"final_torque={transport.commanded_torque_nm:+.2f} Nm rx_counts={transport.rx_counts}"
        )
    else:
        print(f"Completed safely: tx_frames={tx_frames}, telemetry_ids={[hex(k) for k in sorted(telem)]}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
