#!/usr/bin/env python3
"""Clear Diagnostic Trouble Codes (DTCs) on Honda IMA BECM & DMCM modules."""

from __future__ import annotations

import argparse
import sys
from typing import List

from honda_isotp import (
    FUNC_BROADCAST_ID,
    IsoTpClient,
    MODULES,
    MockHondaTransport,
    NegativeResponseError,
    PythonCanTransport,
    clear_dtcs,
    read_dtcs_obd,
    read_dtcs_uds,
    resolve_module_targets,
)


def _read_current_dtcs(client: IsoTpClient, module_key: str) -> List[str]:
    try:
        _, dtcs = read_dtcs_uds(client, module_key, status_mask=0xFF, subfunction=0x02)
        return [d.code for d in dtcs]
    except NegativeResponseError:
        dtcs = read_dtcs_obd(client, module_key)
        return [d.code for d in dtcs]


def main() -> int:
    parser = argparse.ArgumentParser(description="Clear Honda IMA BECM / DMCM / PCM / CVT DTCs over 29-bit CAN ISO-TP.")
    parser.add_argument(
        "--module",
        choices=["becm", "dmcm", "pcm", "pcm_2m", "cvt", "ecm", "ima", "all", "broadcast"],
        default="all",
        help="Target ECU or 0x18DB33F1 broadcast (ima -> becm+dmcm; all/broadcast -> becm+dmcm+pcm+cvt; default: all)",
    )
    parser.add_argument(
        "--method",
        choices=["auto", "obd", "uds"],
        default="auto",
        help="Clear service: auto (tries UDS 0x14 then OBD 0x04), obd (0x04), or uds (0x14)",
    )
    parser.add_argument("--interface", default="socketcan", help="python-can interface (e.g. socketcan, slcan, pcan, kvaser)")
    parser.add_argument("--channel", default="can0", help="CAN channel (e.g. can0, /dev/tty.usbmodem*, PCAN_USBBUS1)")
    parser.add_argument("--bitrate", type=int, default=500000, help="CAN bus bitrate in bps (default: 500000)")
    parser.add_argument("--mock", action="store_true", help="Run against built-in offline MockHondaTransport")
    parser.add_argument("--yes", "-y", action="store_true", help="Skip interactive confirmation prompt")
    parser.add_argument("--no-verify", action="store_true", help="Skip pre/post DTC read verification")
    parser.add_argument("--verbose", action="store_true", help="Print raw TX/RX 29-bit CAN frames")
    args = parser.parse_args()

    transport = (
        MockHondaTransport()
        if args.mock
        else PythonCanTransport(interface=args.interface, channel=args.channel, bitrate=args.bitrate)
    )
    client = IsoTpClient(transport, verbose=args.verbose)
    targets = resolve_module_targets(args.module)

    try:
        if not args.no_verify:
            print("Pre-clear DTC check:")
            for m in targets:
                try:
                    codes = _read_current_dtcs(client, m)
                    print(f"  {MODULES[m]['name']}: {codes if codes else 'None'}")
                except (TimeoutError, NegativeResponseError, RuntimeError) as exc:
                    print(f"  {MODULES[m]['name']}: read error ({exc})")

        if not args.yes:
            answer = input(f"\nClear DTCs on {args.module.upper()} using method={args.method}? [y/N]: ").strip().lower()
            if answer not in ("y", "yes"):
                print("Aborted.")
                return 0

        print("\nClearing DTCs:")
        had_error = False
        if args.module == "broadcast":
            rx_ids = [int(MODULES[m]["rx_id"]) for m in targets]
            payload = bytes([0x14, 0xFF, 0xFF, 0xFF]) if args.method == "uds" else bytes([0x04])
            print(f"  Sending functional broadcast 0x{FUNC_BROADCAST_ID:08X} payload={payload.hex(' ').upper()}")
            resps = client.request_functional(payload, rx_ids=rx_ids)
            for rid, resp in resps.items():
                print(f"  RX 0x{rid:08X}: {resp.hex(' ').upper()}")
            if not resps:
                print("  WARNING: No responses received to functional broadcast.")
                had_error = True
        else:
            for m in targets:
                try:
                    summary = clear_dtcs(client, m, method=args.method)
                    print(f"  {MODULES[m]['name']}: CLEARED ({summary})")
                except (TimeoutError, NegativeResponseError, RuntimeError) as exc:
                    print(f"  {MODULES[m]['name']}: FAILED ({exc})")
                    had_error = True

        if not args.no_verify:
            print("\nPost-clear DTC verification:")
            for m in targets:
                try:
                    codes = _read_current_dtcs(client, m)
                    status = "OK (0 DTCs)" if not codes else f"STILL PRESENT: {codes}"
                    print(f"  {MODULES[m]['name']}: {status}")
                    if codes:
                        had_error = True
                except (TimeoutError, NegativeResponseError, RuntimeError) as exc:
                    print(f"  {MODULES[m]['name']}: verify error ({exc})")
                    had_error = True

        return 1 if had_error else 0
    finally:
        transport.close()


if __name__ == "__main__":
    sys.exit(main())
