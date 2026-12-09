#!/usr/bin/env python3
"""Query Diagnostic Trouble Codes (DTCs) from Honda IMA BECM & DMCM modules."""

from __future__ import annotations

import argparse
import json
import sys
from typing import Dict, List

from honda_isotp import (
    DtcRecord,
    IsoTpClient,
    MODULES,
    MockHondaTransport,
    NegativeResponseError,
    PythonCanTransport,
    read_dtc_count_uds,
    read_dtcs_obd,
    read_dtcs_uds,
    resolve_module_targets,
)


def parse_mask(value: str) -> int:
    return int(value, 0) & 0xFF


def query_module(
    client: IsoTpClient,
    module_key: str,
    method: str,
    mask: int,
    include_supported: bool,
) -> Dict[str, object]:
    mod = MODULES[module_key]
    result: Dict[str, object] = {
        "module": module_key,
        "name": mod["name"],
        "tx_id": f"0x{int(mod['tx_id']):08X}",
        "rx_id": f"0x{int(mod['rx_id']):08X}",
        "dtcs": [],
        "supported_dtcs": [],
        "error": None,
    }

    try:
        if method in ("auto", "uds"):
            try:
                avail_mask, count = read_dtc_count_uds(client, module_key, status_mask=mask)
                _, dtcs = read_dtcs_uds(client, module_key, status_mask=mask, subfunction=0x02)
                result["method"] = "uds"
                result["availability_mask"] = f"0x{avail_mask:02X}"
                result["reported_count"] = count
                result["dtcs"] = [d.to_dict() for d in dtcs]
            except NegativeResponseError as err:
                if method == "uds" or err.nrc not in (0x11, 0x12, 0x7F):
                    raise
                dtcs = read_dtcs_obd(client, module_key)
                result["method"] = "obd"
                result["reported_count"] = len(dtcs)
                result["dtcs"] = [d.to_dict() for d in dtcs]
        else:
            dtcs = read_dtcs_obd(client, module_key)
            result["method"] = "obd"
            result["reported_count"] = len(dtcs)
            result["dtcs"] = [d.to_dict() for d in dtcs]

        if include_supported:
            _, supp = read_dtcs_uds(client, module_key, subfunction=0x0A)
            result["supported_dtcs"] = [d.to_dict() for d in supp]

    except (TimeoutError, NegativeResponseError, RuntimeError) as exc:
        result["error"] = str(exc)

    return result


def print_human(results: List[Dict[str, object]], include_supported: bool) -> None:
    for res in results:
        print(f"\n=== {res['name']} ({res['tx_id']} -> {res['rx_id']}) ===")
        if res["error"]:
            print(f"  ERROR: {res['error']}")
            continue

        method = res.get("method", "unknown")
        count = res.get("reported_count", 0)
        avail = res.get("availability_mask")
        avail_str = f", avail_mask={avail}" if avail else ""
        print(f"  Method: {method.upper()}{avail_str} | DTC count: {count}")

        dtcs = res["dtcs"]
        if not dtcs:
            print("  No active or stored DTCs.")
        else:
            for d in dtcs:  # type: ignore[attr-defined]
                ftb = f"-{d['ftb']}" if d.get("ftb") else ""
                st = d.get("status") or "-"
                flags = ",".join(d.get("status_flags") or []) or "-"
                desc = d.get("description") or "Honda IMA / OEM DTC"
                print(f"  * {d['code']}{ftb}  status={st} [{flags}]  ({d['source']})  {desc}")

        if include_supported:
            supp = res.get("supported_dtcs") or []
            print(f"  Supported DTCs ({len(supp)}):")
            for d in supp:  # type: ignore[attr-defined]
                st = d.get("status") or "-"
                desc = d.get("description") or ""
                print(f"    - {d['code']} (status={st}) {desc}")


def main() -> int:
    parser = argparse.ArgumentParser(description="Query Honda IMA BECM / DMCM / PCM / CVT DTCs over 29-bit CAN ISO-TP.")
    parser.add_argument(
        "--module",
        choices=["becm", "dmcm", "pcm", "pcm_2m", "cvt", "ecm", "ima", "all"],
        default="all",
        help="Target ECU (ima -> becm+dmcm; all -> becm+dmcm+pcm+cvt; default: all)",
    )
    parser.add_argument("--method", choices=["auto", "uds", "obd"], default="auto", help="Diagnostic protocol (default: auto)")
    parser.add_argument("--mask", type=parse_mask, default=0xFF, help="UDS 0x19 0x02 status mask (default: 0xFF)")
    parser.add_argument("--supported", action="store_true", help="Also query UDS 0x19 0x0A supported DTC list")
    parser.add_argument("--interface", default="socketcan", help="python-can interface (e.g. socketcan, slcan, pcan, kvaser)")
    parser.add_argument("--channel", default="can0", help="CAN channel (e.g. can0, /dev/tty.usbmodem*, PCAN_USBBUS1)")
    parser.add_argument("--bitrate", type=int, default=500000, help="CAN bus bitrate in bps (default: 500000)")
    parser.add_argument("--mock", action="store_true", help="Run against built-in offline MockHondaTransport")
    parser.add_argument("--json", action="store_true", help="Output JSON instead of formatted text")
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
        results = [query_module(client, m, args.method, args.mask, args.supported) for m in targets]
    finally:
        transport.close()

    if args.json:
        print(json.dumps(results, indent=2))
    else:
        print_human(results, args.supported)

    return 1 if any(r["error"] is not None for r in results) else 0


if __name__ == "__main__":
    sys.exit(main())
