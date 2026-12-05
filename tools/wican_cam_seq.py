#!/usr/bin/env python3
"""Upload and arm a camera-view transition sequence on the WiCAN firmware.

The firmware's cam_seq module replays a captured gear transition on bus 1
(E-CAN FD) using the ironiq RX-triggered overwrite scheme: on every received
0x035 gear-status frame it rewrites the steady-gear field (bytes 4 and 24),
recomputes the CRC, and re-sends immediately, riding the gap before the
owner's next transmission. This script builds the JSON sequence, uploads it to
POST /cam_seq, and arms/disarms it.

The steady gear enum (0x035 bytes 4/24) is 0x00=Park, 0x05=Drive, 0x06=Neutral,
0x07=Reverse. ADAS_PARK switches its camera view to follow it: Park/rear,
Drive/front, Reverse/rear parking camera.

Two gates matter in a real car (they were zero on the bench where this was
first developed):
  - 0x035 byte8 must be 0x00 or ADAS_PARK silently rejects the spoofed gear.
  - Drive alone never opens the camera overlay; it only switches the view
    inside an already-open parking cam. So rear_to_front is two-phase:
    Reverse (~800 ms) opens the cam, then Drive switches it to front.

Examples:
    tools/wican_cam_seq.py --host 192.168.1.20 --seq rear_to_front --arm
    tools/wican_cam_seq.py --host 192.168.1.20 --seq front_to_rear --arm
    tools/wican_cam_seq.py --host 192.168.1.20 --status
    tools/wican_cam_seq.py --host 192.168.1.20 --seq rear_to_front --dry-run

The WiCAN CAN1 controller must be in 'normal' mode to transmit.
"""

import argparse
import json
import sys
import urllib.request

# Discriminator bytes (zero-based) and their values.
#
# The GEAR-STATUS trigger is 0x035 bytes 4 and 24 (the steady gear enum):
#   0x00 = Park/Reverse, 0x05 = Drive
# These two bytes are always equal and change ~20ms BEFORE the camera view
# (0x130 byte8) switches, so they are the CAUSE of the view switch.
#
# 0x035 byte11 is a TRANSIENT shift-lever pulse (high nibble): 0x10 steady,
# 0xD0 forward, 0x90 reverse. It fires for ~200ms and returns BEFORE the
# steady gear change. It is the signal that ENGAGES the parking camera
# (reverse pulse 0x90) or the front camera (forward pulse 0xD0).
#
# The camera-view frames below are the EFFECT (ADAS_PARK's own output), so
# they are NOT injected -- ADAS_PARK ignores its own output.
#
# The steady gear enum (0x035 bytes 4 and 24, always equal) is:
#   0x00 = Park, 0x05 = Drive, 0x06 = Neutral, 0x07 = Reverse
# The camera view (0x130 byte8) follows it:
#   0x01 = Park/rear, 0x02 = Reverse/rear (parking cam), 0x04 = Drive/front
#
#   CAN ID   Byte   Mask   Park   Drive   Reverse
#   0x035    4      0xFF   0x00   0x05    0x07   (steady gear = trigger)
#   0x035    24     0xFF   0x00   0x05    0x07   (steady gear = trigger)
#   0x035    11     0xF0   0x10   0x10    0x10   (shift pulse: 0x90=rev, 0xD0=fwd)
#   0x130    8      0x04   0x01   0x04    0x02   (camera view = effect)
#   0x175    16     0xC0   0xC0   0x00    ?      (camera view = effect)
#
# The mask selects ONLY the discriminator bits; the rest of the byte is left
# untouched (the firmware applies `(data & ~mask) | value`). Forcing the whole
# byte (mask 0xFF) corrupts unrelated bits and ADAS_PARK rejects the frame.
CRC_XOR = {0x130: 0x041D, 0x175: 0x73A4, 0x035: 0x708F, 0x15A: 0xBBC8}


def _ow(cid, byte, mask, value, crc_xor, burst=1, stages=None):
    """Build an overwrite entry with an explicit bit mask.

    `stages` is an optional list of (t_ms, value) tuples for a time-varying
    field (e.g. the transient shift-lever pulse). When present, the firmware
    applies the last stage whose t_ms <= elapsed since arm.
    """
    ow = {
        "id": "0x%03X" % cid,
        "byte": byte,
        "mask": "0x%02X" % mask,
        "value": "0x%02X" % value,
        "crc_xor": "0x%04X" % crc_xor,
    }
    if stages:
        ow["stages"] = [
            {"t_ms": t, "value": "0x%02X" % v} for (t, v) in stages
        ]
    if burst > 1:
        ow["burst"] = burst
    return ow


def build_sequence(direction, duration_ms=6000):
    """Build the JSON sequence for the given direction.

    The core of the switch is the two discriminator fields from the original
    spec. The edge frames (0x3FF/0x4D9) are from the Park<->Drive gear
    transition and are likely irrelevant to the camera view switch, so they
    are omitted by default.
    """
    if direction == "rear_to_front":
        # Two-phase: Reverse opens the parking-cam display, then Drive switches
        # the view to front. Drive alone never pops up the camera overlay (it
        # only switches the view inside an already-open parking cam), so we
        # must first engage Reverse for ~800 ms, then hold Drive.
        overwrites = [
            # 0x035 byte4 (steady gear): Reverse=0x07 -> Drive=0x05
            _ow(0x035, 4, 0xFF, 0x05, CRC_XOR[0x035], burst=3,
                stages=[(0, 0x07), (800, 0x05)]),
            # 0x035 byte24 (steady gear): Reverse=0x07 -> Drive=0x05
            _ow(0x035, 24, 0xFF, 0x05, CRC_XOR[0x035], burst=3,
                stages=[(0, 0x07), (800, 0x05)]),
            # 0x035 byte8 (state gate): 0x00 so ADAS_PARK accepts the change.
            _ow(0x035, 8, 0xFF, 0x00, CRC_XOR[0x035], burst=3),
        ]
    elif direction == "rear_to_front_byte8":
        # Alias kept for the experiment; identical to rear_to_front now.
        overwrites = [
            _ow(0x035, 4, 0xFF, 0x05, CRC_XOR[0x035], burst=3,
                stages=[(0, 0x07), (800, 0x05)]),
            _ow(0x035, 24, 0xFF, 0x05, CRC_XOR[0x035], burst=3,
                stages=[(0, 0x07), (800, 0x05)]),
            _ow(0x035, 8, 0xFF, 0x00, CRC_XOR[0x035], burst=3),
        ]
    elif direction == "front_to_rear":
        overwrites = [
            # 0x035 byte4 (steady gear): Drive=0x05 -> Reverse=0x07
            _ow(0x035, 4, 0xFF, 0x07, CRC_XOR[0x035], burst=3),
            # 0x035 byte24 (steady gear): Drive=0x05 -> Reverse=0x07
            _ow(0x035, 24, 0xFF, 0x07, CRC_XOR[0x035], burst=3),
            # 0x035 byte8 (state gate): 0x00 so ADAS_PARK accepts the change.
            _ow(0x035, 8, 0xFF, 0x00, CRC_XOR[0x035], burst=3),
        ]
    else:
        raise ValueError("unknown direction: %s" % direction)

    seq = {
        "duration_ms": duration_ms,
        "overwrites": overwrites,
        "edges": [],
    }
    return seq


def http_post(host, path, body=None):
    url = "http://%s%s" % (host, path)
    data = body.encode("utf-8") if body is not None else b""
    req = urllib.request.Request(url, data=data, method="POST")
    try:
        with urllib.request.urlopen(req, timeout=10) as resp:
            return resp.status, resp.read().decode("utf-8", "replace")
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode("utf-8", "replace")


def http_get(host, path):
    url = "http://%s%s" % (host, path)
    try:
        with urllib.request.urlopen(url, timeout=10) as resp:
            return resp.status, resp.read().decode("utf-8", "replace")
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode("utf-8", "replace")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="192.168.1.20")
    ap.add_argument("--seq", choices=["rear_to_front", "rear_to_front_byte8",
                                      "front_to_rear"],
                    help="sequence to upload")
    ap.add_argument("--duration-ms", type=int, default=6000)
    ap.add_argument("--arm", action="store_true")
    ap.add_argument("--disarm", action="store_true")
    ap.add_argument("--status", action="store_true")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the JSON without uploading")
    args = ap.parse_args()

    if args.dry_run:
        if not args.seq:
            ap.error("--dry-run requires --seq")
        print(json.dumps(build_sequence(args.seq, args.duration_ms), indent=2))
        return 0

    if args.status:
        code, body = http_get(args.host, "/cam_seq_status")
        print("HTTP %d: %s" % (code, body))
        return 0

    if args.disarm:
        code, body = http_post(args.host, "/cam_seq_disarm")
        print("HTTP %d: %s" % (code, body))
        return 0

    if args.seq:
        seq = build_sequence(args.seq, args.duration_ms)
        body = json.dumps(seq)
        code, resp = http_post(args.host, "/cam_seq", body)
        print("upload HTTP %d: %s" % (code, resp))
        if code != 200:
            return 1

    if args.arm:
        code, resp = http_post(args.host, "/cam_seq_arm")
        print("arm HTTP %d: %s" % (code, resp))
        return 0 if code == 200 else 1

    return 0


if __name__ == "__main__":
    sys.exit(main())