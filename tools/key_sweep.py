#!/usr/bin/env python3
"""Offline FastCon ASCII key sweep; see README for capture format and limits."""
import argparse
import itertools
import re
import sys
from pathlib import Path

FACTORY = bytes.fromhex('5e367bc4')
MAGIC = bytes.fromhex('8ef0aac34383')


def de_whiten(payload):
    # Port of AdysTech/br-mesh-controller/tools/decode_fastcon.py de_whiten.
    ctx = [1, 1, 0, 0, 1, 0, 1]  # seed 0x25
    out = []
    for byte in bytes(15) + payload:
        a, b, c, d, e, f, g = ctx
        u, v, w = f ^ c, e ^ b, g ^ d
        stream = ((u ^ g) << 7) | ((w ^ a) << 6) | (v << 5) | (u << 4) | (w << 3) | (e << 2) | (f << 1) | g
        out.append(byte ^ stream)
        ctx = [u ^ g, w ^ a, v, u, u ^ d, (w ^ a) ^ e, v ^ f]
    return bytes(out[15:])


def read_capture(path):
    bodies = []
    for line_no, line in enumerate(path.read_text().splitlines(), 1):
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        if 'mfg(' in line:
            line = line.split('):', 1)[-1].strip()
        if not re.fullmatch(r'(?:[0-9a-fA-F]{2}(?:\s+|$))+', line + ' '):
            raise ValueError(f'line {line_no}: expected space-separated hex bytes')
        raw = bytes.fromhex(line)
        if raw[:2] != b'\xf0\xff':
            raise ValueError(f'line {line_no}: expected F0 FF company prefix')
        raw = raw[2:]
        rf = de_whiten(raw) if len(raw) >= 12 else b''
        if rf[:6] == MAGIC:
            body = rf[6:-2]  # RF header and trailing CRC are not command data
        elif len(raw) == 16:
            body = raw
        else:
            raise ValueError(f'line {line_no}: invalid RF tail or unwrapped body')
        h = bytes(body[i] ^ FACTORY[i] for i in range(4))
        typ = (h[0] >> 4) & 7
        if typ not in (3, 5):
            raise ValueError(f'line {line_no}: only keyed CONTROL and status frames are supported')
        bodies.append((h, body[4:]))
    return bodies


def decode(frame, key):
    header, enc = frame
    data = bytes(x ^ key[i % 4] for i, x in enumerate(enc))
    return data if (sum(header[:3]) + sum(data)) & 255 == header[3] else None


def status_valid(header, data, key):
    return (len(data) == 12 and header[0] == 0x30 and data[0] in (0x34, 0x74) and data[1] != 0
            and header[2] in (key[3], data[1]))


def sweep(frames, controller_controls=False):
    # A seq number cannot establish independence by itself, but repeated
    # advertisements and relays with the same type/sequence are not counted.
    if len({((h[0] >> 4) & 7, h[1]) for h, _ in frames}) < 2:
        raise ValueError('at least two independent frames with distinct type/sequence required')
    candidates = []
    for digits in itertools.product(b'0123456789', repeat=4):
        key = bytes(digits)
        good = True
        for h, data in frames:
            typ = (h[0] >> 4) & 7
            if controller_controls and typ == 5 and h[2] != key[3]:
                good = False
                break
            plain = decode((h, data), key)
            if plain is None or (typ == 3 and not status_valid(h, plain, key)):
                good = False
                break
        if good:
            candidates.append(key)
    return candidates


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('--controller-controls', action='store_true',
                        help='all type-5 frames are known to be direct controller transmissions')
    args = parser.parse_args()
    try:
        frames = read_capture(args.capture)
        candidates = sweep(frames, args.controller_controls)
        if args.controller_controls and not candidates:
            print('Warning: controller-origin assertion not corroborated; retrying full sweep.', file=sys.stderr)
            candidates = sweep(frames)
    except (OSError, ValueError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 2
    if len(candidates) == 1:
        if any(((h[0] >> 4) & 7) == 3 for h, _ in frames):
            print(candidates[0].hex().upper())
        else:
            print('PROVISIONAL — confirm via Identify: ' + candidates[0].hex().upper())
        return 0
    if not candidates:
        print('No candidate; check capture and key-space assumptions.', file=sys.stderr)
        return 1
    print('Ambiguous candidates (confirm separately with controller Identify):', file=sys.stderr)
    print('\n'.join(key.hex().upper() for key in candidates))
    return 1


if __name__ == '__main__':
    sys.exit(main())
