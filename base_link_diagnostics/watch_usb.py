#!/usr/bin/env python3
"""Observe Linux usbmon text only; never open a serial device or send USB data.

usbmon text truncates payloads, so a missing ACK is inconclusive. Only complete,
checksum-valid frames visible in a captured payload are listed as candidates.
"""
import argparse
from collections import Counter
import datetime
import json
import os
from pathlib import Path
import re
import select
import time


def emit(kind, **values):
    print(json.dumps(dict(time=datetime.datetime.now().astimezone().isoformat(),
                         kind=kind, **values), ensure_ascii=False), flush=True)


def identify(device):
    tty = Path(device).resolve(strict=True).name
    entry = (Path('/sys/class/tty') / tty / 'device').resolve(strict=True)
    for parent in (entry, *entry.parents):
        if (parent / 'busnum').exists() and (parent / 'devnum').exists():
            vendor = (parent / 'idVendor').read_text().strip()
            product = (parent / 'idProduct').read_text().strip()
            if (vendor, product) != ('0403', '6001'):
                raise SystemExit('Expected the verified FTDI base adapter 0403:6001; '
                                 'found %s:%s. No capture started.' % (vendor, product))
            return int((parent / 'busnum').read_text()), int((parent / 'devnum').read_text()), tty
    raise SystemExit('USB parent not found; no capture started')


def candidates(payload):
    found = []
    for offset, head in enumerate(payload):
        if head not in (0xcc, 0xdd) or offset + 4 > len(payload):
            continue
        size = payload[offset + 1]
        if size < 4 or offset + size > len(payload):
            continue
        frame = payload[offset:offset + size]
        checksum = 0
        for byte in frame[:-1]:
            checksum ^= byte
        if checksum == frame[-1]:
            found.append(dict(offset=offset, head=hex(head), command=hex(frame[2]),
                              payload_hex=frame[3:-1].hex(), frame_hex=frame.hex()))
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', default='/dev/ttyAMA0')
    parser.add_argument('--seconds', type=float, default=60)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 300:
        parser.error('--seconds must be between 1 and 300')
    bus, address, tty = identify(args.device)
    monitor = '/sys/kernel/debug/usb/usbmon/%du' % bus
    emit('start', tty=tty, bus=bus, address=address, monitor=monitor,
         seconds=args.seconds, limitation='text payloads may be truncated; missing ACK is inconclusive')
    try:
        fd = os.open(monitor, os.O_RDONLY | os.O_NONBLOCK)
    except OSError as exc:
        raise SystemExit('Cannot read usbmon (run with sudo; do not open the serial port): ' + str(exc))
    counts = Counter()
    pending = b''
    deadline = time.monotonic() + args.seconds
    try:
        while time.monotonic() < deadline:
            ready, _, _ = select.select([fd], [], [], min(1, max(0, deadline - time.monotonic())))
            if not ready:
                continue
            try:
                block = os.read(fd, 65536)
            except BlockingIOError:
                continue
            if not block:
                break
            pending += block
            lines = pending.split(b'\n')
            pending = lines.pop()
            for raw in lines:
                line = raw.decode('ascii', errors='replace')
                fields = line.split()
                if len(fields) < 6:
                    continue
                endpoint = fields[3].split(':')
                if len(endpoint) != 4 or not endpoint[1].isdigit() or not endpoint[2].isdigit():
                    continue
                if (int(endpoint[1]), int(endpoint[2])) != (bus, address):
                    continue
                counts[fields[2] + '_' + endpoint[0] + '_status_' + fields[4]] += 1
                frames = []
                if ' = ' in line:
                    hex_text = line.split(' = ', 1)[1].replace(' ', '')
                    if re.fullmatch('[0-9a-fA-F]+', hex_text) and len(hex_text) % 2 == 0:
                        frames = candidates(bytes.fromhex(hex_text))
                emit('usb', raw=line, frame_candidates=frames)
    except KeyboardInterrupt:
        emit('interrupted')
    finally:
        os.close(fd)
        emit('summary', counts=dict(counts))


if __name__ == '__main__':
    main()
