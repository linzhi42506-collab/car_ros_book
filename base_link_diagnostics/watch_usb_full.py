#!/usr/bin/env python3
"""Capture complete FTDI USB payloads via libpcap/usbmon, without opening a tty."""
import argparse
from collections import Counter
import ctypes as C
import ctypes.util
import datetime
import json
import struct
import time

from watch_usb import identify


class Timeval(C.Structure):
    _fields_ = [('sec', C.c_long), ('usec', C.c_long)]


class PacketHeader(C.Structure):
    _fields_ = [('ts', Timeval), ('caplen', C.c_uint32), ('length', C.c_uint32)]


class CaptureStats(C.Structure):
    _fields_ = [('received', C.c_uint), ('dropped', C.c_uint), ('if_dropped', C.c_uint)]


def emit(kind, **values):
    print(json.dumps(dict(time=datetime.datetime.now().astimezone().isoformat(),
                         kind=kind, **values)), flush=True)


def strip_ftdi(payload, packet_size=64):
    """Each FTDI full-speed USB packet starts with two modem-status bytes."""
    return b''.join(payload[i + 2:i + packet_size]
                    for i in range(0, len(payload), packet_size))


def frames(buffer, allowed):
    result = []
    while buffer:
        if buffer[0] not in allowed:
            del buffer[0]
            continue
        if len(buffer) < 2:
            break
        length = buffer[1]
        # Vendor command replies are exactly five bytes. Random DD bytes in
        # sensor payloads must not become long, coincidentally XOR-valid ACKs.
        if buffer[0] == 0xdd and length != 5:
            del buffer[0]
            continue
        if length < 4:
            del buffer[0]
            continue
        if len(buffer) < length:
            break
        frame = bytes(buffer[:length])
        checksum = 0
        for byte in frame[:-1]:
            checksum ^= byte
        if checksum != frame[-1]:
            del buffer[0]
            continue
        result.append(dict(head=hex(frame[0]), command=hex(frame[2]),
                           payload_hex=frame[3:-1].hex(), frame_hex=frame.hex()))
        del buffer[:length]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', default='/dev/ttyAMA0')
    parser.add_argument('--seconds', type=float, default=300)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 300:
        parser.error('--seconds must be between 1 and 300')
    bus, address, tty = identify(args.device)
    pcap = C.CDLL(ctypes.util.find_library('pcap') or 'libpcap.so.0.8')
    pcap.pcap_open_live.argtypes = [C.c_char_p, C.c_int, C.c_int, C.c_int, C.c_char_p]
    pcap.pcap_open_live.restype = C.c_void_p
    pcap.pcap_datalink.argtypes = [C.c_void_p]
    pcap.pcap_setnonblock.argtypes = [C.c_void_p, C.c_int, C.c_char_p]
    pcap.pcap_next_ex.argtypes = [C.c_void_p, C.POINTER(C.POINTER(PacketHeader)),
                                  C.POINTER(C.POINTER(C.c_ubyte))]
    pcap.pcap_geterr.argtypes = [C.c_void_p]
    pcap.pcap_geterr.restype = C.c_char_p
    pcap.pcap_stats.argtypes = [C.c_void_p, C.POINTER(CaptureStats)]
    pcap.pcap_close.argtypes = [C.c_void_p]
    error = C.create_string_buffer(256)
    handle = pcap.pcap_open_live(('usbmon%d' % bus).encode(), 65535, 0, 100, error)
    if not handle:
        raise SystemExit('Cannot open usbmon: ' + error.value.decode(errors='replace'))
    counts = Counter()
    streams = {'in': bytearray(), 'out': bytearray()}
    try:
        link = pcap.pcap_datalink(handle)
        if link not in (189, 220):
            raise SystemExit('Unexpected libpcap USB link type: %d' % link)
        if pcap.pcap_setnonblock(handle, 1, error) != 0:
            raise SystemExit(error.value.decode(errors='replace'))
        emit('start', tty=tty, bus=bus, address=address, seconds=args.seconds,
             link_type=link, snaplen=65535, ftdi_packet_size=64,
             note='Passive kernel capture only; UART delivery and execution need separate evidence')
        header = C.POINTER(PacketHeader)()
        data = C.POINTER(C.c_ubyte)()
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            code = pcap.pcap_next_ex(handle, C.byref(header), C.byref(data))
            if code == 0:
                time.sleep(.01)
                continue
            if code < 0:
                raise RuntimeError(pcap.pcap_geterr(handle).decode(errors='replace'))
            packet = C.string_at(data, header.contents.caplen)
            offset = 64 if link == 220 else 48
            if len(packet) < offset:
                continue
            event, transfer, endpoint, device = packet[8:12]
            packet_bus = struct.unpack_from('=H', packet, 12)[0]
            if (packet_bus, device) != (bus, address) or transfer != 3:
                continue
            status, requested, captured = struct.unpack_from('=iII', packet, 28)
            payload = packet[offset:offset + captured]
            direction = 'in' if endpoint & 128 else 'out'
            counts[chr(event) + '_' + direction + '_status_' + str(status)] += 1
            decoded = []
            truncated = len(payload) < captured or header.contents.caplen < header.contents.length
            if (direction == 'in' and event == ord('C') and status == 0) or (
                    direction == 'out' and event == ord('S')):
                if truncated:
                    streams[direction].clear()
                    counts['truncated'] += 1
                else:
                    serial = strip_ftdi(payload) if direction == 'in' else payload
                    streams[direction].extend(serial)
                    decoded = frames(streams[direction], (0xaa, 0xdd) if direction == 'in' else (0xcc,))
            emit('usb', event=chr(event), direction=direction, endpoint=endpoint,
                 status=status, requested_length=requested, captured_length=captured,
                 payload_hex=payload.hex(), truncated=truncated, frames=decoded)
    except KeyboardInterrupt:
        emit('interrupted')
    finally:
        stats = CaptureStats()
        stat_result = pcap.pcap_stats(handle, C.byref(stats))
        emit('summary', counts=dict(counts), capture_stats=None if stat_result else
             dict(received=stats.received, dropped=stats.dropped, if_dropped=stats.if_dropped))
        pcap.pcap_close(handle)


if __name__ == '__main__':
    main()
