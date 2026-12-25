#!/usr/bin/env python3
"""Linux tty counters, or exclusive bounded receive test. Never transmits bytes."""
import argparse
import array
import datetime
import fcntl
import json
import os
from pathlib import Path
import select
import termios
import time


def owners(device):
    found = []
    # The exclusive probe runs as root so other users' descriptors are visible.
    for process in Path("/proc").iterdir():
        if not process.name.isdigit():
            continue
        try:
            for entry in (process / "fd").iterdir():
                try:
                    if os.path.realpath(str(entry)) == device:
                        found.append((int(process.name), entry.name))
                except OSError:
                    pass
        except FileNotFoundError:
            pass
    return found


def counters(fd):
    # Linux serial_icounter_struct: 11 named int fields plus 9 reserved ints.
    values = array.array("i", [0] * 20)
    if values.itemsize != 4:
        raise RuntimeError("Expected a Linux 32-bit int")
    fcntl.ioctl(fd, 0x545D, values, True)  # TIOCGICOUNT: 80-byte buffer
    pending = array.array("i", [0])
    fcntl.ioctl(fd, termios.FIONREAD, pending, True)
    names = ["cts", "dsr", "rng", "dcd", "rx", "tx", "frame", "overrun",
             "parity", "brk", "buf_overrun"]
    return {**dict(zip(names, values)), "pending_bytes": pending[0]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["counters", "receive"])
    parser.add_argument("--device", default="/dev/ttyAMA0")
    parser.add_argument("--seconds", type=float, default=5)
    args = parser.parse_args()
    if not 0 < args.seconds <= 30:
        parser.error("seconds must be in (0, 30]")
    device = os.path.realpath(args.device)
    if args.mode == "receive":
        if os.geteuid() != 0:
            raise SystemExit("Use sudo for receive so all existing device owners can be checked")
        existing = owners(device)
        if existing:
            raise SystemExit("REFUSED: serial device has existing owners: " + repr(existing))
    fd = os.open(device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    saved = None
    exclusive = False
    try:
        if args.mode == "counters":
            a = counters(fd)
            time.sleep(args.seconds)
            b = counters(fd)
            print(json.dumps({"device": device, "seconds": args.seconds,
                              "before": a, "after": b,
                              "delta": {key: b[key] - a[key] for key in a}}, indent=2))
        else:
            fcntl.ioctl(fd, termios.TIOCEXCL)
            exclusive = True
            # Check again after taking exclusivity; never consume the live driver's data.
            others = [item for item in owners(device) if item != (os.getpid(), str(fd))]
            if others:
                raise RuntimeError("REFUSED: device opened concurrently: " + repr(others))
            saved = termios.tcgetattr(fd)
            settings = termios.tcgetattr(fd)
            settings[0] = 0
            settings[1] = 0
            settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | (saved[2] & termios.HUPCL)
            settings[3] = 0
            settings[4] = termios.B115200
            settings[5] = termios.B115200
            settings[6][termios.VMIN] = 0
            settings[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, settings)
            # Do not flush queued bytes. This test deliberately sends no request.
            data = bytearray()
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline:
                ready, _, _ = select.select([fd], [], [], min(0.1, max(0, deadline-time.monotonic())))
                if ready:
                    try:
                        chunk = os.read(fd, 4096)
                    except BlockingIOError:
                        continue
                    if chunk:
                        data.extend(chunk)
                    else:
                        time.sleep(0.01)
            current = Path(__file__).resolve().parent / "current_run.txt"
            folder = Path(current.read_text().strip())
            output = folder / ("serial_" + datetime.datetime.now().strftime("%H%M%S_%f") + ".bin")
            with output.open("xb") as stream:
                stream.write(data)
            print(json.dumps({"device": device, "bytes": len(data), "seconds": args.seconds,
                              "first_64_hex": data[:64].hex(" "), "saved": str(output)}, indent=2))
    finally:
        try:
            if saved is not None:
                termios.tcsetattr(fd, termios.TCSANOW, saved)
        finally:
            try:
                if exclusive:
                    fcntl.ioctl(fd, termios.TIOCNXCL)
            finally:
                os.close(fd)


if __name__ == "__main__":
    main()
