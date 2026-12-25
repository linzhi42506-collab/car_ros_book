#!/usr/bin/env python3
"""Passive ROS/proc recorder. Never opens a serial device or sends commands."""
import argparse
import datetime
import json
import os
from pathlib import Path
import subprocess
import threading
import time


ROOT = Path(__file__).resolve().parent
CURRENT = ROOT / "current_run.txt"


def run_dir():
    if not CURRENT.exists():
        raise SystemExit("Run: python3 watch_base.py new")
    path = Path(CURRENT.read_text().strip())
    if not path.is_dir():
        raise SystemExit("Run directory no longer exists: " + str(path))
    return path


def timestamp():
    return datetime.datetime.now().astimezone().isoformat(timespec="milliseconds")


def read_text(path):
    try:
        return Path(path).read_text().strip()
    except OSError as exc:
        return "UNAVAILABLE: " + str(exc)


def process_state():
    # Exact process name: do not match this logger's own command line.
    result = subprocess.run(["pgrep", "-x", "fy_base_node"],
                            stdout=subprocess.PIPE, text=True)
    pids = result.stdout.split()
    states = []
    for pid in pids:
        base = Path("/proc") / pid
        io = {}
        io_text = read_text(base / "io")
        for line in io_text.splitlines():
            key, sep, value = line.partition(":")
            if sep and value.strip().isdigit():
                io[key] = int(value.strip())
        serial_fds = {}
        try:
            for entry in (base / "fd").iterdir():
                try:
                    target = os.readlink(str(entry))
                    if target.startswith("/dev/") and ("tty" in target or "serial" in target):
                        serial_fds[entry.name] = target
                except OSError:
                    pass
        except OSError:
            pass
        states.append({"pid": int(pid), "io": io,
                       "io_error": io_text if io_text.startswith("UNAVAILABLE:") else None,
                       "serial_fds": serial_fds,
                       "wchan": read_text(base / "wchan"),
                       "syscall_raw": read_text(base / "syscall")})
    return states


def snapshot(path):
    commands = [
        ["date", "-Is"], ["uptime"], ["uname", "-a"], ["lsusb", "-t"],
        ["ls", "-l", "/dev/ttyAMA0", "/dev/learm", "/dev/ydlidar"],
        ["ps", "-eo", "pid,comm,args"], ["rosnode", "list"],
        ["rostopic", "info", "/raw_odom"], ["rostopic", "info", "/cmd_vel"],
        ["journalctl", "-k", "-b", "--no-pager", "-n", "200"],
    ]
    name = path / ("snapshot_" + datetime.datetime.now().strftime("%H%M%S_%f") + ".txt")
    with name.open("x") as stream:
        stream.write(json.dumps(process_state(), ensure_ascii=False) + "\n")
        for command in commands:
            stream.write("\n$ " + " ".join(command) + "\n")
            stream.flush()
            try:
                result = subprocess.run(command, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, timeout=10, text=True)
                stream.write(result.stdout)
            except (OSError, subprocess.TimeoutExpired) as exc:
                stream.write(str(exc) + "\n")
    print(name)


def watch(path):
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import LaserScan
    from fy_msgs.msg import Imu as FyImu

    lock = threading.Lock()
    stats = {}
    previous = {}
    subscriptions = []
    topics = [("/raw_odom", Odometry), ("/raw_imu", FyImu), ("/odom", Odometry),
              ("/scan", LaserScan), ("/cmd_vel", Twist)]
    rospy.init_node("base_link_diagnostic_watch", anonymous=True, disable_signals=True)

    def received(message, topic):
        with lock:
            item = stats.setdefault(topic, {"count": 0})
            item["count"] += 1
            item["last_monotonic"] = time.monotonic()
            if hasattr(message, "header"):
                item["stamp"] = message.header.stamp.to_sec()
                item["stamp_age_s"] = rospy.Time.now().to_sec() - item["stamp"]
            if topic == "/cmd_vel":
                item["velocity"] = [message.linear.x, message.linear.y, message.angular.z]

    for topic, kind in topics:
        subscriptions.append(rospy.Subscriber(topic, kind, received, callback_args=topic,
                                               queue_size=200))
    name = path / ("watch_" + datetime.datetime.now().strftime("%H%M%S_%f") + ".jsonl")
    print("Recording:", name, flush=True)
    print("raw = messages in last interval; age = wall seconds since last arrival", flush=True)
    last_sample = time.monotonic()
    with name.open("x", buffering=1) as stream:
        try:
            while not rospy.is_shutdown():
                processes = process_state()
                with lock:
                    # Callbacks can arrive during /proc collection. Timestamp the
                    # topic snapshot after locking, so arrival ages cannot be negative.
                    now = time.monotonic()
                    interval = now - last_sample
                    row = {"time": timestamp(), "monotonic": now, "interval_s": interval,
                           "processes": processes, "topics": {}}
                    for topic, _ in topics:
                        source = dict(stats.get(topic, {"count": 0}))
                        source["delta"] = source["count"] - previous.get(topic, 0)
                        previous[topic] = source["count"]
                        last = source.pop("last_monotonic", None)
                        source["arrival_age_s"] = None if last is None else now - last
                        row["topics"][topic] = source
                last_sample = now
                stream.write(json.dumps(row, ensure_ascii=False) + "\n")
                raw = row["topics"]["/raw_odom"]
                print("{} raw={} age={} imu={} odom={} cmd={} pid={}".format(
                    row["time"], raw["delta"], raw["arrival_age_s"],
                    row["topics"]["/raw_imu"]["delta"], row["topics"]["/odom"]["delta"],
                    row["topics"]["/cmd_vel"]["delta"],
                    [p["pid"] for p in row["processes"]]), flush=True)
                time.sleep(1)
        except KeyboardInterrupt:
            pass
        finally:
            rospy.signal_shutdown("diagnostic recorder stopped")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["new", "mark", "watch", "snapshot"])
    parser.add_argument("text", nargs="*")
    args = parser.parse_args()
    if args.action == "new":
        import tempfile
        parent = ROOT / "runs"
        parent.mkdir(exist_ok=True)
        path = Path(tempfile.mkdtemp(prefix=datetime.datetime.now().strftime("%Y%m%d_%H%M%S_"),
                                     dir=str(parent)))
        CURRENT.write_text(str(path) + "\n")
        print(path)
        return
    path = run_dir()
    if args.action == "mark":
        event = {"time": timestamp(), "monotonic": time.monotonic(),
                 "event": " ".join(args.text)}
        with (path / "events.jsonl").open("a") as stream:
            stream.write(json.dumps(event, ensure_ascii=False) + "\n")
        print(event)
    elif args.action == "snapshot":
        snapshot(path)
    else:
        watch(path)


if __name__ == "__main__":
    main()
