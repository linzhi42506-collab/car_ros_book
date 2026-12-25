#!/usr/bin/env python3
"""Inspect a ROS1 recording offline. Does not connect to ROS or publish commands."""

import argparse
from collections import Counter, defaultdict
from datetime import datetime
import json
import math
from pathlib import Path
import re

from rosbags.highlevel import AnyReader


def wall(seconds):
    return datetime.fromtimestamp(seconds).isoformat(timespec="milliseconds")


def vectors():
    return {
        "count": 0, "nonzero_count": 0, "peak_abs": [0.0] * 3,
        "min": [math.inf] * 3, "max": [-math.inf] * 3,
        "first_time": None, "last_time": None, "max_gap_s": 0.0,
        "first_nonzero": None, "last_nonzero": None, "common": Counter(),
    }


def observe(stats, stamp, values):
    stats["count"] += 1
    if stats["last_time"] is not None:
        stats["max_gap_s"] = max(stats["max_gap_s"], stamp - stats["last_time"])
    else:
        stats["first_time"] = stamp
    stats["last_time"] = stamp
    for i, value in enumerate(values):
        stats["peak_abs"][i] = max(stats["peak_abs"][i], abs(value))
        stats["min"][i] = min(stats["min"][i], value)
        stats["max"][i] = max(stats["max"][i], value)
    stats["common"][tuple(round(v, 5) for v in values)] += 1
    if max(map(abs, values)) > 1e-4:
        stats["nonzero_count"] += 1
        item = {"time": wall(stamp), "velocity": values}
        if stats["first_nonzero"] is None:
            stats["first_nonzero"] = item
        stats["last_nonzero"] = item


def export(stats):
    result = dict(stats)
    result["common"] = stats["common"].most_common(6)
    for key in ("first_time", "last_time"):
        if result[key] is not None:
            result[key] = wall(result[key])
    if not result["count"]:
        result["min"] = result["max"] = None
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("--start", type=float, required=True)
    parser.add_argument("--end", type=float, required=True)
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args()
    velocity_topics = {"/book_navigation/cmd_vel", "/cmd_vel", "/raw_odom", "/odom"}
    wanted = velocity_topics | {"/rosout_agg", "/book_base/held", "/move_base/result"}
    total = defaultdict(vectors)
    seconds = defaultdict(lambda: defaultdict(vectors))
    driver = defaultdict(vectors)
    logs, results, holds = [], [], []
    positions = defaultdict(list)
    log_counts = Counter()
    with AnyReader([args.bag]) as reader:
        connections = [c for c in reader.connections if c.topic in wanted]
        connection_info = [
            {"topic": c.topic, "caller": getattr(c.ext, "callerid", None),
             "total_messages_in_bag": c.msgcount} for c in connections
        ]
        for connection, stamp_ns, raw in reader.messages(
                connections=connections, start=int(args.start * 1e9),
                stop=int(args.end * 1e9)):
            stamp = stamp_ns / 1e9
            message = reader.deserialize(raw, connection.msgtype)
            topic = connection.topic
            if topic in velocity_topics:
                twist = message.twist.twist if topic in ("/raw_odom", "/odom") else message
                values = [float(twist.linear.x), float(twist.linear.y), float(twist.angular.z)]
                observe(total[topic], stamp, values)
                observe(seconds[int(stamp)][topic], stamp, values)
                if topic in ("/raw_odom", "/odom"):
                    p = message.pose.pose.position
                    q = message.pose.pose.orientation
                    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                     1 - 2 * (q.y * q.y + q.z * q.z))
                    positions[topic].append([p.x, p.y, yaw])
            elif topic == "/rosout_agg":
                text = message.msg
                log_counts[(message.name, text)] += 1
                if message.name == "/fy_base_node" and "I heard" in text:
                    numbers = [float(v) for v in re.findall(r"\[([-+0-9.eE]+)\]", text)]
                    if "linear velocity:" in text and len(numbers) == 2:
                        observe(driver["linear_callbacks"], stamp, numbers + [0.0])
                    elif "angular velocity:" in text and len(numbers) == 1:
                        observe(driver["angular_callbacks"], stamp, [0.0, 0.0] + numbers)
                elif message.level >= 4 or message.name in ("/move_base", "/amcl"):
                    logs.append({"time": wall(stamp), "node": message.name,
                                 "level": int(message.level), "message": text})
            elif topic == "/move_base/result":
                status = message.status
                results.append({"time": wall(stamp), "goal_id": status.goal_id.id,
                                "status": int(status.status), "text": status.text})
            elif topic == "/book_base/held":
                holds.append({"time": wall(stamp), "held": bool(message.data)})

    motion = {}
    for topic, rows in positions.items():
        motion[topic] = {
            "first_pose": rows[0], "last_pose": rows[-1],
            "pose_span": [max(r[i] for r in rows) - min(r[i] for r in rows)
                          for i in range(3)],
        }
    summary = {
        "bag": str(args.bag), "start": wall(args.start), "end": wall(args.end),
        "connections": connection_info,
        "velocity": {topic: export(stats) for topic, stats in total.items()},
        "driver": {name: export(stats) for name, stats in driver.items()},
        "motion": motion, "results": results, "holds_in_window": holds,
        "per_second": [
            {"time": wall(second), "topics": {topic: export(stats)
                                               for topic, stats in topics.items()}}
            for second, topics in sorted(seconds.items())
        ],
        "logs": logs,
        "frequent_logs": [{"node": node, "message": text, "count": count}
                          for (node, text), count in log_counts.most_common(15)],
    }
    if args.json_out:
        args.json_out.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n")
    for section in ("start", "end", "velocity", "driver", "motion", "results",
                    "holds_in_window", "frequent_logs"):
        print(section, json.dumps(summary[section], ensure_ascii=False))
    for row in logs[:8] + (logs[-8:] if len(logs) > 8 else []):
        print("LOG", json.dumps(row, ensure_ascii=False))


if __name__ == "__main__":
    main()
