#!/usr/bin/env python3
"""Read-only robot snapshot transport. Archives are written on the local computer."""
import argparse
import datetime
import getpass
import hashlib
import json
import logging
import pathlib
import shlex
import tarfile
import time
from zoneinfo import ZoneInfo

import paramiko


def command(client, source):
    stdin, stdout, stderr = client.exec_command(
        "bash -lc " + shlex.quote(source), timeout=60
    )
    data = stdout.read()
    errors = stderr.read().decode(errors="replace")
    status = stdout.channel.recv_exit_status()
    stdin.close()
    stdout.close()
    stderr.close()
    if status:
        raise RuntimeError("Remote inspection failed: " + errors)
    return data.decode(errors="replace")


def archive(client, directory, label, paths):
    stat = client.open_sftp()
    existing = []
    try:
        for path in paths:
            try:
                stat.lstat("/" + path)
                existing.append(path)
            except FileNotFoundError:
                pass
    finally:
        stat.close()
    if not existing:
        raise RuntimeError("No snapshot inputs for " + label)
    archive_path = directory / (label + ".tar.gz")
    partial_path = archive_path.with_suffix(archive_path.suffix + ".partial")
    remote = "set -o pipefail; tar -C / --null --verbatim-files-from -T - -cf - | gzip -1"
    stdin, stdout, stderr = client.exec_command(
        "bash -lc " + shlex.quote(remote)
    )
    stdin.write("\0".join(existing) + "\0")
    stdin.flush()
    stdin.channel.shutdown_write()
    digest = hashlib.sha256()
    total = 0
    started = time.monotonic()
    last = started
    print("Archiving " + label + ": " + str(len(existing)) + " root paths", flush=True)
    with partial_path.open("xb") as target:
        while True:
            data = stdout.read(1024 * 1024)
            if not data:
                break
            target.write(data)
            digest.update(data)
            total += len(data)
            now = time.monotonic()
            if now - last >= 15:
                print(label + ": %.1f MiB received, %.0f seconds" %
                      (total / 2**20, now - started), flush=True)
                last = now
    errors = stderr.read().decode(errors="replace")
    status = stdout.channel.recv_exit_status()
    stdin.close()
    stdout.close()
    stderr.close()
    if status:
        (directory / (label + ".errors.txt")).write_text(errors)
        raise RuntimeError("Archive failed (%d): %s" % (status, errors[:1500]))
    partial_path.rename(archive_path)
    if errors:
        (directory / (label + ".warnings.txt")).write_text(errors)
    print("Received " + label + ": %.1f MiB" % (total / 2**20), flush=True)
    return {
        "file": archive_path.name,
        "bytes": total,
        "sha256": digest.hexdigest(),
        "source_paths": ["/" + p for p in existing],
        "tar_exit_status": status,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", required=True)
    parser.add_argument("--user", default="firefly")
    parser.add_argument("--destination", required=True)
    parser.add_argument("--supplement-to")
    args = parser.parse_args()
    password = getpass.getpass("Robot SSH password: ")
    logging.getLogger("paramiko").setLevel(logging.CRITICAL)
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    client.connect(args.host, username=args.user, password=password,
                   timeout=10, auth_timeout=10, banner_timeout=10,
                   allow_agent=False, look_for_keys=False)
    del password
    if args.supplement_to:
        directory = pathlib.Path(args.supplement_to)
        metadata = json.loads((directory / "manifest.json").read_text())
        try:
            record = archive(client, directory,
                "05_camera_sources_firmware_and_startup", [
                    "home/firefly/Documents", "home/firefly/Downloads",
                    "home/firefly/.034523022185.20230703_174803.bin",
                    "home/firefly/.ros/easy_handeye", "home/firefly/.ros/camera_info",
                    "home/firefly/.config/autostart", "etc/xdg/autostart",
                ])
        finally:
            client.close()
        import gzip
        count = 0
        raw_bytes = 0
        with gzip.open(directory / record["file"], "rb") as stream:
            with tarfile.open(fileobj=stream, mode="r|") as contents:
                with (directory / (record["file"][:-3] + ".files.txt")).open("x") as listing:
                    for entry in contents:
                        count += 1
                        if entry.isfile():
                            raw_bytes += entry.size
                        listing.write(entry.name + "\n")
            while stream.read(1024 * 1024):
                pass
        record.update(member_count=count, regular_file_bytes=raw_bytes,
                      tar_and_gzip_verified=True)
        metadata["archives"].append(record)
        (directory / "manifest.json").write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2))
        (directory / "SHA256SUMS").write_text("".join(
            p["sha256"] + "  " + p["file"] + "\n" for p in metadata["archives"]))
        print("Supplement verified: %d entries" % count, flush=True)
        return
    stamp = datetime.datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S")
    directory = pathlib.Path(args.destination) / ("firefly_" + stamp)
    directory.mkdir(parents=True, exist_ok=False)
    print("Snapshot destination: " + str(directory), flush=True)
    metadata = {
        "host": args.host,
        "user": args.user,
        "created_at": datetime.datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(),
        "semantics": "Current filesystem snapshot; not a verified untouched factory image",
        "archives": [],
    }
    try:
        workspace_text = command(client,
            "find /home/firefly -maxdepth 1 -type d -name '*ws' -printf '%f\\n' | sort")
        workspaces = ["home/firefly/" + p for p in workspace_text.splitlines()]
        (directory / "system_inventory.txt").write_text(command(client,
            "hostname; date -Is; uname -a; cat /etc/os-release; "
            "dpkg --print-architecture; "
            "dpkg-query -W -f='${binary:Package}\\t${Version}\\t${Architecture}\\n'; "
            "ls -l /dev/learm /dev/ydlidar /dev/ttyAMA0 2>/dev/null"))
        (directory / "workspace_inventory.txt").write_text(command(client,
            "find /home/firefly -maxdepth 1 -type d -name '*ws' -print; "
            "find /home/firefly -maxdepth 1 -type d -name '*ws' -exec du -sh {} +"))
        groups = [
            ("01_vendor_workspaces", workspaces + [
                "home/firefly/1、启动后台程序.sh", "home/firefly/2、启动QT界面.sh",
                "home/firefly/ydlidar_ws.tar.xz", "home/firefly/visiontracker_ws.tar.xz",
            ]),
            ("02_current_course_and_maps", [
                "home/firefly/car_ros_book", "home/firefly/maps", "home/firefly/.rviz",
            ]),
            ("03_runtime_and_robot_configuration", [
                "opt/ros", "usr/local", "etc/udev/rules.d", "etc/systemd/system",
                "etc/rc.local", "etc/ros", "etc/ld.so.conf", "etc/ld.so.conf.d",
                "etc/apt/sources.list", "etc/apt/sources.list.d", "etc/apt/trusted.gpg",
                "etc/apt/trusted.gpg.d", "usr/share/keyrings",
                "home/firefly/.bashrc", "home/firefly/.profile", "home/firefly/.zshrc",
                "home/firefly/.pam_environment", "home/firefly/.realsense-config.json",
                "home/firefly/.99-realsense-libusb.rules",
            ]),
            ("04_vendor_sdks_and_source_builds", [
                "home/firefly/MYNT-EYE-S-SDK-UBUNTU20.04-main",
                "home/firefly/opencv-3.4.5", "home/firefly/boost_1_83_0",
                "home/firefly/pocketsphinx-5.0.2", "home/firefly/ve_pocketsphinx",
                "home/firefly/ve_pocketsphinx.tar.xz", "home/firefly/rosdistro",
            ]),
        ]
        for label, paths in groups:
            record = archive(client, directory, label, paths)
            metadata["archives"].append(record)
            (directory / "manifest.json").write_text(
                json.dumps(metadata, ensure_ascii=False, indent=2))
            (directory / "SHA256SUMS").write_text("".join(
                p["sha256"] + "  " + p["file"] + "\n" for p in metadata["archives"]))
    finally:
        client.close()
    print("All archives transferred. Validating local tar/gzip streams.", flush=True)
    for record in metadata["archives"]:
        path = directory / record["file"]
        count = 0
        raw_bytes = 0
        import gzip
        with gzip.open(path, "rb") as compressed:
            with tarfile.open(fileobj=compressed, mode="r|") as contents:
                with (directory / (path.stem + ".files.txt")).open("x") as listing:
                    for entry in contents:
                        listing.write(entry.name + "\n")
                        count += 1
                        if entry.isfile():
                            raw_bytes += entry.size
            while compressed.read(1024 * 1024):
                pass
        record["member_count"] = count
        record["regular_file_bytes"] = raw_bytes
        record["tar_and_gzip_verified"] = True
        print("Verified %s: %d entries" % (record["file"], count), flush=True)
        (directory / "manifest.json").write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2))
    print("SNAPSHOT COMPLETE: " + str(directory), flush=True)


if __name__ == "__main__":
    main()
