#!/usr/bin/env python3
"""Copy robot navigation reading material; reconcile additive course documents."""

import argparse
from datetime import datetime
import getpass
import hashlib
import json
from pathlib import Path
import shutil
import stat
from zoneinfo import ZoneInfo

import paramiko


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='192.168.31.241')
    parser.add_argument('--user', default='firefly')
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    book = root.parent
    moment = datetime.now(ZoneInfo('Asia/Shanghai'))
    run_id = moment.strftime('%Y%m%d_%H%M%S_%f')
    backup = root / 'backups' / run_id
    robot_book = '/home/firefly/car_ros_book/'
    package = robot_book + 'arm_view_ws/src/book_arm_viewer/'
    vendor = '/home/firefly/fyrobot_ws/src/fyrobot/'
    documents = ['22_导航接入与运行流程.md', '23_导航到站后自动视觉抓取.md']
    mappings = []
    for relative in [
        'CMakeLists.txt', 'package.xml', 'src/nav_goal_client.cpp',
        'src/base_velocity_gate23.cpp', 'src/task_coordinator23.cpp',
        'launch/book_navigation.launch', 'launch/book_navigation23.launch',
        'launch/book_task23.launch', 'launch/book_visual_pick21.launch',
        'config/task23.yaml', 'config/vision21.yaml', 'config/pick21.yaml',
        'rviz/navigation.rviz',
    ]:
        mappings.append((package + relative, 'book_arm_viewer/' + relative))
    for relative in [
        'CMakeLists.txt', 'package.xml', 'include/fy_base.h',
        'src/fy_serial_node.cpp', 'launch/bringup_with_laser.launch',
        'launch/include/laser.launch', 'launch/include/lidar/ydlidar.launch',
        'param/ekf/robot_localization.yaml',
    ]:
        mappings.append((vendor + relative, 'vendor_fyrobot/' + relative))
    for name in ['book_robot_env.bash', 'book_navigation_start.bash']:
        mappings.append((robot_book + name, 'support/' + name))
    for extension in ['yaml', 'pgm']:
        name = 'room_20261017_194558.' + extension
        mappings.append(('/home/firefly/maps/' + name, 'maps/' + name))

    def save_local(path, content):
        if path.exists():
            if path.read_bytes() == content:
                return
            relative = path.relative_to(root) if path.is_relative_to(root) else Path('course_documents') / path.name
            saved = backup / relative
            saved.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, saved)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)

    password = getpass.getpass(f'SSH password for {args.user}@{args.host}: ')
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    records = []
    try:
        client.connect(args.host, username=args.user, password=password,
                       timeout=10, auth_timeout=10, look_for_keys=False, allow_agent=False)
        del password
        with client.open_sftp() as sftp:
            def read_remote(path):
                with sftp.open(path, 'rb') as stream:
                    return stream.read()

            # Preflight both documents before changing either copy.
            document_plan = []
            for name in documents:
                remote_path = robot_book + name
                remote = read_remote(remote_path)
                local_path = book / name
                local = local_path.read_bytes() if local_path.exists() else b''
                local_text, remote_text = local.decode().rstrip(), remote.decode().rstrip()
                if local_text == remote_text:
                    chosen = local if local else remote
                elif local_text.startswith(remote_text):
                    chosen = local
                elif remote_text.startswith(local_text):
                    chosen = remote
                else:
                    raise RuntimeError(f'{name}: both copies changed independently; merge manually')
                document_plan.append((name, remote_path, local_path, remote, chosen))

            for entry in sftp.listdir_attr(package + 'config/navigation'):
                if stat.S_ISREG(entry.st_mode):
                    mappings.append((package + 'config/navigation/' + entry.filename,
                                     'book_arm_viewer/config/navigation/' + entry.filename))
            # Fetch and verify a stable remote copy before updating local files.
            pending = []
            for source, destination in mappings:
                content = read_remote(source)
                if read_remote(source) != content:
                    raise RuntimeError(f'Robot file changed during copy: {source}; retry')
                pending.append((source, destination, content))

            for name, remote_path, local_path, remote, chosen in document_plan:
                save_local(local_path, chosen)
                if chosen != remote:
                    if read_remote(remote_path) != remote:
                        raise RuntimeError(f'{name}: robot document changed during sync')
                    remote_backup = remote_path + '.before_reading_sync_' + run_id + '.bak'
                    with sftp.open(remote_backup, 'wb') as stream:
                        stream.write(remote)
                    with sftp.open(remote_path, 'wb') as stream:
                        stream.write(chosen)
                    if read_remote(remote_path) != chosen:
                        raise RuntimeError(f'{name}: uploaded document verification failed')
                pending.append((remote_path, 'docs/' + name, chosen))

            for source, destination, content in pending:
                target = root / destination
                save_local(target, content)
                digest = hashlib.sha256(content).hexdigest()
                if hashlib.sha256(target.read_bytes()).hexdigest() != digest:
                    raise RuntimeError(f'Local verification failed: {destination}')
                records.append({'local': destination, 'remote': source,
                                'bytes': len(content), 'sha256': digest})
                print('VERIFIED ' + destination, flush=True)
    finally:
        client.close()

    manifest = {'synced_at': moment.isoformat(), 'host': args.host, 'user': args.user,
                'purpose': 'ROS1 navigation reading subset; not a complete buildable workspace',
                'file_count': len(records), 'files': records}
    save_local(root / 'SYNC_MANIFEST.json',
               (json.dumps(manifest, ensure_ascii=False, indent=2) + '\n').encode())
    print(f'COMPLETE: {len(records)} verified files in {root}')
    if backup.exists():
        print('Previous local versions: ' + str(backup))


if __name__ == '__main__':
    main()
