#!/usr/bin/env python3
"""Bounded ROS1 base test. Default: checks only; --run explicitly sends motion.

Run on the lifted robot with the original serial driver stopped and
base_probe.launch running. This script never opens a serial device. Software
zero commands cannot guarantee stopping a blocked driver or faulty controller.
"""
import argparse
from collections import Counter
import datetime as dt
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import threading
import time
import xmlrpc.client


ROOT = Path(__file__).resolve().parent
TOPIC = '/base_probe/cmd_vel'
DRIVER = '/fy_base_probe'


def timestamp(epoch=None):
    return dt.datetime.fromtimestamp(
        time.time() if epoch is None else epoch, dt.timezone.utc
    ).astimezone().isoformat(timespec='milliseconds')


class TimeoutTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 2.0
        return connection


def rpc(uri, method, caller, *args):
    with xmlrpc.client.ServerProxy(uri, transport=TimeoutTransport()) as proxy:
        code, message, value = getattr(proxy, method)(caller, *args)
    if code != 1:
        raise RuntimeError('%s: %s' % (method, message))
    return value


class Probe:
    def __init__(self, rospy, twist_type, output):
        self.rospy = rospy
        self.twist_type = twist_type
        self.output = output
        self.lock = threading.Lock()
        self.phase_name = 'preflight'
        self.cancelled = threading.Event()
        self.guard_done = threading.Event()
        self.guard_error = None
        self.log_error = None
        self.closed = False
        self.raw_at = None
        self.zero_callback_at = None
        self.counts = Counter()
        self.pub = rospy.Publisher(TOPIC, twist_type, queue_size=1, latch=False)

    def emit(self, kind, **values):
        with self.lock:
            if self.closed:
                return
            row = dict(time=timestamp(), monotonic=time.monotonic(),
                       kind=kind, phase=self.phase_name, **values)
            try:
                self.output.write(json.dumps(row, ensure_ascii=False) + '\n')
                self.output.flush()
            except OSError as exc:
                self.log_error = str(exc)
                raise

    def note(self, kind, **values):
        """Record an error without allowing a full disk to bypass zero output."""
        try:
            self.emit(kind, **values)
        except (OSError, ValueError):
            pass

    def raw(self, message):
        source = getattr(message, '_connection_header', {}).get('callerid')
        if source == DRIVER:
            with self.lock:
                self.raw_at = time.monotonic()
                self.counts['raw'] += 1
        self.emit('raw_odom', source=source,
                  stamp=message.header.stamp.to_sec(),
                  velocity=[message.twist.twist.linear.x,
                            message.twist.twist.linear.y,
                            message.twist.twist.angular.z])

    def rosout(self, message):
        if message.name != DRIVER:
            return
        match = re.search(r'I heard linear velocity: x-\[([^]]+)\],y-\[([^]]+)\]',
                          message.msg)
        if not match:
            return
        x, y = map(float, match.groups())
        with self.lock:
            self.counts['callback'] += 1
            self.counts['callback_zero' if x == 0 and y == 0 else 'callback_nonzero'] += 1
            if x == 0 and y == 0:
                self.zero_callback_at = time.monotonic()
        self.emit('driver_callback', stamp=message.header.stamp.to_sec(),
                  xy=[x, y], note='回调日志在串口写入前；不是写入或执行确认')

    def graph(self):
        caller = self.rospy.get_name()
        uri = os.environ.get('ROS_MASTER_URI', 'http://127.0.0.1:11311')
        publishers, subscribers, _ = rpc(uri, 'getSystemState', caller)
        publishers, subscribers = dict(publishers), dict(subscribers)
        extras = set(publishers.get(TOPIC, [])) - {caller}
        if extras:
            raise RuntimeError('独立测试话题出现其他发布者：' + repr(sorted(extras)))
        if DRIVER not in subscribers.get(TOPIC, []):
            raise RuntimeError('测试驱动没有订阅 ' + TOPIC)
        if set(publishers.get('/raw_odom', [])) != {DRIVER}:
            raise RuntimeError('/raw_odom 发布者不是唯一的测试驱动：' +
                               repr(publishers.get('/raw_odom', [])))
        node_uri = rpc(uri, 'lookupNode', caller, DRIVER)
        publisher_uri = rpc(uri, 'lookupNode', caller, caller)
        bus = rpc(node_uri, 'getBusInfo', caller)
        # roscpp subscriptions expose the peer's XMLRPC URI; rospy may expose
        # callerid. Do not mistake a monitor subscriber for the driver.
        peers = {caller.rstrip('/'), publisher_uri.rstrip('/')}
        connected = any(len(item) >= 6 and str(item[1]).rstrip('/') in peers and
                        item[2] in ('i', 'b') and item[4] == TOPIC and item[5]
                        for item in bus)
        if not connected:
            raise RuntimeError('尚未确认本发布者到测试驱动的实际 ROS 连接')
        return dict(publishers=publishers.get(TOPIC, []), driver_uri=node_uri)

    def guard(self):
        while not self.guard_done.is_set():
            try:
                self.graph()
            except Exception as exc:
                with self.lock:
                    self.guard_error = str(exc)
                self.note('graph_error', error=str(exc))
                return
            self.guard_done.wait(0.5)

    def healthy(self):
        if self.cancelled.is_set() or self.rospy.is_shutdown():
            raise RuntimeError('收到中止信号')
        with self.lock:
            age = math.inf if self.raw_at is None else time.monotonic() - self.raw_at
            error = self.guard_error
            log_error = self.log_error
        if error:
            raise RuntimeError(error)
        if log_error:
            raise RuntimeError('诊断记录写入失败：' + log_error)
        if age > 0.75:
            raise RuntimeError('测试驱动 /raw_odom 已 %.3f 秒未更新；中止运动' % age)

    def phase(self, name, seconds, x=0.0, enforce=True):
        self.phase_name = name
        start_wall = timestamp()
        print('%s  %s：vx=%.2f，持续 %.1f 秒' % (start_wall, name, x, seconds), flush=True)
        self.emit('phase_begin', velocity=[x, 0, 0], duration_s=seconds)
        message = self.twist_type()
        message.linear.x = x
        sent = 0
        deadline = time.monotonic() + seconds
        next_tick = time.monotonic()
        try:
            while time.monotonic() < deadline:
                if enforce:
                    self.healthy()
                self.pub.publish(message)
                sent += 1
                with self.lock:
                    self.counts['publish_nonzero' if x else 'publish_zero'] += 1
                self.emit('publish_call', velocity=[x, 0, 0])
                next_tick += 0.05
                time.sleep(max(0, min(0.05, next_tick - time.monotonic(),
                                     deadline - time.monotonic())))
        finally:
            self.note('phase_end', start_time=start_wall, publish_calls=sent)

    def best_effort_zero(self, seconds=2.0):
        """Publishing zero must not depend on successful stdout or disk writes."""
        self.phase_name = 'final_zero_best_effort'
        self.note('phase_begin', velocity=[0, 0, 0], duration_s=seconds)
        message = self.twist_type()
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            try:
                self.pub.publish(message)
                with self.lock:
                    self.counts['publish_zero'] += 1
                self.note('publish_call', velocity=[0, 0, 0])
            except Exception as exc:
                self.note('zero_publish_error', error=str(exc))
            time.sleep(0.05)
        self.note('phase_end')

    def execute(self, trials):
        try:
            zero_start = time.monotonic()
            self.phase('initial_zero', 3.0)
            with self.lock:
                zero_seen = self.zero_callback_at
            if zero_seen is None or zero_seen < zero_start:
                raise RuntimeError('零速回调未确认；保留日志，本次不发送非零速度')
            for trial in range(1, trials + 1):
                self.graph()
                self.healthy()
                self.phase('trial_%d_move' % trial, 1.0, 0.3)
                stop_start = time.monotonic()
                self.phase('trial_%d_zero' % trial, 3.0)
                with self.lock:
                    zero_seen = self.zero_callback_at
                if zero_seen is None or zero_seen < stop_start:
                    raise RuntimeError('收尾零速回调未确认；不继续下一轮')
        finally:
            # This is best effort, including after Ctrl+C. It cannot stop a
            # blocked driver, a stalled MCU, SIGKILL or a power/network failure.
            self.best_effort_zero()


class Capture:
    def __init__(self, directory):
        self.directory = directory
        self.process = None
        self.streams = []

    def start(self):
        for filename in ('usb.jsonl', 'usb.stderr'):
            self.streams.append((self.directory / filename).open('x'))
        self.process = subprocess.Popen(
            ['sudo', '-n', 'python3', '-u', str(ROOT / 'watch_usb_full.py'), '--seconds', '45'],
            stdout=self.streams[0], stderr=self.streams[1])
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            with (self.directory / 'usb.jsonl').open() as stream:
                line = stream.readline()
            if line:
                try:
                    if json.loads(line).get('kind') == 'start':
                        return
                except json.JSONDecodeError:
                    pass
            if self.process.poll() is not None:
                break
            time.sleep(0.1)
        raise RuntimeError('USB抓包未确认启动；查看 usb.stderr。本次不运动')

    def finish(self):
        if self.process is not None:
            print('运动程序已进入收尾；等待本次45秒被动抓包结束。', flush=True)
            try:
                self.process.wait(timeout=47)
            except subprocess.TimeoutExpired:
                print('抓包子进程未按期退出；本次USB记录不完整，PID=%d' % self.process.pid,
                      flush=True)
        for stream in self.streams:
            stream.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true', help='明确开始架空运动；默认只检查')
    parser.add_argument('--trials', type=int, choices=(1, 2, 3), default=1)
    parser.add_argument('--usb', action='store_true', help='同时启动45秒被动USB抓包，先sudo -v')
    args = parser.parse_args()
    if args.usb and not args.run:
        parser.error('--usb 仅与 --run 一起使用')
    # ROS imports stay here so --help and offline checks work without ROS1.
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Log

    root = ROOT / 'probe_runs'
    root.mkdir(exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix=dt.datetime.now().strftime('%Y%m%d_%H%M%S_'),
                                      dir=str(root)))
    print('记录目录：' + str(directory), flush=True)
    capture = Capture(directory) if args.usb else None
    result = 1
    with (directory / 'motion.jsonl').open('x') as stream:
        rospy.init_node('base_motion_probe', anonymous=True, disable_signals=True)
        probe = Probe(rospy, Twist, stream)
        signal.signal(signal.SIGINT, lambda *_: probe.cancelled.set())
        signal.signal(signal.SIGTERM, lambda *_: probe.cancelled.set())
        subscriptions = [rospy.Subscriber('/raw_odom', Odometry, probe.raw, queue_size=100),
                         rospy.Subscriber('/rosout_agg', Log, probe.rosout, queue_size=200)]
        guard = None
        try:
            if rospy.get_param('/use_sim_time', False):
                raise RuntimeError('/use_sim_time=True；实车测试应先确认时间配置')
            probe.emit('start', run_motion=args.run, trials=args.trials,
                       note='publish_call为调用次数；回调/USB/动作是不同证据')
            deadline = time.monotonic() + 8
            last_error = None
            while time.monotonic() < deadline:
                if probe.cancelled.is_set():
                    raise RuntimeError('收到中止信号')
                try:
                    state = probe.graph()
                    probe.healthy()
                    probe.emit('preflight_ok', **state)
                    break
                except Exception as exc:
                    last_error = exc
                    time.sleep(0.1)
            else:
                raise RuntimeError('检查未通过：' + str(last_error))
            if args.run:
                if capture:
                    capture.start()
                guard = threading.Thread(target=probe.guard, daemon=True)
                guard.start()
                probe.execute(args.trials)
                print('速度阶段结束。请现场确认车轮已经停止。', flush=True)
            else:
                print('只读检查通过；没有发布任何速度。', flush=True)
            result = 0
        except Exception as exc:
            probe.note('abort', error=str(exc))
            print('中止：' + str(exc), flush=True)
            print('若车轮未停，现场断动力；不要靠重启或RESET继续试。', flush=True)
        finally:
            probe.guard_done.set()
            if guard is not None:
                guard.join(timeout=7)
            if capture:
                capture.finish()
            for sub in subscriptions:
                sub.unregister()
            probe.pub.unregister()
            with probe.lock:
                counts = dict(probe.counts)
            probe.note('summary', counts=counts, result=result)
            with probe.lock:
                probe.closed = True
            rospy.signal_shutdown('probe complete')
            print('本次计数：' + json.dumps(counts, ensure_ascii=False), flush=True)
    if capture and (directory / 'usb.jsonl').exists():
        subprocess.run(['python3', str(ROOT / 'summarize_usb_window.py'),
                        str(directory / 'usb.jsonl')], check=False)
    print('完整记录目录：' + str(directory), flush=True)
    return result


if __name__ == '__main__':
    raise SystemExit(main())
