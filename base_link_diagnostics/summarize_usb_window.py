#!/usr/bin/env python3
"""Read-only, offline summary of watch_usb_full.py JSONL captures."""

import argparse
from collections import Counter
from datetime import datetime
import json
import math
from pathlib import Path
import struct


def aware_time(value):
    """Require an ISO timestamp with an explicit UTC offset (or Z)."""
    if not isinstance(value, str):
        raise ValueError('时间必须为带时区的 ISO 字符串')
    parsed = datetime.fromisoformat(value.replace('Z', '+00:00'))
    if parsed.tzinfo is None or parsed.utcoffset() is None:
        raise ValueError('时间必须带时区，例如 2026-11-04T15:45:00+08:00')
    return parsed


def cli_time(value):
    try:
        return aware_time(value)
    except (TypeError, ValueError) as error:
        raise argparse.ArgumentTypeError(str(error)) from error


def speed_frame(frame):
    """Validate the complete recorded CC 10 01 frame, not only its payload."""
    raw = bytes.fromhex(frame['frame_hex'])
    payload = bytes.fromhex(frame['payload_hex'])
    if len(raw) != 16 or raw[:3] != b'\xcc\x10\x01':
        raise ValueError('全帧长度或头部错误')
    checksum = 0
    for byte in raw:
        checksum ^= byte
    if checksum != 0:
        raise ValueError('XOR 校验错误')
    if len(payload) != 12 or payload != raw[3:-1]:
        raise ValueError('payload 与全帧不一致')
    velocity = struct.unpack('<fff', payload)
    if not all(math.isfinite(value) for value in velocity):
        raise ValueError('速度包含非有限数值')
    return velocity


def summarize(path, start=None, end=None, limit=20):
    starts, summaries = [], []
    malformed = Counter()
    out_completions = Counter()
    totals = Counter()
    examples = []
    packet_size = 64
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            if not line.strip():
                continue
            try:
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise ValueError('记录不是 JSON 对象')
                stamp = aware_time(row['time'])
            except (json.JSONDecodeError, KeyError, TypeError, ValueError):
                malformed['JSON/结构/时间'] += 1
                continue
            if row.get('kind') == 'start':
                starts.append((stamp, row))
                size = row.get('ftdi_packet_size', 64)
                if isinstance(size, int) and size > 2:
                    packet_size = size
                else:
                    malformed['FTDI 包大小'] += 1
                continue
            if row.get('kind') == 'summary':
                summaries.append((stamp, row))
                continue
            if row.get('kind') != 'usb':
                continue
            if (start is not None and stamp < start) or (
                    end is not None and stamp > end):
                continue
            totals['usb_rows'] += 1
            if row.get('truncated'):
                totals['truncated'] += 1
            direction, event, status = (row.get('direction'), row.get('event'),
                                        row.get('status'))
            if direction == 'out' and event == 'C':
                out_completions[str(status)] += 1
            decoded = row.get('frames', [])
            if not isinstance(decoded, list):
                malformed['frames 结构（窗口内）'] += 1
                decoded = []
            if direction == 'out' and event == 'S':
                totals['out_submissions'] += 1
                for frame in decoded:
                    if not isinstance(frame, dict):
                        malformed['frame 结构（窗口内）'] += 1
                        continue
                    try:
                        is_speed = (int(frame.get('head', ''), 0) == 0xcc and
                                    int(frame.get('command', ''), 0) == 1)
                    except (TypeError, ValueError):
                        malformed['frame 标识（窗口内）'] += 1
                        continue
                    if not is_speed:
                        continue
                    try:
                        velocity = speed_frame(frame)
                    except (KeyError, TypeError, ValueError, struct.error):
                        totals['invalid_speed_frames'] += 1
                        continue
                    totals['speed_frames'] += 1
                    if len(examples) < limit:
                        examples.append((row['time'], velocity))
            if direction == 'in' and event == 'C' and status == 0:
                totals['in_success'] += 1
                try:
                    payload = bytes.fromhex(row['payload_hex'])
                except (KeyError, TypeError, ValueError):
                    malformed['IN payload（窗口内）'] += 1
                    continue
                # Each USB packet includes two FTDI status bytes, even when
                # no UART data arrived. These bytes do not count as data.
                totals['in_uart_bytes'] += sum(
                    max(0, len(payload[offset:offset + packet_size]) - 2)
                    for offset in range(0, len(payload), packet_size))
                totals['in_frames'] += len(decoded)
                if row.get('truncated'):
                    totals['in_truncated_bytes'] += 1

    print('文件:', path)
    print('统计窗口（含两端）:', start.isoformat() if start else '文件起点',
          '至', end.isoformat() if end else '文件终点')
    print('start 记录数:', len(starts), 'summary 记录数:', len(summaries))
    if len(starts) == len(summaries) == 1 and starts[0][0] <= summaries[0][0]:
        capture_start, capture_end = starts[0][0], summaries[0][0]
        print('捕获边界:', capture_start.isoformat(), '至', capture_end.isoformat())
        fully_covered = ((start is None or capture_start <= start <= capture_end) and
                         (end is None or capture_start <= end <= capture_end))
        print('所选窗口在捕获边界内:', '是' if fully_covered else
              '否；即使 start/summary 齐全，也未完全覆盖所选窗口')
        print('设备:', {key: starts[0][1].get(key)
                       for key in ('tty', 'bus', 'address', 'ftdi_packet_size')})
    else:
        print('捕获边界不完整或包含多次捕获；无法确认窗口覆盖完整。')
    for stamp, row in summaries:
        print('整次捕获的 capture_stats（不限定窗口）:', stamp.isoformat(),
              row.get('capture_stats'))
    if not summaries:
        print('没有 summary，无法核实整次捕获的 received/dropped/if_dropped。')
    print('解析问题:', dict(malformed) or '无；JSON/结构/时间错误行按整个文件计数')
    print('窗口内 USB 记录:', totals['usb_rows'],
          'truncated 记录:', totals['truncated'])
    print('窗口内 OUT S 提交事件:', totals['out_submissions'])
    print('已解析 USB 提交速度帧（CC 10 01，长度/XOR/三浮点校验通过）:',
          totals['speed_frames'])
    print('记录为速度帧但校验失败:', totals['invalid_speed_frames'])
    for stamp, velocity in examples:
        print(stamp, '[vx, vy, wz]=', '[%s]' % ', '.join('%.6g' % x for x in velocity))
    if totals['speed_frames'] > len(examples):
        print('仅显示前', limit, '帧；总数仍包含窗口内全部已解析帧。')
    print('OUT C 完成事件 status 计数:', dict(out_completions))
    print('OUT C 非零 status 计数:',
          {key: value for key, value in out_completions.items() if key != '0'})
    print('IN C status=0 事件:', totals['in_success'],
          '去除 FTDI 状态后的实际捕获数据字节:', totals['in_uart_bytes'],
          '日志已解析上行帧:', totals['in_frames'])
    if totals['in_truncated_bytes']:
        print('上述 IN 字节含截断记录中的已捕获部分，不能代表完整接收量。')
    print('提交帧不等于底板收到或执行；本格式无 URB ID，未做提交/完成配对。')
    print('无数据、缺少边界或存在丢包时，不据此给出故障根因。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('jsonl', type=Path)
    parser.add_argument('--start', type=cli_time, help='带时区的 ISO 时间，含起点')
    parser.add_argument('--end', type=cli_time, help='带时区的 ISO 时间，含终点')
    parser.add_argument('--limit', type=int, default=20, help='最多列出多少速度帧，默认 20')
    args = parser.parse_args()
    if args.start and args.end and args.start > args.end:
        parser.error('--start 不能晚于 --end')
    if args.limit < 0:
        parser.error('--limit 不能为负数')
    try:
        summarize(args.jsonl, args.start, args.end, args.limit)
    except OSError as error:
        parser.exit(2, '无法读取文件: %s\n' % error)


if __name__ == '__main__':
    main()
