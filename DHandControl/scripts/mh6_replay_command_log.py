#!/usr/bin/env python3
"""Play back saved MH6 targets in the terminal or explicitly on the robot."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

from mh6_actuator_preview import prepare_packet
from mh6_atomic_protocol import MODES, packet_words
from mh6_hardware_config import CHANNELS, DEFAULT_HARDWARE_CONFIG, HardwareConfig
from mh6_transport_defaults import DEFAULT_CONTROL_TRANSPORT



def read_commands(path: Path):
    previous_timestamp = -math.inf
    with path.open(encoding='utf-8') as source:
        for line_number, line in enumerate(source, start=1):
            try:
                row = json.loads(line)
                timestamp = float(row['timestamp'])
                positions = tuple(row['control']['positions'][name] for name in CHANNELS)
                if not math.isfinite(timestamp) or timestamp < previous_timestamp:
                    raise ValueError('timestamps must be finite and nondecreasing')
                if any(type(position) is not int for position in positions):
                    raise ValueError('expected nine integer motor targets')
            except (KeyError, TypeError, ValueError) as error:
                raise ValueError(f'{path}:{line_number}: {error}') from error
            previous_timestamp = timestamp
            yield timestamp, positions, row


def replay(path: Path) -> None:
    commands = read_commands(path)
    first = next(commands, None)
    if first is None:
        raise ValueError(f'{path}: empty command log')

    first_timestamp, first_positions, _ = first
    refresh = sys.stdout.isatty()
    line_end = '\r' if refresh else '\n'
    print(f'{"Time (s)":>8} ' + ' '.join(f'{name:>5}' for name in CHANNELS), flush=True)
    start = time.monotonic()
    print(f'{0:8.3f} ' + ' '.join(f'{value:5d}' for value in first_positions),
          end=line_end, flush=True)
    frames, elapsed = 1, 0.0
    for timestamp, positions, _ in commands:
        elapsed = timestamp - first_timestamp
        remaining = start + elapsed - time.monotonic()
        if remaining > 0:
            time.sleep(remaining)
        print(f'{elapsed:8.3f} ' + ' '.join(f'{value:5d}' for value in positions),
              end=line_end, flush=True)
        frames += 1
    if refresh:
        print()
    print(f'Completed offline replay: {frames} frames, {elapsed:.2f} s')


def prepare_hardware_replay(path: Path, config: HardwareConfig):
    """Validate the complete trajectory before opening a connection."""
    missing = config.missing()
    if missing:
        raise ValueError('incomplete hardware configuration: ' + ', '.join(missing))
    specs = [config.actuators[name] for name in CHANNELS]
    previous = [spec['initial_position'] for spec in specs]
    last_timestamp = -math.inf
    frames = []
    for index, (timestamp, positions, row) in enumerate(read_commands(path)):
        try:
            if row.get('format_version') != 2 or row.get('frame_index') != index:
                raise ValueError('expected a complete format-version-2 command log with consecutive frame indices')
            if timestamp <= last_timestamp:
                raise ValueError('hardware playback needs strictly increasing timestamps')
            control = row['control']
            if control.get('fixed_branch') != config.fixed_branch:
                raise ValueError('recorded palm branch differs from the configured fixed branch')
            execution = row.get('execution')
            if (not isinstance(execution, dict) or execution.get('hardware_enabled') is not True
                    or execution.get('status') not in ('HOST_WRITTEN_UNCONFIRMED', 'WRITE_ACKNOWLEDGED')):
                raise ValueError('frame has no successful recorded host write')
            for name, position, reference, spec in zip(CHANNELS, positions, previous, specs):
                if not spec['min'] <= position <= spec['max']:
                    raise ValueError(f'{name} target {position} outside [{spec["min"]}, {spec["max"]}]')
                if abs(position - reference) > spec['max_position_step']:
                    raise ValueError(f'{name} step {reference} -> {position} exceeds {spec["max_position_step"]}')
            packet = prepare_packet({
                'positions': dict(zip(CHANNELS, positions)),
                'servo_move_time_ms': control['servo_move_time_ms'],
                'missing_configuration': [],
            })
            packet_words(packet)
            if execution.get('packet') != packet:
                raise ValueError('recorded write packet differs from the archived motor targets or move time')
        except (KeyError, ValueError) as error:
            raise ValueError(f'{path}:{index + 1}: {error}') from error
        frames.append((timestamp, packet))
        previous, last_timestamp = positions, timestamp
    if not frames:
        raise ValueError(f'{path}: empty command log')
    return frames


def send_replay(frames, sender) -> None:
    """Preserve every recorded interval, stretching playback if writes run late."""
    try:
        sender.start()
        start = time.monotonic()
        previous_timestamp = frames[0][0]
        sent_at = start
        for index, (timestamp, packet) in enumerate(frames):
            remaining = sent_at + (timestamp - previous_timestamp) - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            sent_at = time.monotonic()
            if sender.send(packet) is not True:
                result = getattr(sender.hand, 'last_move_result', None)
                raise RuntimeError(f'write failed on frame {index}; previous writes: {index}; {result}')
            previous_timestamp = timestamp
        print(f'Completed hardware replay: {len(frames)} writes in {time.monotonic() - start:.2f} s')
    finally:
        sender.stop()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path, help='Archived MH6 command JSONL')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--check-only', action='store_true', help='Validate hardware playback without opening the port')
    mode.add_argument('--enable-hardware', action='store_true', help='Send the archived commands to the robot')
    parser.add_argument('--confirm-initial-position', action='store_true',
                        help='Operator confirms all nine motors already match configured initial_position')
    parser.add_argument('--no-feedback', action='store_true', help='Opt in to playback without status polling')
    parser.add_argument('--port', default='/dev/ttyUSB0')
    parser.add_argument('--baudrate', type=int, default=115200)
    parser.add_argument('--control-transport', choices=MODES, default=DEFAULT_CONTROL_TRANSPORT)
    parser.add_argument('--hardware-config', type=Path, default=DEFAULT_HARDWARE_CONFIG)
    args = parser.parse_args()
    if args.enable_hardware and not (args.confirm_initial_position and args.no_feedback):
        parser.error('--enable-hardware requires --confirm-initial-position and --no-feedback')
    try:
        path = args.log.expanduser()
        if args.enable_hardware or args.check_only:
            config = HardwareConfig.load(args.hardware_config)
            frames = prepare_hardware_replay(path, config)
            print(f'Hardware replay checks passed: {len(frames)} frames, '
                  f'{frames[-1][0] - frames[0][0]:.2f} s', flush=True)
            if args.enable_hardware:
                from mh6_teleop_run import HardwareSender

                sender = HardwareSender(port=args.port, baudrate=args.baudrate, hardware_config=config,
                                        enable_motion=True, control_transport=args.control_transport)
                send_replay(frames, sender)
        else:
            replay(path)
    except KeyboardInterrupt:
        print()
        return 130
    except (OSError, RuntimeError, ValueError) as error:
        print(f'ERROR: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
