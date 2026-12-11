#!/usr/bin/env python3
"""
Plain Vision Pro to MH6 mapping runner.

Flow:
VisionProHandStream -> human calibration -> MH6HandMapper -> inward-only palm adapter
-> v2 closed-chain solver -> fixed-root, position-only nine-channel preview.

--solver-only stops at solver returns and records per-frame solution rates.
Live hardware control requires explicit output and feedback mode selection.
"""

from __future__ import annotations

import argparse
import copy
from dataclasses import asdict, replace
from datetime import datetime
import json
import math
from pathlib import Path
import time
from numbers import Real
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from mh6_mapping import MappingCalibration, MH6HandMapper
from mh6_intent_fusion import ThumbParticipationFusion, DEFAULT_INTENT_FUSION_PATH
from mh6_mapping_calibration import calibration_from_session
from mh6_hand_session import HandSessionRecorder, ReplayHandStream
from mh6_palm_fallback import PalmFallbackController
from mh6_palm_solver import MH6PalmSolver
from mh6_palm_solver_adapter import (
    DEFAULT_CALIBRATION_PATH,
    PalmAdapterCalibration,
    PalmSolverAdapter,
)
from mh6_palm_solution_selector import PalmInputSlewLimiter, PalmSolutionSelector
from mh6_hardware_config import HardwareConfig, DEFAULT_HARDWARE_CONFIG, PALM
from mh6_actuator_preview import NineChannelPreview, prepare_packet
from mh6_actuator_io import ActuatorIO
from mh6_atomic_protocol import AtomicHandTransport, MODES
from mh6_transport_defaults import DEFAULT_CONTROL_TRANSPORT
from mh6_solver_evaluation import (
    PalmSolverTestRecorder,
    evaluate_palm_solver,
    validate_solver_test_config,
)
from visionpro_stream import VisionProHandStream
from mh6_calibration_voice import CalibrationVoice, add_voice_arguments
from mh6_guided_calibration import (
    add_guided_arguments, run_guided_calibration, calibration_from_staged_stream,
    validate_timing, save_report, STAGED_PROTOCOLS,
)


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Vision Pro to MH6 mapping runner")
    parser.add_argument("--avp-ip", default="192.168.8.145", help="IP address of the Apple Vision Pro device")
    parser.add_argument("--hand", choices=("right",), default="right")
    parser.add_argument("--origin", choices=("avp", "sim"), default="avp")
    parser.add_argument("--rate", type=float, default=30.0,
                        help="Target live control-loop frequency in Hz (default: 30); replay uses recording timing.")
    parser.add_argument("--feedback-rate", type=float, default=10.,
                        help="Aggregate feedback queries per second (one channel per slot, default: 10).")
    parser.add_argument("--serial-timeout", type=float, default=.15,
                        help="Modbus transaction timeout in seconds; failed sends are not retried.")
    parser.add_argument("--control-transport", choices=MODES, default=DEFAULT_CONTROL_TRANSPORT,
                        help="Streaming wire protocol; atomic modes require matching firmware. Default follows the experiment branch.")
    parser.add_argument("--intent-fusion", choices=("thumb_participation","legacy"), default="thumb_participation",
                        help="Intent policy: thumb participation replaces tripod on this branch; legacy is for offline comparison.")
    parser.add_argument("--intent-fusion-config", default=str(DEFAULT_INTENT_FUSION_PATH),
                        help="Thumb blend weights and independent vertical/lateral gains.")
    parser.add_argument("--vertical-intent-weights", type=float, nargs=3,
                        metavar=("GRASP", "OPPOSITION", "THUMB"),
                        help="Distal transverse weights in percentage points. Each value is divided by 100; the total may exceed 100.")
    parser.add_argument("--lateral-intent-weights", type=float, nargs=3,
                        metavar=("GRASP", "OPPOSITION", "THUMB"),
                        help="Longitudinal weights in percentage points. Each value is divided by 100; the total may exceed 100.")
    parser.add_argument("--vertical-intent-gain", type=float, default=1.0,
                        help="Scale the distal transverse weighted sum before clipping to [0,1] (default: %(default)s).")
    parser.add_argument("--lateral-intent-gain", type=float, default=1.0,
                        help="Scale the longitudinal weighted sum before clipping to [0,1] (default: %(default)s).")
    parser.add_argument("--solver-thumb-gain", type=float, default=1.5,
                        help="Scale the oblique thumb input before the Solver, with clipping to [0,1] (default: %(default)s).")
    parser.add_argument("--finger-bend-gain", type=float, default=1.2,
                        help="Scale all five filtered finger bends before motor conversion, with clipping to [0,1] (default: %(default)s).")
    parser.add_argument("--m4-gain", type=float, default=1.5,
                        help="Scale filtered thumb elevation before M4 position conversion, with clipping to [0,1] (default: %(default)s).")
    parser.add_argument("--calibrate-seconds", type=float, default=3.0)
    parser.add_argument(
        "--range-calibrate-seconds",
        type=float,
        default=8.0,
        help="Historical neutral/range flow only: time for two natural-to-grasp cycles.",
    )
    calibration_group = parser.add_mutually_exclusive_group()
    calibration_group.add_argument(
        "--mapping-calibration",
        help="Load fixed human mapping parameters from JSON and skip calibration frames.",
    )
    calibration_group.add_argument(
        "--calibration-session",
        help="Build human mapping parameters from neutral/range frames in a separate NPZ.",
    )
    calibration_group.add_argument(
        "--use-default-calibration", action="store_true",
        help="Use built-in fixed human mapping parameters for development tests.",
    )
    parser.add_argument(
        "--save-mapping-calibration",
        help="Export the human mapping parameters used in this run as reusable JSON.",
    )
    parser.add_argument("--enable-hardware", action="store_true")
    parser.add_argument("--lock-palm", action="store_true",
                        help="Hold M1 through M3 at their startup targets. F1 through F5 and thumb abduction (M4) track.")
    feedback_group = parser.add_mutually_exclusive_group()
    feedback_group.add_argument("--record-feedback", action="store_true",
                                help="After sending live targets, poll one due actuator and log its feedback in the command JSONL.")
    feedback_group.add_argument("--no-feedback", action="store_true",
                        help="Disable host feedback logging; the V2.0.4 controller still monitors finger loads locally.")
    parser.add_argument("--confirm-initial-position", action="store_true",
                        help="Operator confirms all nine motors already match configured initial_position; no automatic startup move.")
    parser.add_argument("--hardware-config", default=str(DEFAULT_HARDWARE_CONFIG),
                        help="Unified nine-actuator JSON; null fields block their output acceptance.")
    parser.add_argument(
        "--solver-only", action="store_true",
        help="Save each mapped pose and solver result to files without console data previews or control guards.",
    )
    parser.add_argument(
        "--solver-input", choices=("raw", "filtered"), default="raw",
        help="Input for --solver-only: raw Mapping output (default), or its low-pass filtered output.",
    )
    parser.add_argument(
        "--solver-summary",
        help="Summary JSON for --solver-only; defaults to the debug log name with .summary.json.",
    )
    parser.add_argument(
        "--palm-solver",
        choices=("adapted", "legacy"),
        default="adapted",
        help="Use the v2 neutral-to-grasp adapter. Historical legacy mode is rejected on this branch.",
    )
    parser.add_argument(
        "--palm-adapter-config",
        default=None,
        help="JSON calibration for the v2 adapter; defaults to the bundled calibration.",
    )
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Modbus serial port, required with --enable-hardware")
    parser.add_argument("--baudrate", type=int, default=115200)
    session_group = parser.add_mutually_exclusive_group()
    session_group.add_argument(
        "--record-session",
        help="Record validated raw hand transforms to a compressed NPZ session.",
    )
    session_group.add_argument(
        "--replay-session",
        help="Replay a previously recorded NPZ session instead of Apple Vision Pro.",
    )
    parser.add_argument(
        "--replay-speed",
        type=float,
        default=1.0,
        help="Replay speed multiplier; timestamps and filters follow playback time.",
    )
    parser.add_argument(
        "--replay-loop",
        action="store_true",
        help="Loop only the teleoperation phase of a replay session.",
    )
    parser.add_argument(
        "--replay-no-wait",
        action="store_true",
        help="Process replay frames deterministically without wall-clock sleeping.",
    )
    parser.add_argument(
        "--debug-log",
        help="Write each solver/control result as JSON Lines; solver-only defaults to results/solver_only/.",
    )
    parser.add_argument(
        "--print-every-frame",
        action="store_true",
        help="In control-preview mode, print every processed frame instead of at 5 Hz.",
    )
    parser.add_argument(
        "--filter-tau",
        type=float,
        default=0.24,
        help=(
            "First-order low-pass filter time constant in seconds for hardware "
            "commands. Use 0 to disable filtering."
        ),
    )
    parser.add_argument(
        "--max-filter-dt",
        type=float,
        default=0.10,
        help="Maximum dt used by filters and slew guards after a frame gap.",
    )
    parser.add_argument(
        "--tracking-timeout",
        type=float,
        default=0.25,
        help="Seconds without a valid frame before tracking is marked lost.",
    )
    palm_guard_group = parser.add_mutually_exclusive_group()
    palm_guard_group.add_argument(
        "--palm-max-motor-step", type=float, nargs=3, metavar=("M1", "M2", "M3"),
        help=("Maximum integer position change from the previous accepted palm output. "
              "Enables position-only jump protection and disables the palm input slew limiter; "
              "values are Motor 1/2/3 position units and do not depend on frame dt."),
    )
    palm_guard_group.add_argument(
        "--palm-no-jump-guard", action="store_true",
        help="Offline control preview without position/speed rejection or palm input slew limiting.",
    )
    parser.add_argument(
        "--palm-branch-policy", choices=("integer_continuous", "calibrated"),
        default="integer_continuous",
        help="Compatibility option; current fixed-root preview supports integer_continuous only.",
    )
    parser.add_argument(
        "--palm-branch-switch-penalty", type=float, default=0.005,
        help="Legacy option; fixed-root control does not switch branches.",
    )
    parser.add_argument(
        "--palm-fixed-branch", choices=("plus_acos", "minus_acos"),
        help="Keep one analytic root; hold when it is unavailable/out of calibrated motor limits. Never select the other root.",
    )
    parser.add_argument(
        "--palm-input-speed",
        type=float,
        default=None,
        help="Retired: teleop now uses position guards only.",
    )
    parser.add_argument(
        "--palm-fallback-delay",
        type=float,
        default=None,
        help="Retired: invalid fixed-root solutions hold the complete motor triplet.",
    )
    parser.add_argument(
        "--palm-fallback-speed",
        type=float,
        default=None,
        help="Retired: motor-space fallback is disabled.",
    )
    parser.add_argument(
        "--palm-fallback-vertical-weight",
        type=float,
        default=None,
        help="Retired: motor-space fallback is disabled.",
    )
    parser.add_argument(
        "--print-filtered",
        action="store_true",
        help="In control-preview mode, also print the filtered command layer.",
    )
    add_voice_arguments(parser)
    add_guided_arguments(parser)
    return parser.parse_args(argv)


def send_to_hardware_placeholder(result: Dict[str, Dict[str, float]]) -> None:
    """Intentionally no-op when hardware output is disabled."""
    _ = result


class HardwareSender:
    """Send prepared nine-channel integer positions with explicit motion opt-in."""

    def __init__(self, port: str, baudrate: int, timeout: float = .15, hardware_config=None,
                 enable_motion=False, control_transport="legacy") -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.hardware_config = hardware_config
        self.enable_motion = enable_motion
        if control_transport not in MODES:
            raise ValueError("invalid control transport")
        self.control_transport = control_transport
        self.atomic_transport = None
        self.hand = None

    def start(self) -> None:
        try:
            from modbus_dev import DexHandControl
        except ImportError as exc:
            raise RuntimeError(
                "DexHandControl could not be imported. Install the Modbus dependencies "
                "and ensure modbus_dev.py is available."
            ) from exc

        self.hand = DexHandControl(port=self.port, baudrate=self.baudrate, timeout=self.timeout,
                                   hardware_config=self.hardware_config, enable_motion=self.enable_motion)
        if not self.hand.start_persistent_connection():
            self.hand.stop_persistent_connection()
            self.hand = None
            raise RuntimeError("failed to start persistent Modbus connection")
        if self.enable_motion:
            try:
                probe = AtomicHandTransport(self.hand, "atomic_ack" if self.control_transport == "legacy"
                                            else self.control_transport, self.timeout)
                probe.verify_firmware()
                if self.control_transport != "legacy":
                    self.atomic_transport = probe
                for finger_id in range(1, 6):
                    if not self.hand.clear_error(finger_id):
                        raise RuntimeError(f"F{finger_id} clear error failed; teleoperation not started")
            except BaseException:
                self.stop()
                raise

    def stop(self) -> None:
        if self.hand is not None:
            self.hand.stop_persistent_connection()
            self.hand = None
            self.atomic_transport = None

    def send(self, packet) -> bool:
        """Forward prepare_packet() output without mapping positions again.

        Caller must have applied configured limits and position guards first.
        None means an incomplete configuration and is never sent. True means
        the driver accepted the write, not that motors reached their targets.
        This method does not commit simulated or actual command history.
        """
        if packet is None:
            return False
        expected = {"finger_ids", "finger_positions", "palm_ids", "palm_positions", "palm_times"}
        if not isinstance(packet, dict) or set(packet) != expected:
            raise ValueError("expected a complete prepared nine-channel packet")
        if (packet["finger_ids"] != [1, 2, 3, 4, 5] or
                packet["palm_ids"] != [1, 2, 3, 4] or
                any(type(x) is not int for key in ("finger_ids", "palm_ids") for x in packet[key])):
            raise ValueError("expected finger IDs 1..5 and servo IDs 1..4 in order")
        for key, count, minimum, maximum in (("finger_positions", 5, 0, 2000),
                                             ("palm_positions", 4, 0, 1000),
                                             ("palm_times", 4, 1, 65535)):
            values = packet[key]
            if (not isinstance(values, (list, tuple)) or len(values) != count or
                    any(type(x) is not int or not minimum <= x <= maximum for x in values)):
                raise ValueError(f"invalid prepared {key}")
        if self.hand is None:
            return False
        if self.control_transport != "legacy":
            return self.atomic_transport.send(packet) if self.atomic_transport is not None else False
        return self.hand.move_hand(**packet, wait_status=False, verify_issued=True)

    def send_legacy(self, result: Dict[str, Dict[str, float]], palm_selection) -> bool:
        """Historical eight-channel audit only; never used by the current runner."""
        if self.hand is None:
            return False
        finger_values = [
            max(float(result["low_dim"][key]), 0.0)
            for key in ("u_thumb", "u_index", "u_middle", "u_ring", "u_little")
        ]
        finger_positions = self.hand.map_finger_positions(finger_values)
        palm_positions = self.hand.validate_palm_motor_positions(
            palm_selection.selected_motor
        )
        return self.hand.move_hand(
            finger_ids=[1, 2, 3, 4, 5],
            finger_positions=[finger_positions[motor_id] for motor_id in (1, 2, 3, 4, 5)],
            palm_ids=[1, 2, 3],
            palm_positions=[palm_positions[motor_id] for motor_id in (1, 2, 3)],
            palm_times=[80, 80, 80],
            wait_status=False,
        )


class CommandLowPassFilter:
    """Time-aware first-order low-pass filter for normalized command sections."""

    def __init__(
        self,
        tau: float,
        nominal_dt: float = 0.05,
        max_dt: float = 0.10,
        initial_value: float = 0.0,
    ) -> None:
        if tau <= 0.0:
            raise ValueError("tau must be positive")
        if nominal_dt <= 0.0 or max_dt <= 0.0:
            raise ValueError("nominal_dt and max_dt must be positive")
        self.tau = float(tau)
        self.nominal_dt = float(nominal_dt)
        self.max_dt = float(max_dt)
        self.initial_value = float(initial_value)
        self.previous: Dict[tuple, float] = {}
        self.previous_timestamp: Optional[float] = None

    def reset(self) -> None:
        self.previous.clear()
        self.previous_timestamp = None

    def apply(
        self,
        result: Dict[str, Dict[str, float]],
        now: float,
    ) -> Dict[str, Dict[str, float]]:
        filtered_result = copy.deepcopy(result)

        dt = min(self.nominal_dt, self.max_dt)
        if self.previous_timestamp is not None:
            dt = min(max(now - self.previous_timestamp, 0.0), self.max_dt)
        alpha = 1.0 - math.exp(-dt / self.tau) if dt > 0.0 else 0.0
        alpha = min(max(alpha, 0.0), 1.0)

        for section_name in ("low_dim", "palm_command"):
            raw_section = result.get(section_name, {})
            filtered_section = filtered_result.get(section_name, {})
            for key, value in raw_section.items():
                if not isinstance(value, Real) or isinstance(value, bool):
                    continue

                state_key = (section_name, key)
                current = float(value)
                previous = self.previous.get(state_key, self.initial_value)
                filtered = previous + alpha * (current - previous)
                filtered_section[key] = filtered
                self.previous[state_key] = filtered

        self.previous_timestamp = now
        if "palm_command" in filtered_result:
            filtered_result["palm"] = copy.deepcopy(filtered_result["palm_command"])
            filtered_result["palm_fold"] = copy.deepcopy(
                filtered_result["palm_command"]
            )
        return filtered_result


class PalmDebugLogger:
    """Write solver/control previews and optional raw mapping as JSON Lines."""

    def __init__(self, path: str, runtime_config=None) -> None:
        self.path = Path(path).expanduser()
        self.runtime_config = copy.deepcopy(runtime_config)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open("w", encoding="utf-8", buffering=1)
        self.first_timestamp: Optional[float] = None
        self.frame_index = 0

    def write(
        self, timestamp: float, preview,
        raw_mapping: Optional[Dict[str, Dict[str, float]]] = None,
    ) -> None:
        solver_preview, fallback = preview
        requested, applied, candidates, selection = solver_preview
        if self.first_timestamp is None:
            self.first_timestamp = float(timestamp)
        record = {
            "frame_index": self.frame_index,
            "timestamp": float(timestamp) - self.first_timestamp,
            "solver": {
                "requested": requested,
                "applied": applied,
                "candidates": [[float(value) for value in row] for row in candidates],
                "candidate_count": len(candidates),
                "selected_motor": [float(value) for value in selection.selected_motor],
                "status": selection.status,
                "held_previous": bool(selection.held_previous),
                "normalized_jump": selection.normalized_jump,
                "candidate_motor_position_delta": getattr(selection, "candidate_motor_position_delta", None),
                "max_motor_step": getattr(selection, "max_motor_step", None),
                "jump_rejection_reason": getattr(selection, "jump_rejection_reason", None),
                "position_valid_candidate_count": getattr(selection, "position_valid_candidate_count", None),
                "selected_candidate_index": getattr(selection, "selected_candidate_index", None),
                "branch_selection": getattr(selection, "branch_selection", None),
            },
            "control": {
                "mode": fallback.mode,
                "status": fallback.status,
                "signed_closure": fallback.signed_closure,
                "requested_closure": fallback.requested_closure,
                "applied_closure": fallback.applied_closure,
                "selected_motor": [float(value) for value in fallback.selected_motor],
                "no_solution_duration": fallback.no_solution_duration,
                "entry_distance": fallback.entry_distance,
            },
        }
        diagnostics = getattr(selection, "solver_diagnostics", None)
        if diagnostics is not None:
            record["solver"]["adapter"] = diagnostics
        if raw_mapping is not None:
            record["raw_mapping"] = raw_mapping
        self.file.write(json.dumps(record, ensure_ascii=False, allow_nan=False) + "\n")
        self.frame_index += 1

    def write_actuators(self, timestamp, raw_mapping, solver_result, proposal, config,
                        execution=None, feedback=None):
        if self.first_timestamp is None:
            self.first_timestamp = float(timestamp)
        record = {"format_version": 2, "frame_index": self.frame_index,
                  "timestamp": float(timestamp)-self.first_timestamp,
                  "raw_mapping": raw_mapping, "solver": solver_result,
                  "control": proposal, "packet_preview": prepare_packet(proposal)}
        record["execution"] = execution
        record["feedback"] = feedback
        if self.frame_index == 0:
            record["hardware_config"] = config.to_dict()
            record["runtime_config"] = self.runtime_config
        self.file.write(json.dumps(record, ensure_ascii=False, allow_nan=False)+"\n")
        self.frame_index += 1

    def close(self) -> None:
        if not self.file.closed:
            self.file.close()


def set_stream_phase(stream, phase: str) -> None:
    setter = getattr(stream, "set_phase", None)
    if callable(setter):
        setter(phase)


def collect_hand_samples(
    stream,
    duration: float,
    rate_hz: float,
    *,
    recorder: Optional[HandSessionRecorder] = None,
    phase: str = "neutral",
) -> List[np.ndarray]:
    set_stream_phase(stream, phase)
    period = 1.0 / rate_hz
    playback_period = period / float(getattr(stream, "speed", 1.0))
    deadline = time.monotonic() + duration
    samples: List[np.ndarray] = []
    is_replay = bool(getattr(stream, "is_replay", False))
    no_wait = bool(getattr(stream, "no_wait", False))

    while (not is_replay and time.monotonic() < deadline) or (
        is_replay and not stream.phase_finished
    ):
        loop_start = time.monotonic()
        frame = stream.get_latest_frame()
        if frame is not None:
            samples.append(frame.points)
            if recorder is not None:
                recorder.record(frame, phase)

        sleep_time = playback_period - (time.monotonic() - loop_start)
        if sleep_time > 0.0 and not no_wait:
            time.sleep(sleep_time)

    return samples


def collect_open_hand_samples(
    stream: VisionProHandStream,
    duration: float,
    rate_hz: float,
) -> List[np.ndarray]:
    """Compatibility alias for callers using the previous function name."""

    return collect_hand_samples(stream, duration, rate_hz)


def print_mapping_line(
    result: Dict[str, Dict[str, float]],
    label: str,
    include_features: bool = True,
) -> None:
    low_dim = result["low_dim"]
    opposition = result["opposition"]
    opposition_signed = result["opposition_signed"]
    grasp_intent = result["grasp_intent"]
    palm_command = result["palm_command"]
    fingers = (
        f"T={low_dim['u_thumb']:.2f} "
        f"TR={low_dim['u_thumb_rotation']:.2f} "
        f"I={low_dim['u_index']:.2f} "
        f"M={low_dim['u_middle']:.2f} "
        f"R={low_dim['u_ring']:.2f} "
        f"L={low_dim['u_little']:.2f}"
    )
    opposition_text = (
        f"I={opposition_signed['p_I']:.2f}/{opposition['p_I']:.2f} "
        f"M={opposition_signed['p_M']:.2f}/{opposition['p_M']:.2f} "
        f"R={opposition_signed['p_R']:.2f}/{opposition['p_R']:.2f} "
        f"L={opposition_signed['p_L']:.2f}/{opposition['p_L']:.2f}"
    )
    grasp_text = f"power={grasp_intent['power_grasp']:.2f} crossOpp={grasp_intent['opposition_cross']:.2f} "
    if "thumb_participation" in grasp_intent:
        grasp_text += f"thumbPart={grasp_intent['thumb_participation']:.2f}"
    else:
        grasp_text += (f"tripodFlex={grasp_intent['tripod_flexion']:.2f} "
                       f"tripodNear={grasp_intent['tripod_proximity']:.2f} "
                       f"tripod={grasp_intent['tripod_precision']:.2f}")
    palm_text = (
        f"vertical={palm_command['vertical']:.2f} "
        f"lateral={palm_command['lateral']:.2f} "
        f"thumbMeasured={palm_command['thumb_rotation_measured']:.2f} "
        f"thumbComp={palm_command['thumb_rotation_compensation']:.2f} "
        f"thumbCommand={palm_command['thumb_rotation_command']:.2f}"
    )
    if include_features:
        angles = result["intent"]
        thumb_text = (
            f"inPlane={math.degrees(angles['thumb_rotation_raw']):.2f}deg "
            f"abduction={math.degrees(angles['thumb_abduction_raw']):.2f}deg"
        )
        print(
            f"{label} features: thumb angles: {thumb_text} | "
            f"opposition signed/intent: {opposition_text} | "
            f"grasp: {grasp_text}"
        )
    print(f"{label} commands: signedBending: {fingers} | palmFold: {palm_text}")


def extract_palm_normalized_inputs(
    result: Dict[str, Dict[str, float]],
) -> Dict[str, float]:
    """Extract the three named palm inputs (natural-to-grasp defaults to 0..1)."""
    palm_command = result["palm_command"]
    return {
        "palm_flexion": float(palm_command["vertical"]),
        "palm_cross": float(palm_command["lateral"]),
        "thumb_inward": float(palm_command["thumb_rotation_command"]),
    }


PALM_SOLVER_INPUT_NAMES = (
    "palm_flexion",
    "thumb_inward",
    "palm_cross",
)


def palm_solver_input_values(inputs: Dict[str, float]) -> Tuple[float, float, float]:
    """Return named palm inputs in the positional order required by the solver."""
    return tuple(float(inputs[name]) for name in PALM_SOLVER_INPUT_NAMES)


def named_palm_inputs(values: Sequence[float]) -> Dict[str, float]:
    """Restore solver-ordered values to the stable semantic log field order."""
    if len(values) != len(PALM_SOLVER_INPUT_NAMES):
        raise ValueError("palm solver input must contain exactly three values")
    solver_inputs = dict(zip(PALM_SOLVER_INPUT_NAMES, values))
    return {
        "palm_flexion": float(solver_inputs["palm_flexion"]),
        "palm_cross": float(solver_inputs["palm_cross"]),
        "thumb_inward": float(solver_inputs["thumb_inward"]),
    }


def _solve_palm_candidates(solver, values, previous_motor=None):
    """Bridge the explicit teleop API while retaining legacy test/preview callers."""

    teleop_solver = getattr(solver, "solve_motor_from_teleop", None)
    if callable(teleop_solver):
        inputs = named_palm_inputs(values)
        diagnostics = teleop_solver(
            vertical=inputs["palm_flexion"],
            lateral=inputs["palm_cross"],
            thumb_rotation_command=inputs["thumb_inward"],
            previous_motor=previous_motor,
        )
        return diagnostics["candidates"], diagnostics
    return solver.solve_motor_from_normalized(*values), None


def solve_palm_motor_preview(
    result: Dict[str, Dict[str, float]],
    solver,
):
    """Solve palm motor candidates from filtered named palm commands."""

    normalized_inputs = extract_palm_normalized_inputs(result)
    values = palm_solver_input_values(normalized_inputs)
    motor_solutions, _ = _solve_palm_candidates(solver, values)
    return normalized_inputs, motor_solutions


def select_palm_motor_preview(
    result: Dict[str, Dict[str, float]],
    solver,
    selector: PalmSolutionSelector,
    input_limiter: Optional[PalmInputSlewLimiter] = None,
    timestamp: Optional[float] = None,
):
    """Solve all branches and select the safest continuous preview target."""

    requested_inputs = extract_palm_normalized_inputs(result)
    requested_values = palm_solver_input_values(requested_inputs)
    applied_values = (
        input_limiter.apply(requested_values, timestamp=timestamp)
        if input_limiter is not None
        else requested_values
    )
    applied_inputs = named_palm_inputs(applied_values)
    motor_solutions, diagnostics = _solve_palm_candidates(
        solver, applied_values, previous_motor=selector.previous_motor
    )
    selection = selector.select(
        applied_values,
        motor_solutions,
        timestamp=timestamp,
        branch_ids=diagnostics.get("candidate_branch_ids") if diagnostics is not None else None,
    )
    selection.solver_diagnostics = diagnostics
    if selection.held_previous and input_limiter is not None:
        input_limiter.hold(selector.previous_valid_input or (0.0, 0.0, 0.0))
    return requested_inputs, applied_inputs, motor_solutions, selection


def select_palm_control_preview(
    result: Dict[str, Dict[str, float]],
    solver,
    selector: PalmSolutionSelector,
    fallback: PalmFallbackController,
    input_limiter: Optional[PalmInputSlewLimiter] = None,
    timestamp: Optional[float] = None,
):
    """Run the normal solver preview and the print-only degraded controller."""

    solver_preview = select_palm_motor_preview(
        result,
        solver,
        selector,
        input_limiter=input_limiter,
        timestamp=timestamp,
    )
    requested_inputs, _, _, selection = solver_preview
    fallback_result = fallback.update(
        requested_inputs["palm_flexion"],
        requested_inputs["palm_cross"],
        selection,
        timestamp=timestamp,
    )
    return solver_preview, fallback_result


def print_palm_motor_preview(
    preview,
) -> None:
    requested_inputs, applied_inputs, motor_solutions, selection = preview
    requested_text = " ".join(
        f"{name}={value:.3f}" for name, value in requested_inputs.items()
    )
    applied_text = " ".join(
        f"{name}={value:.3f}" for name, value in applied_inputs.items()
    )
    candidate_text = " | ".join(
        f"candidate_{index}=[M1={motors[0]:.2f}, M2={motors[1]:.2f}, "
        f"M3={motors[2]:.2f}]"
        for index, motors in enumerate(motor_solutions, start=1)
    )
    selected = selection.selected_motor
    selected_text = (
        f"selected=[M1={selected[0]:.2f}, M2={selected[1]:.2f}, "
        f"M3={selected[2]:.2f}] status={selection.status}"
    )
    if selection.normalized_jump is not None:
        selected_text += f" jump={selection.normalized_jump:.4f}"
    if candidate_text:
        print(
            f"palm solver preview: requested=({requested_text}) "
            f"applied=({applied_text}) -> {candidate_text} | {selected_text}"
        )
    else:
        print(
            f"palm solver preview: requested=({requested_text}) "
            f"applied=({applied_text}) -> {selected_text}"
        )
    diagnostics = getattr(selection, "solver_diagnostics", None)
    if diagnostics is not None:
        workspace_text = " ".join(
            f"{name}={value:.4f}"
            for name, value in diagnostics["workspace_input"].items()
        )
        print(
            "palm adapter preview: "
            f"mode={diagnostics['mapping_mode']} workspace=({workspace_text}) "
            f"angleOrder={diagnostics['angle_order']} "
            f"requestedAngles={diagnostics['requested_angles']} "
            f"usedAngles={diagnostics['used_angles']} "
            f"projected={diagnostics['projected']} "
            f"status={diagnostics['status']} error={diagnostics['error']}"
        )


def print_palm_control_preview(preview) -> None:
    solver_preview, fallback = preview
    print_palm_motor_preview(solver_preview)
    selected = fallback.selected_motor
    print(
        "palm control preview: "
        f"mode={fallback.mode} status={fallback.status} "
        f"signedClosure={fallback.signed_closure:.3f} "
        f"closure={fallback.requested_closure:.3f}/"
        f"{fallback.applied_closure:.3f} "
        f"noSolution={fallback.no_solution_duration:.3f}s "
        f"entryDistance={fallback.entry_distance:.4f} "
        f"output=[M1={selected[0]:.2f}, M2={selected[1]:.2f}, "
        f"M3={selected[2]:.2f}]"
    )


def load_intent_fusion(args: argparse.Namespace) -> Optional[ThumbParticipationFusion]:
    axis_options = (
        ("vertical", args.vertical_intent_weights, args.vertical_intent_gain),
        ("lateral", args.lateral_intent_weights, args.lateral_intent_gain),
    )
    for axis, _, gain in axis_options:
        if not math.isfinite(gain) or gain <= 0:
            raise ValueError(f"--{axis}-intent-gain must be finite and positive")
    if args.intent_fusion == "legacy":
        if any(weights is not None or gain != 1.0 for _, weights, gain in axis_options):
            raise ValueError("intent weight and gain overrides require --intent-fusion thumb_participation")
        return None

    fusion = ThumbParticipationFusion.load(args.intent_fusion_config)
    overrides = {}
    for axis, weights, gain in axis_options:
        if weights is None and gain == 1.0:
            continue
        if weights is not None and (
            any(not math.isfinite(weight) or weight < 0 for weight in weights) or max(weights) == 0
        ):
            raise ValueError(f"--{axis}-intent-weights needs three finite nonnegative values, at least one positive")
        for index, source in enumerate(("power", "opposition", "thumb")):
            field = f"{axis}_{source}_gain"
            coefficient = getattr(fusion, field) if weights is None else weights[index] / 100.0
            overrides[field] = gain * coefficient
    return replace(fusion, **overrides) if overrides else fusion


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)

    def print_progress(*values) -> None:
        if not args.solver_only:
            print(*values)

    if args.solver_summary and not args.solver_only:
        print("ERROR: --solver-summary requires --solver-only")
        return 2
    if not math.isfinite(args.rate) or args.rate <= 0.0:
        print("ERROR: --rate must be greater than 0")
        return 2
    if not math.isfinite(args.solver_thumb_gain) or args.solver_thumb_gain < 0.0:
        print("ERROR: --solver-thumb-gain must be finite and nonnegative")
        return 2
    if not math.isfinite(args.finger_bend_gain) or args.finger_bend_gain < 0.0:
        print("ERROR: --finger-bend-gain must be finite and nonnegative")
        return 2
    if not math.isfinite(args.m4_gain) or args.m4_gain < 0.0:
        print("ERROR: --m4-gain must be finite and nonnegative")
        return 2
    if any(not math.isfinite(x) or x <= 0 for x in (args.feedback_rate,args.serial_timeout)):
        print("ERROR: --feedback-rate and --serial-timeout must be positive and finite")
        return 2
    if args.calibrate_seconds <= 0.0:
        print("ERROR: --calibrate-seconds must be greater than 0")
        return 2
    if args.range_calibrate_seconds <= 0.0:
        print("ERROR: --range-calibrate-seconds must be greater than 0")
        return 2
    if args.filter_tau < 0.0:
        print("ERROR: --filter-tau must be greater than or equal to 0")
        return 2
    if args.max_filter_dt <= 0.0:
        print("ERROR: --max-filter-dt must be greater than 0")
        return 2
    if args.tracking_timeout <= 0.0:
        print("ERROR: --tracking-timeout must be greater than 0")
        return 2
    if any(value is not None for value in (args.palm_input_speed, args.palm_fallback_delay,
                                           args.palm_fallback_speed, args.palm_fallback_vertical_weight)):
        print("ERROR: speed/fallback options are retired; use per-actuator max_position_step in --hardware-config")
        return 2
    if args.palm_max_motor_step is not None and any(
        not math.isfinite(value) or value <= 0 for value in args.palm_max_motor_step
    ):
        print("ERROR: --palm-max-motor-step requires three finite positive values")
        return 2
    if not math.isfinite(args.palm_branch_switch_penalty) or args.palm_branch_switch_penalty < 0:
        print("ERROR: --palm-branch-switch-penalty must be finite and nonnegative")
        return 2
    if args.palm_branch_policy != "integer_continuous" or args.palm_branch_switch_penalty != 0.005:
        print("ERROR: branch-switch scoring is retired; configure fixed_branch in --hardware-config")
        return 2
    if args.palm_no_jump_guard:
        print("ERROR: control preview requires position protection; fill max_position_step in --hardware-config")
        return 2
    if args.palm_fixed_branch is not None and (args.solver_only or args.palm_solver == "legacy"):
        print("ERROR: --palm-fixed-branch requires adapted control preview; omit --solver-only and --palm-solver legacy")
        return 2
    if not math.isfinite(args.replay_speed) or args.replay_speed <= 0.0:
        print("ERROR: --replay-speed must be greater than 0")
        return 2
    if (args.replay_loop or args.replay_no_wait) and not args.replay_session:
        print("ERROR: replay options require --replay-session")
        return 2
    if args.palm_solver == "legacy" and args.palm_adapter_config:
        print("ERROR: --palm-adapter-config requires --palm-solver adapted")
        return 2
    if args.palm_solver != "adapted":
        print("ERROR: this branch requires the adapted neutral_to_grasp solver")
        return 2
    if args.enable_hardware and not args.port:
        print("ERROR: --port is required with --enable-hardware")
        return 2
    if args.record_feedback and not args.enable_hardware:
        print("ERROR: --record-feedback requires live --enable-hardware")
        return 2
    if args.enable_hardware and not ((args.no_feedback or args.record_feedback) and args.confirm_initial_position):
        print(
            "ERROR: select --no-feedback or --record-feedback and confirm --confirm-initial-position for hardware output"
        )
        return 2
    if args.enable_hardware and (args.solver_only or args.replay_session or
                                 not (args.mapping_calibration or args.calibration_session)):
        print("ERROR: live hardware control requires live input and an explicit saved human calibration")
        return 2

    try:
        intent_fusion = load_intent_fusion(args)
    except (OSError, ValueError) as exc:
        print(f"ERROR: invalid intent fusion weights: {exc}")
        return 2

    if intent_fusion is not None:
        print_progress(
            "Effective palm intent weights (grasp, opposition, thumb participation): "
            f"vertical=({intent_fusion.vertical_power_gain:.6g}, "
            f"{intent_fusion.vertical_opposition_gain:.6g}, {intent_fusion.vertical_thumb_gain:.6g}); "
            f"lateral=({intent_fusion.lateral_power_gain:.6g}, "
            f"{intent_fusion.lateral_opposition_gain:.6g}, {intent_fusion.lateral_thumb_gain:.6g})"
        )

    try:
        if args.mapping_calibration:
            fixed_calibration = MappingCalibration.load_json(args.mapping_calibration)
        elif args.calibration_session:
            fixed_calibration = calibration_from_session(args.calibration_session)
        elif args.use_default_calibration:
            fixed_calibration = MappingCalibration()
        else:
            fixed_calibration = None
        if intent_fusion is not None and fixed_calibration is not None and not fixed_calibration.has_thumb_abduction_calibration:
            raise ValueError("thumb participation requires saved M4 calibration; use a complete Mapping or --intent-fusion legacy")
        calibration_voice = None
        calibration_report = None
        if fixed_calibration is None and not args.replay_session and args.calibration_flow == "staged":
            validate_timing(args.rate, args.calibration_hold_seconds,
                            args.calibration_move_seconds, args.calibrate_seconds)
            calibration_voice = CalibrationVoice(args.calibration_voice_dir,
                                                 enabled=not args.no_calibration_voice)
    except (RuntimeError, OSError, ValueError) as exc:
        print(f"ERROR: invalid human mapping calibration: {exc}")
        return 2

    try:
        hardware_config = HardwareConfig.load(args.hardware_config)
        overrides = hardware_config.to_dict()
        if args.palm_fixed_branch is not None:
            overrides["fixed_branch"] = args.palm_fixed_branch
        if args.palm_max_motor_step is not None:
            if any(not float(x).is_integer() for x in args.palm_max_motor_step):
                raise ValueError("position thresholds must be integer motor units")
            for name, cap in zip(PALM, args.palm_max_motor_step):
                overrides["actuators"][name]["max_position_step"] = int(cap)
        hardware_config = HardwareConfig(overrides)
        if args.enable_hardware:
            missing = hardware_config.missing()
            if missing:
                raise ValueError("hardware configuration incomplete: " + ", ".join(missing))
            if (fixed_calibration.thumb_abduction_neutral_deg is None or
                    fixed_calibration.thumb_abduction_endpoint_deg is None):
                raise ValueError("live hardware control requires saved M4 human calibration")
            if not args.debug_log:
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                args.debug_log = str(Path(__file__).resolve().parents[2] / "results" /
                                     ("hardware_with_feedback" if args.record_feedback else "hardware_send_only") / f"live_{timestamp}.jsonl")
        palm_solver = (
            PalmSolverAdapter(PalmAdapterCalibration.from_file(
                args.palm_adapter_config or str(DEFAULT_CALIBRATION_PATH)
            ), motor_limits=hardware_config.palm_diagnostic_limits())
            if args.palm_solver == "adapted" else MH6PalmSolver()
        )
        if palm_solver.calibration.input_domain != "neutral_to_grasp":
            raise ValueError("this branch requires input_domain=neutral_to_grasp; use the parent branch for signed profiles")
        if palm_solver.calibration.mapping_mode != "workspace_conditional":
            raise ValueError("this branch retains the original workspace_conditional solver map")
        if palm_solver.calibration.workspace_profile != "closing_only":
            raise ValueError("this branch requires the closing_only workspace profile")
        if hardware_config.fixed_branch != "plus_acos":
            raise ValueError("closing_only workspace requires the continuous plus_acos assembly")
        if args.solver_only:
            validate_solver_test_config(palm_solver)
            if not args.debug_log:
                if args.solver_summary:
                    args.debug_log = str(Path(args.solver_summary).with_suffix(".jsonl"))
                else:
                    source_name = Path(args.replay_session).stem if args.replay_session else "live"
                    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                    args.debug_log = str(
                        Path(__file__).resolve().parents[2] / "results" / "solver_only"
                        / f"{source_name}_{timestamp}.jsonl"
                    )
        solver_test_recorder = (
            PalmSolverTestRecorder(args.debug_log, args.solver_summary)
            if args.solver_only else None
        )
    except (OSError, ValueError, TypeError) as exc:
        print(f"ERROR: invalid palm adapter calibration: {exc}")
        return 2

    stream = (
        ReplayHandStream(
            args.replay_session,
            speed=args.replay_speed,
            loop=args.replay_loop,
            no_wait=args.replay_no_wait,
            hand=args.hand,
        )
        if args.replay_session
        else VisionProHandStream(
            avp_ip=args.avp_ip,
            hand=args.hand,
            origin=args.origin,
        )
    )
    recorder = (
        HandSessionRecorder(
            args.record_session,
            metadata={
                "hand": args.hand,
                "origin": args.origin,
                "rate": args.rate,
                "calibrate_seconds": args.calibrate_seconds,
                "range_calibrate_seconds": args.range_calibrate_seconds,
            },
        )
        if args.record_session
        else None
    )
    debug_logger = (
        PalmDebugLogger(args.debug_log, runtime_config={
            "control_transport": args.control_transport, "target_rate_hz": args.rate,
            "finger_guard_policy": "v204_position_force_hold" if args.enable_hardware else None,
            "record_feedback": args.record_feedback,
            "feedback_rate_hz": args.feedback_rate if args.record_feedback else None,
            "filter_tau_seconds": args.filter_tau, "serial_timeout_seconds": args.serial_timeout,
            "intent_fusion": args.intent_fusion,
            "intent_fusion_parameters": intent_fusion.to_dict() if intent_fusion is not None else None,
            "vertical_intent_gain": args.vertical_intent_gain,
            "lateral_intent_gain": args.lateral_intent_gain,
            "solver_thumb_gain": args.solver_thumb_gain,
            "finger_bend_gain": args.finger_bend_gain,
            "m4_gain": args.m4_gain,
            "lock_palm": args.lock_palm,
        }) if args.debug_log and not args.solver_only else None
    )
    mapper = MH6HandMapper(fixed_calibration,intent_fusion=intent_fusion)
    period = 1.0 / args.rate
    playback_period = period / float(getattr(stream, "speed", 1.0))
    actuator_preview = (None if args.solver_only else
                        NineChannelPreview(hardware_config, finger_bend_gain=args.finger_bend_gain,
                                           m4_gain=args.m4_gain, lock_palm=args.lock_palm))
    next_print = 0.0
    command_filter = (
        CommandLowPassFilter(
            args.filter_tau,
            nominal_dt=period,
            max_dt=args.max_filter_dt,
            initial_value=0.0,
        )
        if args.filter_tau > 0.0 and (not args.solver_only or args.solver_input == "filtered")
        else None
    )
    hardware_sender = (
        HardwareSender(port=args.port, baudrate=args.baudrate, timeout=args.serial_timeout,
                       hardware_config=hardware_config, enable_motion=True,
                       control_transport=args.control_transport)
        if args.enable_hardware
        else None
    )
    actuator_io = None if args.solver_only else ActuatorIO(
        actuator_preview, sender=hardware_sender, feedback_rate=args.feedback_rate,
        feedback_enabled=args.record_feedback)

    termination = "error"
    try:
        stream.start()

        if isinstance(palm_solver, PalmSolverAdapter):
            calibration = palm_solver.calibration
            print_progress(
                "Palm solver: v2 adapter "
                f"mode={calibration.mapping_mode} "
                f"workspaceNeutral={calibration.neutral} "
                f"projection={calibration.project_invalid}"
            )
        else:
            print_progress("Palm solver: legacy signed mapping")

        if not args.solver_only:
            mode = "LOCKED"
            if args.enable_hardware:
                mode = "SEND_WITH_FEEDBACK" if args.record_feedback else "SEND_ONLY"
            print_progress(f"Actuator control: fixed_branch={hardware_config.fixed_branch}; jump_guard=position; hardware={mode}")
            if args.lock_palm:
                print_progress("Fingers and M4 active, locked targets (M1, M2, M3):",
                               [hardware_config.actuators[name]["initial_position"] for name in PALM])
            print_progress("Position thresholds:", {k: v["max_position_step"] for k, v in hardware_config.actuators.items()})
            if hardware_config.missing():
                print_progress("Configuration required (no invented startup positions/limits):", ", ".join(hardware_config.missing()))

        if fixed_calibration is None and args.replay_session and stream.metadata.get("calibration_protocol") in STAGED_PROTOCOLS:
            fixed_calibration = calibration_from_staged_stream(stream)
            mapper.calibration = fixed_calibration
            calibration_report = stream.metadata.get("calibration_report")
        if fixed_calibration is None and calibration_voice is not None:
            mapper.calibration, calibration_report = run_guided_calibration(
                stream, calibration_voice, recorder=recorder, rate=args.rate,
                neutral_seconds=args.calibrate_seconds,
                move_seconds=args.calibration_move_seconds,
                hold_seconds=args.calibration_hold_seconds,
            )
        elif fixed_calibration is None:
            if args.replay_session and not {"neutral", "range"}.issubset(set(stream.phases)):
                raise RuntimeError(
                    "teleop replay has no complete calibration phases; provide "
                    "--use-default-calibration, --mapping-calibration JSON, "
                    "or --calibration-session NPZ"
                )
            if not args.solver_only or not bool(getattr(stream, "is_replay", False)):
                print("Keep the right hand in a relaxed natural pose for neutral calibration...")
            neutral_samples = collect_hand_samples(
                stream,
                args.calibrate_seconds,
                args.rate,
                recorder=recorder,
                phase="neutral",
            )
            if not neutral_samples:
                print("ERROR: no valid samples collected during neutral calibration")
                return 1

            mapper.calibrate_neutral(neutral_samples)
            print_progress(f"Collected {len(neutral_samples)} neutral-pose samples")

            if not args.solver_only or not bool(getattr(stream, "is_replay", False)):
                print(
                    "Perform TWO quick cycles now: relax naturally, then close/grasp "
                    "the hand through its comfortable full range..."
                )
            range_samples = collect_hand_samples(
                stream,
                args.range_calibrate_seconds,
                args.rate,
                recorder=recorder,
                phase="range",
            )
            if not range_samples:
                print("ERROR: no valid samples collected during motion-range calibration")
                return 1
            mapper.calibrate_motion_range(range_samples)
            print_progress(f"Collected {len(range_samples)} motion-range samples")
        else:
            source = args.mapping_calibration or args.calibration_session or args.replay_session or "built-in development defaults"
            print_progress(f"Using fixed human mapping calibration: {source}")
        if intent_fusion is not None and not mapper.calibration.has_thumb_abduction_calibration:
            raise ValueError("thumb participation requires M4 calibration; use the staged flow or --intent-fusion legacy")
        if args.save_mapping_calibration:
            mapper.calibration.save_json(args.save_mapping_calibration)
            if calibration_report is not None:
                save_report(args.save_mapping_calibration, calibration_report)
            print_progress(f"Saved human mapping calibration: {args.save_mapping_calibration}")
        if calibration_voice is not None:
            if recorder is not None:
                recorder.save(finalize=False)
            calibration_voice.play("complete")
        print_progress("curl outward:", mapper.calibration.curl_outward)
        print_progress("curl neutral:", mapper.calibration.curl_open)
        print_progress("curl inward:", mapper.calibration.curl_closed)
        print_progress("distance outward:", mapper.calibration.opposition_outward_dist)
        print_progress("distance neutral:", mapper.calibration.opposition_open_dist)
        print_progress("distance inward:", mapper.calibration.opposition_closed_dist)
        print_progress(
            "thumb rotation outward/neutral/inward:",
            mapper.calibration.thumb_rotation_outward,
            mapper.calibration.thumb_rotation_open,
            mapper.calibration.thumb_rotation_closed,
        )
        print_progress("M4 human neutral/endpoint (deg):", mapper.calibration.thumb_abduction_neutral_deg,
                       mapper.calibration.thumb_abduction_endpoint_deg)

        if solver_test_recorder is not None:
            solver_test_recorder.start({
                "input_source": args.solver_input,
                "filter_tau": args.filter_tau if command_filter is not None else 0.0,
                "max_filter_dt": args.max_filter_dt,
                "rate": args.rate,
                "origin": args.origin,
                "hand": args.hand,
                "replay_session": args.replay_session,
                "record_session": args.record_session,
                "replay_speed": args.replay_speed,
                "palm_solver": args.palm_solver,
                "palm_adapter_calibration": (
                    asdict(palm_solver.calibration)
                    if isinstance(palm_solver, PalmSolverAdapter) else None
                ),
                "human_mapping_calibration": mapper.calibration.to_dict(),
                "intent_fusion": args.intent_fusion,
                "intent_fusion_parameters": intent_fusion.to_dict() if intent_fusion is not None else None,
                "vertical_intent_gain": args.vertical_intent_gain,
                "lateral_intent_gain": args.lateral_intent_gain,
                "solver_thumb_gain": args.solver_thumb_gain,
                "palm_motion_range": mapper.palm_motion_range,
                "hardware_config": hardware_config.to_dict(),
                "motor_limits": palm_solver.motor_limits,
                "physical_limits_complete": not any(
                    hardware_config.actuators[name][key] is None for name in PALM for key in ("min", "max")),
            })

        if hardware_sender is not None:
            print("Using operator-confirmed initial positions. No startup move.")
            if args.record_feedback:
                print(f"Feedback logging: {args.feedback_rate:g} queries/s shared by F1–F5 and M1–M4, after sending.")
            print("Startup clears five finger errors. Ctrl+C closes the connection; it does not stop an in-progress move.")
            print("Control transport:", args.control_transport,
                  "(one-way: host write only, no device confirmation)" if args.control_transport == "atomic_oneway" else "")
            print("Command log:", args.debug_log)
            hardware_sender.start()

        if args.solver_only and not bool(getattr(stream, "is_replay", False)):
            print("Recording solver test; perform the hand motion, then press Ctrl-C to save and stop.")
        else:
            print_progress("Entering mapping loop. Press Ctrl-C to stop.")
        print_progress("NOTE: palm commands use 0=natural to 1=inward; outward motion holds at zero.")
        print_progress(f"Solver oblique thumb gain: {args.solver_thumb_gain:g}")
        print_progress(f"Finger bend gain: {args.finger_bend_gain:g}")
        print_progress(f"M4 abduction gain: {args.m4_gain:g}")
        if args.record_session:
            print_progress(f"Recording raw hand session to: {args.record_session}")
        if args.replay_session:
            print_progress(f"Replaying hand session from: {args.replay_session}")
        set_stream_phase(stream, "teleop")
        last_valid_frame_time: Optional[float] = None
        tracking_lost = False

        while True:
            loop_start = time.monotonic()
            frame = stream.get_latest_frame()
            if frame is not None:
                if tracking_lost:
                    print_progress("Tracking recovered; processing latest commands.")
                    tracking_lost = False
                last_valid_frame_time = loop_start
                if recorder is not None:
                    recorder.record(frame, "teleop")
                raw_result = mapper.step(frame.points)
                output_result = (
                    command_filter.apply(raw_result, frame.timestamp)
                    if command_filter is not None
                    else raw_result
                )
                palm = output_result["palm_command"]
                solver_thumb = min(1.0, max(0.0, args.solver_thumb_gain * palm["thumb_rotation_command"]))
                if solver_test_recorder is not None:
                    solver_input = {**output_result, "palm_command": {**palm, "thumb_rotation_command": solver_thumb}}
                    solver_observation = evaluate_palm_solver(solver_input, palm_solver)
                    solver_test_recorder.write(frame.timestamp, raw_result, solver_observation)
                else:
                    solver_result = palm_solver.solve_motor_from_teleop(
                        vertical=palm["vertical"], lateral=palm["lateral"],
                        thumb_rotation_command=solver_thumb)
                    proposal, execution, feedback = actuator_io.cycle(output_result, solver_result)
                    if debug_logger is not None:
                        debug_logger.write_actuators(frame.timestamp, raw_result, solver_result,
                                                     proposal, hardware_config,execution,feedback)
                    if hardware_sender is not None and execution["latched_fault"] is not None:
                        raise RuntimeError(f"hardware control stopped: {execution['latched_fault']}")
                if not args.solver_only and (args.print_every_frame or loop_start >= next_print):
                    print_mapping_line(raw_result, "raw", include_features=True)
                    if command_filter is not None and args.print_filtered:
                        print_mapping_line(
                            output_result,
                            "filtered",
                            include_features=False,
                        )
                    print("Actuator command:" if args.enable_hardware else "Actuator preview (not sent):", proposal["positions"],
                          "palm:", proposal["palm"]["reason"] or "ACCEPTED",
                          "M4:", proposal["channels"]["M4"]["status"])
                    next_print = loop_start + 0.2
                if hardware_sender is None:
                    send_to_hardware_placeholder(output_result)
            elif (
                bool(getattr(stream, "is_replay", False))
                and stream.phase_finished
                and not args.replay_loop
            ):
                print_progress("Replay teleoperation phase completed.")
                termination = "completed"
                break
            elif (
                last_valid_frame_time is not None
                and not tracking_lost
                and loop_start - last_valid_frame_time >= args.tracking_timeout
                and not bool(getattr(stream, "is_replay", False))
            ):
                tracking_lost = True
                print_progress("Tracking lost; holding the last valid command.")

            sleep_time = playback_period - (time.monotonic() - loop_start)
            if sleep_time > 0.0 and not bool(getattr(stream, "no_wait", False)):
                time.sleep(sleep_time)
    except KeyboardInterrupt:
        termination = "interrupted"
        print_progress("KeyboardInterrupt: stopping MH6 teleop mapping runner")
    except (RuntimeError, OSError, ValueError) as exc:
        print(f"ERROR: {exc}")
        return 2
    finally:
        try:
            if debug_logger is not None:
                debug_logger.close()
            if solver_test_recorder is not None:
                solver_test_recorder.close(termination)
        finally:
            try:
                if recorder is not None:
                    saved_path = recorder.save()
                    if saved_path is not None:
                        print_progress(f"Saved hand session: {saved_path}")
            finally:
                try:
                    if hardware_sender is not None:
                        hardware_sender.stop()
                finally:
                    stream.stop()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
