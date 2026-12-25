#!/usr/bin/env python3
"""
Small Vision Pro hand tracking stream wrapper.

This module intentionally has no ROS or hardware-control dependencies. It wraps
the current avp_stream API and returns hand transforms/points only.
"""

from __future__ import annotations

import argparse
import time
from dataclasses import dataclass
from typing import Any, Optional, Sequence

import numpy as np


@dataclass
class VisionProHandFrame:
    points: np.ndarray
    transforms: np.ndarray
    timestamp: float
    hand: str
    sequence: Optional[int] = None
    head: Optional[np.ndarray] = None


class ReceivedUpdates:
    """Timestamp avp_stream 2.51's publication, not reads of its cache.

    Both gRPC and WebRTC publish a new dict by assigning self.latest under
    the SDK's lock. Keep the payload, monotonic receipt time and sequence in
    one snapshot. get_latest() still handles the SDK's lazy initialization.
    """
    received = (None, None, 0)

    @property
    def latest(self):
        return self.received[0]

    @latest.setter
    def latest(self, payload):
        sequence = self.received[2]
        if payload is None:
            self.received = (None, None, sequence)
        else:
            self.received = (payload, time.monotonic(), sequence + 1)


class VisionProHandStream:
    def __init__(
        self,
        avp_ip: str,
        hand: str = "right",
        origin: str = "avp",
        max_frame_age: float = .25,
    ) -> None:
        if hand not in ("left", "right"):
            raise ValueError("hand must be 'left' or 'right'")
        if origin not in ("avp", "sim"):
            raise ValueError("origin must be 'avp' or 'sim'")
        self.avp_ip = avp_ip
        self.hand = hand
        self.origin = origin
        if not np.isfinite(max_frame_age) or max_frame_age <= 0:
            raise ValueError("max_frame_age must be positive and finite")
        self.max_frame_age = max_frame_age
        self._sequence = 0
        self._received_at = None
        self._head = None
        self.streamer: Optional[Any] = None

    def start(self) -> None:
        try:
            from avp_stream import VisionProStreamer
        except ImportError as exc:
            raise RuntimeError(
                "avp_stream is required. Install with: "
                "pip install 'avp_stream==2.51'"
            ) from exc

        class StampedStreamer(ReceivedUpdates, VisionProStreamer):
            pass

        self._sequence = 0
        self._received_at = None
        self._head = None
        self.streamer = StampedStreamer(ip=self.avp_ip, origin=self.origin, record=False)

    def stop(self) -> None:
        if self.streamer is None:
            return
        for method_name in ("cleanup", "stop", "close"):
            method = getattr(self.streamer, method_name, None)
            if callable(method):
                try:
                    method()
                except Exception as exc:
                    print(f"WARNING: VisionProHandStream.{method_name}() failed: {exc}")
                break
        self.streamer = None

    def get_latest_raw(self) -> Optional[Any]:
        if self.streamer is None:
            return None
        data = self.streamer.get_latest()
        if data is None:
            return None
        payload, timestamp, sequence = self.streamer.received
        if not hasattr(data, "raw"):
            raise RuntimeError("Expected avp_stream 2.51 TrackingData.raw")
        # A newer publication racing get_latest must never re-stamp old data.
        if data.raw is not payload or timestamp is None or sequence <= self._sequence:
            return None
        self._sequence = sequence
        if not 0. <= time.monotonic() - timestamp < self.max_frame_age:
            return None
        self._received_at = timestamp
        # Read head and skeleton from one SDK snapshot. A second get_latest
        # could pair the hand with a newer camera pose.
        self._head = None
        head = getattr(data, "head", None)
        if head is not None:
            head = np.asarray(head, dtype=float)
            if (head.shape == (4, 4) and np.isfinite(head).all()
                    and np.allclose(head[3], [0., 0., 0., 1.], atol=1e-5)
                    and np.linalg.det(head[:3, :3]) > 0
                    and np.allclose(head[:3, :3].T @ head[:3, :3], np.eye(3), atol=2e-3)):
                self._head = head.copy()
        return data

    @property
    def latest_head(self):
        """A head sample may still be available when the hand leaves the view."""
        if self.streamer is None or self._head is None:
            return None
        return self._received_at, self._head

    def get_latest_transforms(self) -> Optional[np.ndarray]:
        data = self.get_latest_raw()
        if data is None:
            return None

        hand_data = getattr(data, self.hand, None)
        if hand_data is None:
            return None

        transforms = np.asarray(hand_data, dtype=float)
        if transforms.ndim != 3 or transforms.shape[0] < 27 or transforms.shape[1:] != (4, 4):
            return None
        if not np.all(np.isfinite(transforms)):
            return None
        return transforms[:27].copy()

    def get_latest_points(self) -> Optional[np.ndarray]:
        frame = self.get_latest_frame()
        return frame.points if frame is not None else None

    def get_latest_frame(self) -> Optional[VisionProHandFrame]:
        transforms = self.get_latest_transforms()
        if transforms is None:
            return None

        points = transforms[:, :3, 3]
        if points.shape != (27, 3):
            return None
        if not np.all(np.isfinite(points)):
            return None
        if np.allclose(points, 0.0):
            return None
        if not self._passes_hand_scale_check(points):
            return None

        return VisionProHandFrame(
            points=points.copy(),
            transforms=transforms,
            timestamp=self._received_at,
            hand=self.hand,
            sequence=self._sequence,
            head=self._head,
        )

    @staticmethod
    def _passes_hand_scale_check(points: np.ndarray) -> bool:
        wrist = points[0]
        fingertip_indices = [4, 9, 14, 19, 24]
        fingertip_distances = np.linalg.norm(points[fingertip_indices] - wrist, axis=1)
        max_distance = float(np.max(fingertip_distances))
        return 0.02 <= max_distance <= 0.50


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Vision Pro hand stream smoke test")
    parser.add_argument("--avp-ip", required=True, help="Vision Pro IP address or room code")
    parser.add_argument("--hand", choices=("left", "right"), default="right")
    parser.add_argument("--origin", choices=("avp", "sim"), default="avp")
    parser.add_argument("--rate", type=float, default=20.0)
    parser.add_argument("--duration", type=float, default=None)
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    stream = VisionProHandStream(
        avp_ip=args.avp_ip,
        hand=args.hand,
        origin=args.origin,
    )
    period = 1.0 / args.rate if args.rate > 0.0 else 0.05
    start_time = time.monotonic()
    frame_count = 0

    try:
        stream.start()
        while True:
            now = time.monotonic()
            if args.duration is not None and (now - start_time) >= args.duration:
                break

            frame = stream.get_latest_frame()
            if frame is not None:
                frame_count += 1
                wrist = frame.points[0]
                thumb_tip = frame.points[4]
                index_tip = frame.points[9]
                print(
                    f"frames={frame_count}",
                    f"hand={frame.hand}",
                    f"wrist={np.array2string(wrist, precision=3)}",
                    f"thumb_tip={np.array2string(thumb_tip, precision=3)}",
                    f"index_tip={np.array2string(index_tip, precision=3)}",
                )

            elapsed = time.monotonic() - now
            sleep_time = period - elapsed
            if sleep_time > 0.0:
                time.sleep(sleep_time)
    except KeyboardInterrupt:
        print("KeyboardInterrupt: stopping Vision Pro hand stream")
    except RuntimeError as exc:
        print(f"ERROR: {exc}")
        return 2
    finally:
        stream.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
