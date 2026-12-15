"""Capture camera-derived key positions and run one typing request at a time."""

from collections import deque
import math
import time

from rosbot_msgs.msg import Inverse
from rosbot_msgs.srv import KeyboardMove
from std_msgs.msg import String
from std_srvs.srv import Trigger


class KeyboardTyping:
    def __init__(self, detector):
        self.detector = detector
        self.logger = detector.get_logger()
        self.positions = {}
        self.steps = None
        self.pending = None
        self.ready_at = 0.0

        detector.declare_parameter("typing_roll_deg", 0.0)
        detector.declare_parameter("typing_pitch_deg", float("nan"))
        detector.declare_parameter("typing_hover_m", 0.025)
        detector.declare_parameter("typing_press_offset_m", float("nan"))
        detector.declare_parameter("typing_hover_only", True)
        detector.declare_parameter("typing_move_s", 1.2)
        detector.declare_parameter("typing_tap_s", 0.6)

        self.arm = detector.create_client(KeyboardMove, "/keyboard/move_arm")
        self.capture_srv = detector.create_service(Trigger, "/keyboard/capture", self.capture)
        self.text_sub = detector.create_subscription(String, "/keyboard/type", self.start, 10)
        self.timer = detector.create_timer(0.05, self.advance)

    def capture(self, request, response):
        if self.steps is not None:
            response.message = "Wait until the current sequence finishes."
            return response

        # Refresh the transform from the latest complete detection while parked.
        last_frame = self.detector.last_keyboard_frame
        self.detector.key_base_positions.clear()
        if last_frame is not None and time.monotonic() - last_frame < 1.0:
            self.detector.transform_key_positions()
        points = self.detector.key_base_positions
        if not points or not all(math.isfinite(value) for xyz in points.values() for value in xyz):
            self.positions = {}
            response.message = "Keep all four markers in view and capture again."
            return response

        self.positions = {key: tuple(map(float, xyz)) for key, xyz in points.items()}
        key_heights = ", ".join(f"{key}={xyz[2]:.4f}" for key, xyz in self.positions.items())
        response.success = True
        response.message = f"Captured in base_footprint. Key z in meters: {key_heights}"
        return response

    def start(self, msg):
        if self.steps is not None:
            self.logger.warn("Finish the current sequence before submitting another.")
            return

        if not self.positions:
            self.logger.warn("Capture the keyboard before requesting keys.")
            return

        text = msg.data.strip().upper()
        missing = sorted(set(text) - self.positions.keys())
        if not text:
            self.logger.warn("Enter at least one key.")
            return
        if missing:
            self.logger.warn(f"Keys missing from the captured map: {missing}")
            return
        if not self.arm.service_is_ready():
            self.logger.warn("The /keyboard/move_arm service is unavailable. Start arm_launch.py.")
            return

        def param(name):
            return self.detector.get_parameter("typing_" + name).value

        roll, pitch = param("roll_deg"), param("pitch_deg")
        clearance, press_offset = param("hover_m"), param("press_offset_m")
        hover_only = param("hover_only")
        move_s, tap_s = param("move_s"), param("tap_s")
        if not all(math.isfinite(value) for value in (roll, pitch, clearance)) or clearance <= 0:
            self.logger.warn("Set the tested tool pitch and roll and a positive hover clearance.")
            return
        if not hover_only and (not math.isfinite(press_offset) or press_offset >= clearance):
            self.logger.warn("Set the calibrated press Z offset below the hover height.")
            return

        # Move between keys at one height above the full keyboard.
        hover_z = max(xyz[2] for xyz in self.positions.values()) + clearance
        moves = []
        for key in text:
            x, y, z = self.positions[key]
            hover = Inverse(xyz=[x, y, hover_z], roll=roll, pitch=pitch, duration=move_s)
            moves.append((f"hover {key}", hover))
            if not hover_only:
                press = Inverse(xyz=[x, y, z + press_offset], roll=roll, pitch=pitch, duration=tap_s)
                lift = Inverse(xyz=[x, y, hover_z], roll=roll, pitch=pitch, duration=tap_s)
                moves.extend([(f"press {key}", press), (f"lift from {key}", lift)])

        # Check the full sequence before commanding the board.
        self.steps = deque((check_only, label, pose)
                           for check_only in (True, False) for label, pose in moves)
        self.logger.info(f"Checking waypoints for {text}")

    def advance(self):
        now = time.monotonic()
        if self.steps is None or now < self.ready_at:
            return

        if self.pending is not None:
            future, check_only, label, pose, deadline = self.pending
            if not future.done():
                if now >= deadline:
                    future.cancel()
                    self.stop(f"Timed out waiting for the arm at {label}.")
                return

            self.pending = None
            try:
                result = future.result()
            except Exception as exc:
                self.stop(f"Arm service failed at {label}: {exc}")
                return
            if not result.success:
                self.stop(f"{label}: {result.message}")
                return
            if not check_only:
                self.ready_at = now + pose.duration + 0.15
                return

        if not self.steps:
            self.steps = None
            self.logger.info("Finished the arm sequence.")
            return

        check_only, label, pose = self.steps.popleft()
        if not check_only:
            self.logger.info(label)
        request = KeyboardMove.Request(pose=pose, check_only=check_only)
        try:
            future = self.arm.call_async(request)
        except Exception as exc:
            self.stop(f"Could not send {label} to the arm: {exc}")
            return
        self.pending = (future, check_only, label, pose, now + 3.0)

    def stop(self, reason):
        self.logger.error(f"Typing stopped. {reason}")
        self.pending = None
        self.steps = None
