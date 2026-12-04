#!/usr/bin/env python3
"""The exact control loop to port to the phone. It needs only numpy and onnxruntime: no simulator, no robotsim.

    controller = Controller("path/to/this/folder")
    controller.reset()                       # the robot is standing in its stand pose
    every 20 ms:
        out = controller.tick(gravity_b, gyro, acc, command)
        out["pulses_us"]                     # send these to the servos

Inputs, all in the robot's body frame (x forward, y left, z up):
    gravity_b  unit vector pointing DOWN. Level robot: (0, 0, -1)
    gyro       rad/s, positive counter-clockwise about each axis
    acc        accelerometer / 9.81. Level and still: (0, 0, +1)
    command    forward m/s, left m/s, turn left rad/s
"""

import json
import math
import pathlib

import numpy as np


class Controller:
    def __init__(self, folder=None):
        import onnxruntime

        folder = pathlib.Path(folder or pathlib.Path(__file__).parent)
        self.cfg = json.loads((folder / "robot_config.json").read_text())
        self.motion = json.loads((folder / "motion.json").read_text())
        self.session = onnxruntime.InferenceSession(str(folder / "policy.onnx"), providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        c = self.cfg
        self.joints = c["joints"]
        self.stand = np.array([j["stand_rad"] for j in self.joints])
        self.lo = np.array([j["min_rad"] for j in self.joints])
        self.hi = np.array([j["max_rad"] for j in self.joints])
        self.max_speed = np.array([j["max_speed_rad_s"] for j in self.joints])
        self.dt = 1.0 / c["control_hz"]
        self.base = np.array(self.motion["base_rad"])
        self.tables = {d: np.array(t) for d, t in self.motion["directions"].items()}
        self.speeds = self.motion["blend_speeds"]
        self.reset()

    def reset(self):
        self.phase = 0.0
        self.action = np.zeros(len(self.joints))
        self.sent = self.stand.copy()
        self.sent_before = self.stand.copy()
        self.history = []  # past IMU readings, newest first (empty: filled with the first reading)

    def blend_weights(self, command):
        """How much of each direction a command asks for; together at most 1."""
        raw = {"forward": command[0], "backward": -command[0], "left": command[1], "right": -command[1],
               "turn_left": command[2], "turn_right": -command[2]}
        w = {d: min(max(raw[d] / self.speeds[d], 0.0), 1.0) if d in self.tables else 0.0 for d in raw}
        total = sum(w.values())
        return {d: v / total for d, v in w.items()} if total > 1.0 else w

    def table_pose(self, table, phase):
        """A direction's pose at a phase in [0, 1): linear between the table's rows, wrapping round."""
        n = len(table)
        x = (phase % 1.0) * n
        i = math.floor(x) % n
        f = x - math.floor(x)
        return table[i] * (1 - f) + table[(i + 1) % n] * f

    def motion_pose(self, phase, command):
        """The walking motion's pose for this command: the base pose plus each direction's difference, by its weight."""
        q = self.base.copy()
        for d, w in self.blend_weights(command).items():
            if w > 0:
                q += w * (self.table_pose(self.tables[d], phase) - self.base)
        return q

    def observe(self, gravity_b, gyro, acc, command):
        """The policy's input, in this exact order."""
        imu = np.concatenate([gravity_b, gyro, acc])
        hist = self.history or [imu] * self.cfg["imu_history"]["keep"]
        rate = np.clip((self.sent - self.sent_before) / self.dt, -self.max_speed, self.max_speed)
        every, frames = self.cfg["imu_history"]["every"], self.cfg["imu_history"]["frames"]
        parts = [gravity_b, gyro, acc,
                 self.sent - self.stand,                 # no joint feedback: the angles commanded, not measured
                 rate * 0.1,
                 self.action,
                 command,
                 np.zeros(3),                            # a goal: unused for W A S D
                 [math.sin(2 * math.pi * self.phase), math.cos(2 * math.pi * self.phase)]]
        parts += [hist[every - 1 + k * every] for k in range(frames)]  # 3, 6, 9… steps ago, newest first
        return np.concatenate(parts).astype(np.float32), imu

    def pulse_us(self, joint, angle):
        """Joint angle (rad) to the servo's pulse width (µs)."""
        half = math.radians(joint["travel_deg"]) / 2
        s = joint["direction"] * (angle - joint["center_rad"]) + joint["trim_rad"]
        mid = (joint["pulse_min_us"] + joint["pulse_max_us"]) / 2
        raw = mid + s / half * (joint["pulse_max_us"] - joint["pulse_min_us"]) / 2
        return min(max(raw, joint["pulse_min_us"]), joint["pulse_max_us"])

    def tick(self, gravity_b, gyro, acc, command):
        """One control step. With no command the robot holds its pose and the policy's output isn't used."""
        gravity_b, gyro, acc, command = (np.asarray(v, float) for v in (gravity_b, gyro, acc, command))
        obs, imu = self.observe(gravity_b, gyro, acc, command)
        origin = self.motion_pose(self.phase, command)
        if not np.any(command != 0.0) and self.cfg["hold_still_with_no_command"]:
            action, target = np.zeros(len(self.joints)), np.clip(origin, self.lo, self.hi)
        else:
            action = self.session.run(None, {self.input_name: obs[None]})[0][0].astype(float)
            target = np.clip(origin + self.cfg["action_scale"] * np.clip(action, -5.0, 5.0), self.lo, self.hi)
        self.sent_before, self.sent, self.action = self.sent, target, action
        self.phase = (self.phase + self.motion["cycles_per_s"] * self.dt) % 1.0
        hist = self.history or [imu] * self.cfg["imu_history"]["keep"]
        self.history = [imu] + hist[:-1]
        return {"obs": obs, "action": action, "target_rad": target, "pulses_us": [self.pulse_us(j, t) for j, t in zip(self.joints, target)]}
