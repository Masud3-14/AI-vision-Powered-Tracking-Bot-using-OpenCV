"""PID steering, hybrid gyro-turn selection, and motion data logging."""

import csv
import math
from pathlib import Path
import time

import numpy as np


class PID:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self._prev_err = 0.0
        self._integral = 0.0
        self._last_t = time.time()
        self.last_terms = self._empty_terms()

    def _empty_terms(self):
        return {
            "pid_dt": 0.0,
            "pid_integral": self._integral,
            "pid_derivative": 0.0,
            "pid_p": 0.0,
            "pid_i": 0.0,
            "pid_d": 0.0,
            "pid_output_raw": 0.0,
        }

    def compute(self, error):
        now = time.time()
        dt = max(now - self._last_t, 1e-3)
        self._integral += error * dt
        derivative = (error - self._prev_err) / dt
        p_term = self.kp * error
        i_term = self.ki * self._integral
        d_term = self.kd * derivative
        output = p_term + i_term + d_term
        self.last_terms = {
            "pid_dt": dt,
            "pid_integral": self._integral,
            "pid_derivative": derivative,
            "pid_p": p_term,
            "pid_i": i_term,
            "pid_d": d_term,
            "pid_output_raw": output,
        }
        self._prev_err = error
        self._last_t = now
        return output

    def reset(self):
        self._integral = 0.0
        self._prev_err = 0.0
        self._last_t = time.time()
        self.last_terms = self._empty_terms()


class MotionDataLogger:
    """Writes one CSV row per control-loop frame for PID and gyro-turn analysis."""

    FIELDS = [
        "timestamp",
        "elapsed_s",
        "sample",
        "target_visible",
        "bot_visible",
        "bot_cx",
        "bot_cy",
        "bot_angle_deg",
        "target_cx",
        "target_cy",
        "frame_center_x",
        "frame_center_y",
        "target_frame_error_x",
        "target_frame_error_y",
        "dx",
        "dy",
        "distance_px",
        "desired_angle_deg",
        "raw_angle_error_deg",
        "angle_error_deg",
        "pid_dt",
        "pid_integral",
        "pid_derivative",
        "pid_p",
        "pid_i",
        "pid_d",
        "pid_output_raw",
        "pid_output_clipped",
        "cmd",
        "speed",
        "turn_angle_deg",
        "turn_state",
        "turn_result",
        "send_interval_s",
        "command_sent",
        "bot_missing_frames",
        "recovery_active",
        "recovery_cmd",
        "kp",
        "ki",
        "kd",
        "proximity_px",
        "min_speed",
        "max_speed",
    ]

    def __init__(self, config):
        self.config = config
        self.enabled = bool(config.data_logging_enabled)
        self.start_t = time.time()
        self.sample = 0
        self._file = None
        self._writer = None
        self.path = None

        if not self.enabled:
            return

        log_dir = Path(config.data_log_dir)
        if not log_dir.is_absolute():
            log_dir = Path(__file__).resolve().parent / log_dir
        log_dir.mkdir(parents=True, exist_ok=True)

        timestamp = time.strftime("%Y%m%d_%H%M%S")
        self.path = log_dir / f"{config.data_log_prefix}_{timestamp}.csv"
        self._file = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=self.FIELDS)
        self._writer.writeheader()
        print(f"[LOG] Motion data logging to {self.path}")

    def log(self, **row):
        if not self.enabled:
            return

        now = time.time()
        self.sample += 1
        row.setdefault("timestamp", now)
        row.setdefault("elapsed_s", now - self.start_t)
        row.setdefault("sample", self.sample)
        row.setdefault("frame_center_x", self.config.frame_width / 2)
        row.setdefault("frame_center_y", self.config.frame_height / 2)
        row.setdefault("kp", self.config.kp)
        row.setdefault("ki", self.config.ki)
        row.setdefault("kd", self.config.kd)
        row.setdefault("proximity_px", self.config.proximity_px)
        row.setdefault("min_speed", self.config.min_speed)
        row.setdefault("max_speed", self.config.max_speed)

        complete_row = {field: row.get(field, "") for field in self.FIELDS}
        self._writer.writerow(complete_row)
        if self.sample % max(int(self.config.data_log_flush_every), 1) == 0:
            self._file.flush()

    def close(self):
        if self._file:
            self._file.flush()
            self._file.close()
            print(f"[LOG] Motion data saved to {self.path}")


class HybridCommandComputer:
    """Compute forward commands and exact gyro turn requests from vision geometry."""

    def __init__(self, config):
        self.config = config
        self.pid = PID(config.kp, config.ki, config.kd)
        self.last_debug = self._empty_debug()

    def _empty_debug(self):
        return {
            "dx": "",
            "dy": "",
            "distance_px": "",
            "desired_angle_deg": "",
            "raw_angle_error_deg": "",
            "angle_error_deg": 0.0,
            "pid_dt": "",
            "pid_integral": "",
            "pid_derivative": "",
            "pid_p": "",
            "pid_i": "",
            "pid_d": "",
            "pid_output_raw": "",
            "pid_output_clipped": "",
            "turn_angle_deg": "",
        }

    def reset(self):
        self.pid.reset()
        self.last_debug = self._empty_debug()

    def compute(self, bot_cx, bot_cy, bot_angle_deg, target_cx, target_cy):
        dx = target_cx - bot_cx
        dy = target_cy - bot_cy
        distance = math.hypot(dx, dy)
        desired_angle_deg = math.degrees(math.atan2(dy, dx))
        raw_error = desired_angle_deg - bot_angle_deg
        error = (raw_error + 180) % 360 - 180

        self.last_debug = {
            **self._empty_debug(),
            "dx": dx,
            "dy": dy,
            "distance_px": distance,
            "desired_angle_deg": desired_angle_deg,
            "raw_angle_error_deg": raw_error,
            "angle_error_deg": error,
        }

        if distance < self.config.proximity_px:
            self.pid.reset()
            return "STOP", 0, distance, error, 0.0

        pid_out_raw = self.pid.compute(error)
        pid_out = float(np.clip(pid_out_raw, -100, 100))
        self.last_debug.update(self.pid.last_terms)
        self.last_debug["pid_output_clipped"] = pid_out

        if abs(error) < self.config.gyro_turn_angle_deadband_deg:
            speed = int(
                np.interp(
                    distance,
                    [self.config.proximity_px, 400],
                    [self.config.min_speed, self.config.max_speed],
                )
            )
            return "FORWARD", speed, distance, error, 0.0

        direction = "RIGHT" if error > 0 else "LEFT"
        turn_angle = float(
            np.clip(
                abs(error),
                self.config.gyro_turn_min_angle_deg,
                self.config.gyro_turn_max_angle_deg,
            )
        )
        speed = int(np.interp(abs(pid_out), [0, 100], [self.config.min_speed, self.config.max_speed]))
        self.last_debug["turn_angle_deg"] = turn_angle
        return direction, speed, distance, error, turn_angle


def get_send_interval(pid_error, config):
    """Send faster when the bot is badly misaligned and slower when settled."""
    abs_error = abs(pid_error)
    if abs_error > config.aggressive_error_threshold:
        return config.aggressive_send_interval
    if abs_error > config.moderate_error_threshold:
        return config.moderate_send_interval
    return config.settled_send_interval
