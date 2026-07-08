"""Configuration for the hybrid AI vision + MPU6050 smart bot."""

from dataclasses import dataclass, field

import numpy as np


@dataclass
class BotConfig:
    esp32_ip: str = "10.160.12.154"
    esp32_port: int = 80
    esp32_ws_path: str = "/ws"

    bot_aruco_id: int = 23
    target_mode: str = "aruco"  # "aruco", "color", or "shape"
    target_aruco_id: int = 28

    #For green color.
    target_hsv_lower: np.ndarray = field(default_factory=lambda: np.array([35, 100, 100]))
    target_hsv_upper: np.ndarray = field(default_factory=lambda: np.array([85, 255, 255]))

    proximity_px: int = 70
    frame_width: int = 600
    frame_height: int = 400

    command_change_threshold: int = 2
    max_command_silence: float = 1.0

    bot_missing_frame_threshold: int = 40
    recovery_turn_cmd: str = "LEFT"
    recovery_speed: int = 150
    recovery_send_interval: float = 0.08

    aggressive_error_threshold: float = 50.0
    moderate_error_threshold: float = 15.0
    aggressive_send_interval: float = 0.033
    moderate_send_interval: float = 0.05
    settled_send_interval: float = 0.15

    kp: float = 0.20
    ki: float = 0.002
    kd: float = 0.12

    base_speed: int = 170
    min_speed: int = 150
    max_speed: int = 200

    # Hybrid turn settings. Vision decides that a turn is needed; ESP32 + MPU6050
    # executes this exact angle and reports completion.
    hybrid_turn_enabled: bool = True
    gyro_turn_cmd: str = "GYRO_TURN"
    gyro_turn_done_type: str = "turn_done"
    gyro_turn_error_type: str = "turn_error"
    gyro_turn_angle_deadband_deg: float = 20.0
    gyro_turn_min_angle_deg: float = 8.0
    gyro_turn_max_angle_deg: float = 60.0
    gyro_turn_speed: int = 160
    gyro_turn_timeout_s: float = 8.0
    gyro_turn_cooldown_s: float = 0.20
    gyro_turn_camera_poll_s: float = 0.01
    post_turn_refresh_frames: int = 5
    post_turn_refresh_delay_s: float = 0.03

    data_logging_enabled: bool = True
    data_log_dir: str = "logs_hybrid"
    data_log_prefix: str = "hybrid_motion_log"
    data_log_flush_every: int = 1

    camera_source: str = "phone"
    phone_ip: str = "100.116.6.4"
    phone_port: int = 8080

    @property
    def esp32_ws_url(self) -> str:
        return f"ws://{self.esp32_ip}:{self.esp32_port}{self.esp32_ws_path}"

    @property
    def phone_stream_url(self) -> str:
        return f"http://{self.phone_ip}:{self.phone_port}/video"

