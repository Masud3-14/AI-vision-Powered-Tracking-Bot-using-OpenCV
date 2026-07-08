"""Entry point for the hybrid AI vision + MPU6050 smart bot."""

import time

import cv2

from camera import LatencyOptimisedCamera, build_capture_url
from communication import BotSocket
from config import BotConfig
from control import HybridCommandComputer, MotionDataLogger, get_send_interval
from detection import DetectionPipeline
from hud import draw_hud


def main():
    config = BotConfig()
    camera_url = build_capture_url(config)
    camera = LatencyOptimisedCamera(camera_url)
    detector = DetectionPipeline(config)
    bot_socket = BotSocket(config)
    command_computer = HybridCommandComputer(config)
    motion_logger = MotionDataLogger(config)

    last_send_attempt = time.time()
    cmd, speed, distance, pid_error, turn_angle = "STOP", 0, 0.0, 0.0, 0.0
    bot_missing_frames = 0
    recovery_active = False
    recovery_cmd = config.recovery_turn_cmd if config.recovery_turn_cmd in ("LEFT", "RIGHT") else "LEFT"
    turn_state = "VISION"
    turn_result = ""

    try:
        while True:
            ret, frame = camera.read()
            if not ret:
                time.sleep(0.005)
                continue

            detector.push_frame(frame)
            result = detector.get_result()
            bot_data = result["bot"]
            target_pos = result["target"]

            target_visible = target_pos is not None
            bot_visible = bot_data is not None
            if bot_visible:
                bot_missing_frames = 0
                recovery_active = False
            else:
                bot_missing_frames += 1

            bot_cx = bot_cy = bot_angle = ""
            target_cx = target_cy = ""
            target_frame_error_x = ""
            target_frame_error_y = ""
            turn_state = "VISION"
            turn_result = ""

            if bot_data is not None and target_pos is not None:
                bot_cx, bot_cy, bot_angle = bot_data
                target_cx, target_cy = target_pos
                target_frame_error_x = target_cx - (config.frame_width / 2)
                target_frame_error_y = target_cy - (config.frame_height / 2)
                cmd, speed, distance, pid_error, turn_angle = command_computer.compute(
                    bot_cx,
                    bot_cy,
                    bot_angle,
                    target_cx,
                    target_cy,
                )
                if cmd in ("LEFT", "RIGHT"):
                    recovery_cmd = cmd
            else:
                command_computer.reset()
                cmd, speed, distance, pid_error, turn_angle = "STOP", 0, 0.0, 0.0, 0.0
                if bot_data is not None:
                    bot_cx, bot_cy, bot_angle = bot_data
                if target_pos is not None:
                    target_cx, target_cy = target_pos
                    target_frame_error_x = target_cx - (config.frame_width / 2)
                    target_frame_error_y = target_cy - (config.frame_height / 2)
                if bot_missing_frames >= config.bot_missing_frame_threshold:
                    recovery_active = True
                    cmd, speed = recovery_cmd, config.recovery_speed
                    turn_angle = config.gyro_turn_min_angle_deg

            now = time.time()
            send_interval = (
                config.recovery_send_interval
                if recovery_active
                else get_send_interval(pid_error, config)
            )
            command_sent = False

            if cmd in ("LEFT", "RIGHT") and config.hybrid_turn_enabled and not recovery_active:
                command_sent, turn_result = execute_gyro_turn(
                    bot_socket,
                    config,
                    cmd,
                    turn_angle,
                    speed,
                    camera,
                    detector,
                )
                turn_state = "GYRO_DONE" if command_sent else "GYRO_FAILED"
                last_send_attempt = time.time()
                command_computer.reset()
                time.sleep(config.gyro_turn_cooldown_s)
            elif now - last_send_attempt >= send_interval:
                command_sent = bot_socket.send_command(cmd, speed)
                last_send_attempt = now

            motion_logger.log(
                target_visible=target_visible,
                bot_visible=bot_visible,
                bot_cx=bot_cx,
                bot_cy=bot_cy,
                bot_angle_deg=bot_angle,
                target_cx=target_cx,
                target_cy=target_cy,
                target_frame_error_x=target_frame_error_x,
                target_frame_error_y=target_frame_error_y,
                cmd=cmd,
                speed=speed,
                turn_state=turn_state,
                turn_result=turn_result,
                send_interval_s=send_interval,
                command_sent=command_sent,
                bot_missing_frames=bot_missing_frames,
                recovery_active=recovery_active,
                recovery_cmd=recovery_cmd if recovery_active else "",
                **command_computer.last_debug,
            )

            bot_pos = (bot_data[0], bot_data[1]) if bot_data is not None else None
            draw_hud(frame, config, bot_pos, target_pos, cmd, speed, distance, turn_angle, turn_state)
            cv2.imshow("Hybrid Tracking Bot", frame)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord("c"):
                config.target_mode = "color"
            elif key == ord("a"):
                config.target_mode = "aruco"
            elif key == ord("s"):
                config.target_mode = "shape"

    finally:
        motion_logger.close()
        bot_socket.disconnect()
        detector.stop()
        camera.release()
        cv2.destroyAllWindows()


def execute_gyro_turn(bot_socket, config, direction, angle_deg, speed, camera, detector):
    """Keep vision warm while ESP32 performs one MPU6050-controlled turn.

    Camera authority is paused here: frames are still captured and pushed into
    the detector, but no vision-derived movement command is sent until the ESP32
    reports that the gyro turn is finished.
    """
    bot_socket.send_command("STOP", 0, force=True)
    sent = bot_socket.send_gyro_turn(direction, angle_deg, speed=speed)
    if not sent:
        return False, "not_connected"

    deadline = time.time() + config.gyro_turn_timeout_s
    result = None

    while time.time() < deadline:
        keep_vision_pipeline_warm(camera, detector, config, direction, angle_deg)

        result = bot_socket.get_turn_result_nowait()
        if result is not None:
            break

        time.sleep(config.gyro_turn_camera_poll_s)

    if result is None:
        result = {
            "type": config.gyro_turn_error_type,
            "error": "timeout",
            "timeout_s": config.gyro_turn_timeout_s,
        }

    bot_socket.send_command("STOP", 0, force=True)
    refresh_detector_after_turn(camera, detector, config)

    if result.get("type") == config.gyro_turn_done_type:
        return True, result

    print(f"[TURN] Failed: {result}")
    return False, result


def keep_vision_pipeline_warm(camera, detector, config, direction, angle_deg):
    """Read current frames during gyro mode without sending movement commands."""
    ret, frame = camera.read()
    if not ret:
        return

    detector.push_frame(frame)
    result = detector.get_result()
    bot_data = result["bot"]
    target_pos = result["target"]
    bot_pos = (bot_data[0], bot_data[1]) if bot_data is not None else None

    draw_hud(
        frame,
        config,
        bot_pos,
        target_pos,
        f"GYRO_{direction}",
        0,
        0.0,
        angle_deg,
        "GYRO_TURNING",
    )
    cv2.imshow("Hybrid Tracking Bot", frame)
    cv2.waitKey(1)


def refresh_detector_after_turn(camera, detector, config):
    """Give the detector a few fresh post-turn frames before vision commands resume."""
    for _ in range(config.post_turn_refresh_frames):
        ret, frame = camera.read()
        if ret:
            detector.push_frame(frame)
            result = detector.get_result()
            bot_data = result["bot"]
            target_pos = result["target"]
            bot_pos = (bot_data[0], bot_data[1]) if bot_data is not None else None
            draw_hud(frame, config, bot_pos, target_pos, "VISION_REFRESH", 0, 0.0, 0.0, "POST_TURN")
            cv2.imshow("Hybrid Tracking Bot", frame)
            cv2.waitKey(1)
        time.sleep(config.post_turn_refresh_delay_s)


if __name__ == "__main__":
    main()

