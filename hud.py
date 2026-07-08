"""OpenCV heads-up display drawing for hybrid motion."""

import cv2


def draw_hud(frame, config, bot_pos, target_pos, cmd, speed, distance, turn_angle=0.0, turn_state="VISION"):
    if bot_pos:
        cv2.circle(frame, (bot_pos[0], bot_pos[1]), 8, (0, 255, 0), -1)
        cv2.putText(
            frame,
            f"BOT ({bot_pos[0]},{bot_pos[1]})",
            (bot_pos[0] + 10, bot_pos[1] - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            1,
        )

    if target_pos:
        cv2.circle(frame, (target_pos[0], target_pos[1]), 8, (0, 0, 255), -1)
        cv2.putText(
            frame,
            f"TARGET ({target_pos[0]},{target_pos[1]})",
            (target_pos[0] + 10, target_pos[1] - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 0, 255),
            1,
        )

    if bot_pos and target_pos:
        cv2.line(frame, (bot_pos[0], bot_pos[1]), (target_pos[0], target_pos[1]), (255, 255, 0), 1)

    cv2.putText(
        frame,
        f"CMD: {cmd}  SPD: {speed}  DIST: {distance:.0f}px  TURN: {turn_angle:.1f}deg",
        (10, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 255, 255),
        2,
    )
    cv2.putText(
        frame,
        f"STATE: {turn_state}  MODE: {config.target_mode}  [Q] quit  [C/A/S] switch mode",
        (10, config.frame_height - 10),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (200, 200, 200),
        1,
    )
