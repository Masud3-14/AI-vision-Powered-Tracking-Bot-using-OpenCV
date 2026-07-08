# Hybrid AI Vision + MPU6050 Bot

This is a separate mirrored version of your existing `vision_bot_refactored` code. It keeps the same module layout and does not modify the previous project.

## Justification

Your idea is technically strong because it separates decision-making from execution:

- The laptop camera is good at global correction: finding the bot, finding the target, and deciding whether the bot should go forward, left, right, or stop.
- Camera-only turning is jitter-prone because visual detections arrive frame-by-frame, with latency and noise. By the time the laptop sees that the angle is nearly correct, the bot may already have rotated too far.
- The MPU6050 is better for local closed-loop turning because it can measure angular change directly on the bot at much higher frequency than the camera loop.
- After the gyro turn finishes, the camera should resume and correct any remaining drift. That gives you a hybrid feedback system: gyro for precise short turns, vision for long-range target alignment.

## Important behavior change

Original flow:

```text
camera -> compute LEFT/RIGHT/FORWARD -> continuously send cmd/speed
```

Hybrid flow:

```text
camera -> compute FORWARD -> send normal FORWARD command
camera -> compute LEFT/RIGHT + angle -> send one GYRO_TURN command
ESP32 + MPU6050 turns locally
ESP32 reports turn_done
camera resumes and corrects the next step
```

During a gyro turn, Python intentionally blocks the normal camera command loop. This matches your requirement that the laptop camera should not inspect/control whether the turn has reached the requested angle.

## Files

- `main.py`: orchestrates camera, detection, WebSocket, hybrid turn execution, HUD, and logging.
- `control.py`: computes angle error. If the error is large, it returns `LEFT`/`RIGHT` plus exact turn angle.
- `communication.py`: sends normal movement commands and the new gyro-turn payload.
- `config.py`: adds hybrid turn tuning values.
- `camera.py`, `detection.py`, `hud.py`: mirrored from the existing refactor with small HUD additions.

## WebSocket command expected by ESP32

Normal movement remains:

```json
{"cmd": "FORWARD", "speed": 170}
{"cmd": "STOP", "speed": 0}
```

Gyro turn command:

```json
{
  "cmd": "GYRO_TURN",
  "direction": "LEFT",
  "angle_deg": 35.0,
  "speed": 160
}
```

ESP32 should reply after MPU6050 turning finishes:

```json
{
  "type": "turn_done",
  "direction": "LEFT",
  "requested_angle_deg": 35.0,
  "actual_angle_deg": 34.6
}
```

If the turn fails:

```json
{
  "type": "turn_error",
  "error": "mpu_timeout"
}
```

## Tuning values in `config.py`

- `gyro_turn_angle_deadband_deg`: if visual angle error is smaller than this, move forward instead of turning.
- `gyro_turn_min_angle_deg`: smallest gyro turn request.
- `gyro_turn_max_angle_deg`: largest single gyro turn request. Keeping this capped avoids huge blind turns.
- `gyro_turn_speed`: motor speed used during MPU6050 turn.
- `gyro_turn_timeout_s`: laptop timeout while waiting for ESP32 completion.

## Run

From this folder:

```powershell
python main.py
```

Or from the parent directory:

```powershell
python .\hybrid_vision_bot_refactored\main.py
```

## ESP32 firmware note

The ESP32 firmware needs a new handler for `cmd == "GYRO_TURN"`. It should:

1. Read `direction`, `angle_deg`, and `speed`.
2. Reset/integrate MPU6050 yaw relative to the turn start.
3. Drive motors in opposite directions for left/right rotation.
4. Slow down near the target angle to prevent overshoot.
5. Stop motors.
6. Send `turn_done` with the measured final angle.
