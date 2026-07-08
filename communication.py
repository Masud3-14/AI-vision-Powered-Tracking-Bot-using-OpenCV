"""WebSocket communication with the ESP32 bot, including gyro-turn events."""

import asyncio
import json
import threading
import time

import numpy as np
import websockets


class BotSocket:
    """Owns the asyncio WebSocket loop and exposes synchronous send methods."""

    def __init__(self, config):
        self.config = config
        self.url = config.esp32_ws_url
        self.ws = None
        self.connected = False
        self.change_threshold = config.command_change_threshold
        self.max_silence = config.max_command_silence
        self._last_sent = None
        self._last_sent_at = 0.0
        self._turn_event = threading.Event()
        self._turn_result = None
        self._turn_lock = threading.Lock()
        self._loop = asyncio.new_event_loop()
        self._send_queue = asyncio.Queue()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()
        self._wait_for_connection(timeout=15)

    def _run_loop(self):
        asyncio.set_event_loop(self._loop)
        self._loop.run_until_complete(self._main())

    async def _main(self):
        """Reconnect forever; for each connection, run sender and receiver."""
        while True:
            try:
                async with websockets.connect(
                    self.url,
                    ping_interval=10,
                    ping_timeout=5,
                    open_timeout=8,
                ) as ws:
                    self.ws = ws
                    self.connected = True
                    print(f"[WS] Connected to {self.url}")
                    await asyncio.gather(self._sender(ws), self._receiver(ws))

            except Exception as exc:
                self.connected = False
                self.ws = None
                print(f"[WS] Disconnected: {exc} - reconnecting in 2s")
                await asyncio.sleep(2)

    async def _sender(self, ws):
        while True:
            payload = await self._send_queue.get()
            try:
                await ws.send(json.dumps(payload))
            except websockets.exceptions.ConnectionClosed:
                await self._send_queue.put(payload)
                return

    async def _receiver(self, ws):
        try:
            async for message in ws:
                try:
                    data = json.loads(message)
                except json.JSONDecodeError:
                    print(f"[BOT] {message}")
                    continue

                if self._is_turn_result(data):
                    self._store_turn_result(data)
                    continue

                if "ack" not in data:
                    print(f"[BOT] {data}")
        except websockets.exceptions.ConnectionClosed:
            return

    def _is_turn_result(self, data):
        return data.get("type") in {
            self.config.gyro_turn_done_type,
            self.config.gyro_turn_error_type,
        }

    def _store_turn_result(self, data):
        with self._turn_lock:
            self._turn_result = data
            self._turn_event.set()
        print(f"[TURN] ESP32 result: {data}")

    def _wait_for_connection(self, timeout=15):
        print(f"[WS] Waiting for connection (timeout={timeout}s)...")
        start = time.time()
        while not self.connected:
            if time.time() - start > timeout:
                print("[WS] WARNING: Could not connect within timeout.")
                return
            time.sleep(0.1)
        print("[WS] Ready.")

    def _should_send(self, payload, force=False):
        if force or self._last_sent is None:
            return True

        if payload.get("cmd") != self._last_sent.get("cmd"):
            return True

        speed_delta = abs(payload.get("speed", 0) - self._last_sent.get("speed", 0))
        if speed_delta > self.change_threshold:
            return True

        return time.time() - self._last_sent_at >= self.max_silence

    def _enqueue(self, payload):
        asyncio.run_coroutine_threadsafe(self._send_queue.put(payload), self._loop)

    def send_command(self, cmd, speed=180, force=False):
        if not self.connected:
            return False

        payload = {"cmd": cmd, "speed": int(np.clip(speed, 0, 255))}
        if not self._should_send(payload, force=force):
            return False

        self._enqueue(payload)
        self._last_sent = payload.copy()
        self._last_sent_at = time.time()
        return True

    def send_gyro_turn(self, direction, angle_deg, speed=None):
        """Tell ESP32 to execute an MPU6050-controlled turn and report completion."""
        if not self.connected:
            return False

        normalized = direction.upper()
        if normalized not in ("LEFT", "RIGHT"):
            raise ValueError(f"Unsupported turn direction: {direction}")

        with self._turn_lock:
            self._turn_result = None
            self._turn_event.clear()

        payload = {
            "cmd": self.config.gyro_turn_cmd,
            "direction": normalized,
            "angle_deg": round(float(angle_deg), 2),
            "speed": int(np.clip(speed if speed is not None else self.config.gyro_turn_speed, 0, 255)),
        }
        self._enqueue(payload)
        self._last_sent = payload.copy()
        self._last_sent_at = time.time()
        print(f"[TURN] Requested {normalized} {payload['angle_deg']} deg")
        return True

    def get_turn_result_nowait(self):
        """Return the latest gyro-turn result without blocking the camera loop."""
        if not self._turn_event.is_set():
            return None

        with self._turn_lock:
            return dict(self._turn_result or {})

    def wait_for_turn(self, timeout_s):
        """Block until ESP32 reports turn_done/turn_error or timeout."""
        finished = self._turn_event.wait(timeout=timeout_s)
        if not finished:
            return {
                "type": self.config.gyro_turn_error_type,
                "error": "timeout",
                "timeout_s": timeout_s,
            }

        with self._turn_lock:
            return dict(self._turn_result or {})

    def disconnect(self):
        self.send_command("STOP", 0, force=True)
        time.sleep(0.2)

