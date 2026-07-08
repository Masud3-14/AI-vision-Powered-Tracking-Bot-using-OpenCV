"""Low-latency camera capture helpers."""

import threading
import time

import cv2


class LatencyOptimisedCamera:
    """Continuously capture frames so callers always receive the latest frame."""

    def __init__(self, source):
        self.source = source
        self.cap = self._open(source)
        self._frame = None
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._capture_loop, daemon=True)
        self._thread.start()

        timeout = time.time() + 5
        while self._frame is None:
            if time.time() > timeout:
                raise RuntimeError("Camera: no frame received in 5s")
            time.sleep(0.05)
        print("[Camera] Stream live.")

    def _open(self, source):
        cap = cv2.VideoCapture(source)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def _reconnect(self, reason):
        if self._running:
            print(f"[Camera] Stream lost ({reason}), reconnecting...")
        try:
            self.cap.release()
        except cv2.error:
            pass
        time.sleep(1)
        if self._running:
            self.cap = self._open(self.source)

    def _capture_loop(self):
        while self._running:
            try:
                grabbed = self.cap.grab()
                ret, frame = self.cap.retrieve() if grabbed else (False, None)
            except cv2.error as exc:
                self._reconnect(str(exc).splitlines()[0] or "OpenCV error")
                continue
            except Exception as exc:
                self._reconnect(type(exc).__name__)
                continue

            if ret and frame is not None:
                with self._lock:
                    self._frame = frame
                continue

            self._reconnect("empty frame")

    def read(self):
        """Return the most recent frame without blocking for a fresh capture."""
        with self._lock:
            if self._frame is None:
                return False, None
            return True, self._frame.copy()

    def release(self):
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=1)
        self.cap.release()


def build_capture_url(config):
    if config.camera_source == "phone":
        return config.phone_stream_url
    if config.camera_source == "esp32cam":
        return f"http://{config.esp32_ip}:{config.esp32_port}/stream"
    return 0
