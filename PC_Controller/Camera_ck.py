"""
Đọc camera trong luồng riêng để luôn lấy frame mới nhất kèm mốc thời gian perf_counter().
"""
import threading
import time
import cv2


class Camera:
    def __init__(self, src):
        self.cap = None
        for backend in (cv2.CAP_MSMF, cv2.CAP_DSHOW):
            cap = cv2.VideoCapture(src, backend)
            if cap.isOpened() and cap.read()[0]:
                self.cap = cap
                break
            cap.release()
        if self.cap is None:
            raise RuntimeError(f"Không mở được camera {src}")

        self.latest = None
        self.t_frame = time.perf_counter()
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.running:
            ok, f = self.cap.read()
            if ok:
                t = time.perf_counter()
                self.latest = (f, t)
                self.t_frame = t
            else:
                time.sleep(0.01)

    def read(self, last_t=0.0):
        """Trả về (frame, t). Nếu chưa có frame mới hơn last_t thì trả (None, last_t)."""
        item = self.latest
        if item is None or item[1] == last_t:
            return None, last_t
        return item[0].copy(), item[1]

    def stop(self):
        self.running = False
        time.sleep(0.05)
        self.cap.release()
