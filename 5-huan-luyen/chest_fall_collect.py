# ========================================================================
# TỔNG QUAN: web thu dữ liệu tư thế có nhãn (cổng 8772)
# Chạy trên laptop, cắm bo ngực qua USB. Web hiện lệnh tư thế mỗi 20 s; bo gửi IMU 50 lần/s
# (lệnh 'r'); mỗi mẫu ghi một dòng CSV kèm nhãn. Kết thúc phiên ghi thêm file .json
# (kế hoạch, hiệu chuẩn, lần bấm nút, log firmware). Không nạp firmware, không reset bo.
# Chạy: python 5-huan-luyen/chest_fall_collect.py rồi mở http://127.0.0.1:8772
# ========================================================================
from __future__ import annotations

import argparse
from collections import deque
import csv
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import threading
import time

from chest_fall_ml import (ACTIVITIES, BLOCK_MS, CALIB, CALIB_MS, CSV_COLUMNS, LSB_PER_DPS, LSB_PER_G, ROOT,
                           FallRule, angle_deg, make_plan, upright_features)
from safewear.ml import IMUSample, WINDOW_MS, extract_features

PORT = 8772
DATA_DIR = ROOT / "du-lieu" / "tu-the-imu-nguc"
RAW = re.compile(r"^I (\d+) (-?\d+) (-?\d+) (-?\d+)(?: (-?\d+) (-?\d+) (-?\d+))?$")
PROMPTS = {**ACTIVITIES, "calib": CALIB}
SAFE_ID = re.compile(r"^[A-Za-z0-9_-]{1,16}$")


# ► Tách dòng "I ms ax ay az [gx gy gz]" thành số (đổi sang g và độ/s).
def parse_raw(line: str):
    m = RAW.match(line)
    if not m:
        return None
    gyro = tuple(int(m[i]) / LSB_PER_DPS for i in (5, 6, 7)) if m[5] is not None else None
    return int(m[1]), int(m[2]) / LSB_PER_G, int(m[3]) / LSB_PER_G, int(m[4]) / LSB_PER_G, gyro


# ► Từ 6 s đứng yên: vector thẳng đứng (up), độ lệch con quay; từ chối nếu người còn cử động.
def calibrate(rows):
    """rows: (gia tốc, con quay) lúc đứng yên. Trả về (hiệu chuẩn | None, lỗi)."""
    if len(rows) < 200:
        return None, "thiếu mẫu"
    if any(g is None for _, g in rows):
        return None, "firmware chưa gửi gyro"
    n = len(rows)
    up = [sum(a[i] for a, _ in rows) / n for i in range(3)]
    bias = [sum(g[i] for _, g in rows) / n for i in range(3)]
    a_sd = max((sum((a[i] - up[i]) ** 2 for a, _ in rows) / n) ** 0.5 for i in range(3))
    g_sd = max((sum((g[i] - bias[i]) ** 2 for _, g in rows) / n) ** 0.5 for i in range(3))
    if a_sd > 0.05 or g_sd > 5.0:
        return None, f"chưa đứng yên (gia tốc ±{a_sd:.2f} g, gyro ±{g_sd:.1f} dps)"
    return {"up": up, "gyro_bias": bias, "accel_norm_g": sum(v * v for v in up) ** 0.5,
            "accel_sd_g": a_sd, "gyro_sd_dps": g_sd, "samples": n}, ""


# ► Nạp mô hình để web hiện dự đoán trực tiếp khi đang thu (không bắt buộc).
def load_model(path):
    """Chỉ nạp file joblib tự tạo trên máy (pickle chạy được code)."""
    import joblib
    bundle = joblib.load(path)
    return bundle["estimator"], bundle["metadata"].get("feature_kind", "schema1")


# ► Giữ cổng serial, phiên đang thu và trạng thái hiển thị trên web.
class Collector:
    def __init__(self, port_name=None, model=None, data_dir=DATA_DIR, start_serial=True):
        self.port_name = port_name
        self.data_dir = data_dir
        self.lock = threading.Lock()
        self.recent = deque(maxlen=600)        # (ms của bo, x, y, z, đồng hồ PC)
        self.events = []                       # dòng log firmware cần giữ (vài dòng mỗi giờ)
        self.port_state = "chưa mở"
        self.last_snap = ""
        self.rule = FallRule()
        self.rule_fires = deque(maxlen=20)
        self.model, self.feature_kind = load_model(model) if model else (None, None)
        self.model_name = Path(model).name if model else None
        self.session = None
        self.last_session = None
        self.last_device_ms = None
        self.last_calibration = None
        if start_serial:
            threading.Thread(target=self._serial_loop, daemon=True).start()

    # ---------------------------------------------------------------- cổng serial
    def _open(self):
        import serial
        from serial.tools import list_ports
        name = self.port_name
        if not name:
            found = [p.device for p in list_ports.comports() if p.vid == 0x239A]
            if not found:
                raise OSError("không thấy bo ngực (USB VID 239A)")
            name = found[0]
        port = serial.Serial(name, 115200, timeout=0.2)
        port.dtr = True
        port.reset_input_buffer()
        port.write(b"r")
        self.port_state = f"{name} đang đọc"
        return port

    def _serial_loop(self):
        while True:
            try:
                port = self._open()
                buf, last_rx = b"", time.monotonic()
                while True:
                    chunk = port.read(4096)
                    if chunk:
                        last_rx = time.monotonic()
                    elif time.monotonic() - last_rx > 3:
                        port.write(b"r")  # bật lại stream (ví dụ bo vừa khởi động lại)
                        last_rx = time.monotonic()
                    buf += chunk
                    *lines, buf = buf.split(b"\n")
                    for raw in lines:
                        self.handle_line(raw.decode("ascii", "replace").strip())
            except Exception as exc:  # rút dây, cổng đang bận, ...
                self.port_state = f"lỗi: {type(exc).__name__}: {exc}"
                time.sleep(2)

    # ★★★ KHU T2: NHẬN MẪU IMU VÀ DÁN NHÃN ★★★
    # Mỗi dòng "I ms ax ay az gx gy gz" từ bo ngực (50 lần/s) thành một dòng CSV.
    # Nhãn = tư thế đang làm, chỉ tính từ lúc bấm nút SOS trên bo (_confirm_locked);
    # trước đó nhãn là "wait". Bước đầu: 6 s đứng yên -> vector thẳng đứng (hiệu chuẩn).
    def handle_line(self, text: str, now: float | None = None):
        now = time.monotonic() if now is None else now
        sample = parse_raw(text)
        if sample is None:
            if text.startswith("SNAP"):
                self.last_snap = text
            elif text.startswith(("EVENT", "RAW", "SOS", "boot", "MPU")):
                with self.lock:
                    self.events.append({"t": datetime.now().strftime("%H:%M:%S"), "line": text,
                                        "activity": self._current_activity()})
                    if text.startswith("SOS pin PRESSED"):
                        self._confirm_locked(now, "board")
            return
        t, x, y, z, gyro = sample
        with self.lock:
            self.recent.append((t, x, y, z, now, gyro))
            self.last_device_ms = t
            if self.rule.update(x, y, z, t):
                self.rule_fires.append({"t": datetime.now().strftime("%H:%M:%S"),
                                        "activity": self._current_activity()})
            s = self.session
            if not s:
                return
            if s["state"] == "rec" and s["plan"][s["index"]] == "calib":
                if t - s["dev0"] >= CALIB_MS:
                    s["calibration"], s["problem"] = calibrate(s["calib_rows"])
                    s["calib_rows"], s["state"] = [], "wait"
                    if s["calibration"] is None:
                        return          # làm lại bước này, có hiện lý do
                    self.last_calibration = s["calibration"]
                    s["index"] += 1
                elif t - s["dev0"] >= 1500:   # bỏ đoạn tay vừa rời nút
                    s["calib_rows"].append(((x, y, z), gyro))
            elif s["state"] == "rec" and t - s["dev0"] >= BLOCK_MS:
                s["index"] += 1
                s["state"] = "wait"
                if s["index"] >= len(s["plan"]):
                    self._finish_locked("hoàn thành")
                    return
            key = s["plan"][s["index"]]
            recording = s["state"] == "rec"
            # Mẫu trong lúc chờ bấm nút vẫn được ghi nhưng gắn nhãn "wait" (không bao giờ dùng để train).
            g = ["", "", ""] if gyro is None else [f"{v:.2f}" for v in gyro]
            s["writer"].writerow([s["person"], s["id"], PROMPTS[key][0] if recording else "wait",
                                  key if recording else "wait", s["index"],
                                  t - s["dev0"] if recording else -1, t, int(time.time() * 1000),
                                  f"{x:.5f}", f"{y:.5f}", f"{z:.5f}", *g, "button"])
            s["rows"] += 1

    # ► Bấm nút SOS trên bo (hoặc nút trên web): khối 20 s bắt đầu tính nhãn từ lúc này.
    def _confirm_locked(self, now, source):
        """Người làm báo đã bắt đầu tư thế: khối 20 s tính từ lúc này."""
        s = self.session
        if not s or s["state"] != "wait" or now - s["last_press"] < 1.5 or self.last_device_ms is None:
            return False
        s["state"], s["t_press"], s["dev0"], s["last_press"] = "rec", now, self.last_device_ms, now
        s["presses"].append({"block": s["index"], "source": source, "device_ms": self.last_device_ms})
        return True

    def confirm(self):
        with self.lock:
            ok = self._confirm_locked(time.monotonic(), "web")
        return {"ok": ok}

    def _current_activity(self):
        s = self.session
        if not s or s["state"] != "rec":
            return None
        return s["plan"][s["index"]]

    # ---------------------------------------------------------------- phiên thu
    # ★★★ KHU T1: BẮT ĐẦU PHIÊN THU DỮ LIỆU ★★★
    # Tạo mã phiên, kế hoạch tư thế (6 s hiệu chuẩn + các tư thế xáo ngẫu nhiên) và file CSV
    # du-lieu/tu-the-imu-nguc/<người>_<phiên>.csv. Tiếp theo: KHU T2.
    def start(self, payload):
        person = str(payload.get("person", "P01")).strip()
        if not SAFE_ID.match(person):
            raise ValueError("Mã người chỉ gồm chữ, số, _ hoặc -")
        rounds = max(1, min(10, int(payload.get("rounds", 2))))
        with self.lock:
            if self.session:
                raise ValueError("Đang có phiên chạy")
            sid = "S" + datetime.now().strftime("%Y%m%d-%H%M%S")
            self.data_dir.mkdir(parents=True, exist_ok=True)
            path = self.data_dir / f"{person}_{sid}.csv"
            handle = path.open("x", encoding="utf-8", newline="")
            writer = csv.writer(handle)
            writer.writerow(CSV_COLUMNS + ["confirm"])
            self.session = {"person": person, "id": sid, "plan": ["calib"] + make_plan(rounds), "path": path,
                            "handle": handle, "writer": writer, "rows": 0, "index": 0, "state": "wait",
                            "dev0": 0, "t_press": 0.0, "last_press": -10.0, "presses": [],
                            "ev0": len(self.events), "calib_rows": [], "calibration": None, "problem": ""}
        return {"ok": True, "session": sid}

    # ► Đóng file CSV và ghi file .json mô tả phiên.
    def _finish_locked(self, reason):
        s = self.session
        if not s:
            return
        s["handle"].close()
        done = min(len(s["plan"]), s["index"])
        meta = {"person": s["person"], "session": s["id"], "plan": s["plan"], "block_ms": BLOCK_MS,
                "confirm_mode": "button: block starts at the board SOS tap (or web fallback)",
                "rows": s["rows"], "end_reason": reason, "blocks_done": done, "presses": s["presses"],
                "calibration": s["calibration"], "gyro_range_dps": 1000,
                "firmware_lines": list(self.events)[s["ev0"]:]}
        s["path"].with_suffix(".json").write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
        self.last_session = {"file": str(s["path"]), "rows": s["rows"], "reason": reason, "blocks_done": done,
                             "total": len(s["plan"])}
        self.session = None

    def stop(self):
        with self.lock:
            self._finish_locked("dừng tay")
        return {"ok": True}

    # ---------------------------------------------------------------- trạng thái
    # ► Dự đoán tư thế cho 5 s gần nhất (nếu có --model), chỉ để xem trên web.
    def _live_prediction(self, samples):
        if not samples:
            return None
        last = samples[-1][0]
        start = last - WINDOW_MS + 1
        result = extract_features([IMUSample(t, x, y, z) for t, x, y, z, *_ in samples if t >= start], start)
        if not result.valid:
            return {"label": None, "reason": result.reason}
        if self.model is None:
            return {"label": None, "reason": "chưa nạp model (--model)"}
        features = result.features
        if self.feature_kind == "upright":
            if not self.last_calibration:
                return {"label": None, "reason": "cần hiệu chỉnh đứng yên trước"}
            features = upright_features(features, self.last_calibration["up"])
        proba = self.model.predict_proba([features])[0]
        i = int(proba.argmax())
        key = str(self.model.classes_[i])
        return {"label": key, "title": ACTIVITIES.get(key, (None, key))[1], "score": float(proba[i])}

    def state(self):
        now = time.monotonic()
        with self.lock:
            samples = list(self.recent)
            events = self.events[-8:]
            fires = list(self.rule_fires)[-8:]
            s = self.session
            sess = None
            if s:
                key = s["plan"][s["index"]]
                nxt = s["plan"][s["index"] + 1] if s["index"] + 1 < len(s["plan"]) else None
                rec = s["state"] == "rec"
                sess = {"id": s["id"], "file": str(s["path"]), "rows": s["rows"], "index": s["index"],
                        "total": len(s["plan"]), "block_ms": CALIB_MS if key == "calib" else BLOCK_MS,
                        "state": s["state"], "problem": s["problem"],
                        "in_block_ms": int((now - s["t_press"]) * 1000) if rec else 0,
                        "activity": key, "title": PROMPTS[key][1], "instruction": PROMPTS[key][2],
                        "next": PROMPTS[nxt][1] if nxt else None}
        rate = sum(1 for p in samples if now - p[4] <= 2.0) / 2.0
        norms = [round((x * x + y * y + z * z) ** 0.5, 3) for _, x, y, z, pc, _ in samples[::2] if now - pc <= 10.0]
        tail = [p for p in samples if now - p[4] <= 2.0]
        cal = self.last_calibration
        gyro_max = max((sum(v * v for v in p[5]) ** 0.5 for p in tail if p[5]), default=None)
        tilt = None
        if cal and len(tail) >= 25:
            last = tail[-25:]
            tilt = round(angle_deg([sum(p[i] for p in last) / 25 for i in (1, 2, 3)], cal["up"]))
        return {"port": self.port_state, "rate_hz": rate, "last_snap": self.last_snap, "events": events,
                "rule_fires": fires, "session": sess, "last_session": self.last_session, "norms": norms,
                "live": self._live_prediction(samples), "model": self.model_name,
                "gyro_max": None if gyro_max is None else round(gyro_max), "tilt": tilt, "calibration": cal}


def make_handler(collector: Collector, origin: str):
    page = Path(__file__).with_name("chest_fall_collect.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body, kind="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind + "; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path == "/":
                return self._send(200, page, "text/html")
            if self.path == "/api/state":
                return self._send(200, collector.state())
            self._send(404, {"error": "not found"})

        def do_POST(self):
            if self.headers.get("Origin") not in (None, origin, origin.replace("127.0.0.1", "localhost")):
                return self._send(403, {"error": "origin"})
            try:
                length = min(int(self.headers.get("Content-Length", 0)), 4096)
                payload = json.loads(self.rfile.read(length) or b"{}")
                if self.path == "/api/start":
                    return self._send(200, collector.start(payload))
                if self.path == "/api/stop":
                    return self._send(200, collector.stop())
                if self.path == "/api/confirm":
                    return self._send(200, collector.confirm())
            except (ValueError, OSError) as exc:
                return self._send(400, {"error": str(exc)})
            self._send(404, {"error": "not found"})

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--serial", help="COM port (default: first USB VID 239A)")
    ap.add_argument("--model", type=Path, help="Trusted local .joblib from train_chest_fall.py")
    args = ap.parse_args()
    origin = f"http://127.0.0.1:{args.port}"
    server = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(Collector(args.serial, args.model), origin))
    print(f"Open {origin}  (Ctrl+C to quit)", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
