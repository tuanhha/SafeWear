# ========================================================================
# TỔNG QUAN: phần dùng chung cho thu dữ liệu và huấn luyện
# Danh sách 12 tư thế và nhãn gộp, kế hoạch xáo ngẫu nhiên, luật ngưỡng cũ của firmware
# (để so sánh), đọc CSV thành các khối, cắt cửa sổ, tính đặc trưng, vector thẳng đứng.
# ========================================================================
from __future__ import annotations

from collections import defaultdict
import csv
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import random
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "server"))
from safewear.ml import IMUSample, WINDOW_MS, extract_features  # noqa: E402

BLOCK_MS = 20000
FALL_CUE_MS = 5000          # web hiện "NGÃ" sau từng này thời gian kể từ đầu khối ngã
LSB_PER_G = 4096.0          # MPU6050 ±8 g, stream thô của firmware
CSV_COLUMNS = ["person_id", "session_id", "label", "activity", "block", "block_ms",
               "timestamp_ms", "pc_ms", "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps"]
LSB_PER_DPS = 32.8          # MPU6050 ±1000 độ/s; firmware cũ không có cột con quay
IMPACT_LIKE = ("run", "jump", "sit_hard", "lie_fast", "stumble", "fall")
CALIB_MS = 6000             # đứng yên, bước đầu tiên của phiên; không bao giờ dùng để train
CALIB = ("", "HIỆU CHỈNH – ĐỨNG YÊN", "Đứng thẳng, không cử động đến hết đếm ngược.")

# khóa: (nhãn schema-1, tên tiếng Việt, hướng dẫn). Mô hình học chính khóa tư thế;
# nhãn schema-1 giữ lại để server gộp lớp.
ACTIVITIES = {
    "stand": ("rest", "ĐỨNG YÊN", "Đứng thẳng, thả lỏng, không đi lại."),
    "walk": ("walking", "ĐI LẠI", "Đi bộ bình thường quanh phòng."),
    "run": ("running", "CHẠY NHANH", "Chạy nhanh tại chỗ hoặc quanh phòng."),
    "sit": ("rest", "NGỒI", "Ngồi xuống ghế và ngồi đó."),
    "lie": ("rest", "NẰM", "Tự nằm xuống đệm chậm rãi rồi nằm yên."),
    "sit_stand": ("other", "ĐỨNG LÊN - NGỒI XUỐNG", "Ngồi xuống ghế rồi đứng lên, lặp lại liên tục."),
    "bend": ("other", "CÚI GẬP NGƯỜI LẤY ĐỒ", "Cúi gập người nhặt vật dưới sàn rồi đứng thẳng, lặp lại."),
    "jump": ("other", "NHẢY", "Nhảy bật tại chỗ, lặp lại (vừa sức)."),
    "sit_hard": ("other", "NGỒI PHỊCH XUỐNG GHẾ", "Ngồi phịch xuống ghế chắc chắn, đứng lên, lặp lại (không quá mạnh)."),
    "lie_fast": ("other", "NẰM XUỐNG NHANH", "Chủ động nằm nhanh xuống đệm, dậy, lặp lại (không phải ngã)."),
    "stumble": ("other", "VẤP SUÝT NGÃ", "Bước hụt hoặc chúi người rồi tự giữ lại, không ngã, lặp lại."),
    "fall": ("fall", "NGÃ LIÊN TỤC xuống đệm",
             "Ngã xuống đệm, đứng dậy, ngã tiếp... lặp lại đến hết 20 s (đổi kiểu: trước, nghiêng, ngồi về sau)."),
}
NON_FALL = [k for k, v in ACTIVITIES.items() if v[0] != "fall"]


# ► Tạo thứ tự tư thế cho một phiên (mỗi vòng đủ 12 tư thế, xáo ngẫu nhiên).
def make_plan(rounds: int = 2, seed: int | None = None) -> list[str]:
    """Mỗi vòng: mỗi tư thế một lần, xáo ngẫu nhiên. Khối ngã không bao giờ đứng đầu
    và không ngay sau chạy/nhảy (đỉnh gia tốc của chúng giống va đập).
    """
    rng = random.Random(seed)
    plan: list[str] = []
    for _ in range(max(1, rounds)):
        while True:
            block = list(ACTIVITIES)
            rng.shuffle(block)
            seq = plan + block
            if seq[0] != "fall" and all(not (b == "fall" and a in IMPACT_LIKE)
                                        for a, b in zip(seq, seq[1:])):
                plan = seq
                break
    return plan


# ------------------------------------------------------------ luật ngã ngưỡng của firmware
# ► Luật ngưỡng cũ của firmware (rơi + va đập + nằm), chạy lại trên PC để so với ML.
class FallRule:
    """Chép từng dòng hàm sw_fall_update() của firmware (luật ngưỡng cũ) để so sánh với ML."""

    def __init__(self):
        self.phase = 0
        self.have_previous = False
        self.previous_norm = 0.0
        self.last_ms = 0
        self.low_since = self.impact_since = self.stable_since = 0

    def update(self, x: float, y: float, z: float, now: int) -> bool:
        n = math.sqrt(x * x + y * y + z * z)
        dt = now - self.last_ms
        if self.have_previous and (dt == 0 or dt > 60):
            self.phase = 0
        change = abs(n - self.previous_norm) if self.have_previous else 0.0
        self.previous_norm, self.last_ms, self.have_previous = n, now, True
        if self.phase == 0:
            if n < 0.55:
                self.phase, self.low_since = 1, now
        elif self.phase == 1:
            if now - self.low_since > 800:
                self.phase = 0
            elif now - self.low_since >= 60 and n > 2.2:
                self.phase, self.impact_since, self.stable_since = 2, now, 0
        else:
            if now - self.impact_since > 3500:
                self.phase = 0
                return False
            tilt = math.degrees(math.atan2(math.sqrt(x * x + y * y), z)) if n > 0 else 0.0
            stable = 0.7 <= n <= 1.3 and tilt >= 60.0 and change < 0.15
            if not stable:
                self.stable_since = 0
            elif not self.stable_since:
                self.stable_since = now
            elif now - self.stable_since >= 1500:
                self.phase = 0
                return True
        return False


# ------------------------------------------------------------ đọc dữ liệu
@dataclass
class Block:
    person: str
    session: str
    index: int
    activity: str
    samples: list[IMUSample]   # thời gian theo bo
    block_ms: list[int]        # ms tính từ đầu khối, cho từng mẫu
    confirm: str = "timer"     # "button": khối bắt đầu khi người làm bấm nút trên bo
    gyro: list = field(default_factory=list)   # (gx, gy, gz) độ/s hoặc None, cho từng mẫu
    calibration: dict | None = None            # {'up': [x,y,z], 'gyro_bias': [x,y,z]} lấy từ file json của phiên

    # Khối bắt đầu bằng nút: người làm đã đang làm tư thế, nên chỉ bỏ 1 s lúc rút tay khỏi nút;
    # khối hẹn giờ (phiên cũ) có thể trễ khoảng 10 s.
    BUTTON_TRIM_MS = 1500

    @property
    def label(self) -> str:
        return self.activity


# ► Đọc các file CSV thành danh sách khối (mỗi khối = một tư thế 20 s).
def read_sessions(paths: list[Path]) -> list[Block]:
    groups: dict[tuple[str, str, int], Block] = {}
    for path in paths:
        sidecar = path.with_suffix(".json")
        calibration = json.loads(sidecar.read_text(encoding="utf-8")).get("calibration") if sidecar.exists() else None
        with path.open("r", encoding="utf-8-sig", newline="") as handle:
            for row in csv.DictReader(handle):
                if row["activity"] not in ACTIVITIES:
                    continue
                key = (row["person_id"], row["session_id"], int(row["block"]))
                block = groups.get(key)
                if block is None:
                    block = groups[key] = Block(*key, row["activity"], [], [],
                                                row.get("confirm") or "timer", [], calibration)
                block.samples.append(IMUSample(int(row["timestamp_ms"]), float(row["ax_g"]),
                                               float(row["ay_g"]), float(row["az_g"])))
                block.block_ms.append(int(row["block_ms"]))
                block.gyro.append(tuple(float(row[k]) for k in ("gx_dps", "gy_dps", "gz_dps"))
                                  if row.get("gx_dps") else None)
    return [groups[k] for k in sorted(groups)]


def norm(s: IMUSample) -> float:
    return math.sqrt(s.ax_g ** 2 + s.ay_g ** 2 + s.az_g ** 2)


# ► Tính 10 đặc trưng cho một cửa sổ 5 s (gọi extract_features của server).
def window_features(samples: list[IMUSample], start: int):
    chosen = [s for s in samples if start <= s.timestamp_ms < start + WINDOW_MS]
    return extract_features(chosen, start)


UPRIGHT_FEATURES = ("mean_vertical_g", "mean_horizontal_g", "mean_tilt_deg", "norm_std_mg", "norm_min_mg",
                    "norm_max_mg", "norm_rms_mg", "jerk_max_gps_x10", "tail_norm_std_mg")


# ★★★ KHU T4: ĐỔI SANG PHƯƠNG ĐỨNG (9 ĐẶC TRƯNG CỦA MÔ HÌNH NGÃ) ★★★
# Dùng vector thẳng đứng của phiên: gia tốc dọc, ngang, góc nghiêng + 6 đặc trưng độ lớn.
# Giống hệt phần cuối mlEvaluate trên bo (KHU N4).
def upright_features(f, up):
    """Đặc trưng không phụ thuộc cách lắp, tính từ 10 đặc trưng schema-1 và vector thẳng đứng
    của phiên. Không cần gì ngoài gói LoRa sẵn có. Bỏ khoảng nghiêng schema-1 vì nó coi Z hướng lên.
    """
    n = math.sqrt(sum(v * v for v in up))
    mean = [v / 1000 for v in f[:3]]
    v = sum(a * b for a, b in zip(mean, up)) / n
    h = math.sqrt(max(0.0, sum(a * a for a in mean) - v * v))
    return [v, h, math.degrees(math.atan2(h, v)), *f[3:8], f[9]]


# ► Lấy vector thẳng đứng của từng phiên (từ bước hiệu chuẩn hoặc các khối đứng).
def session_up(blocks: list[Block]) -> dict:
    """(người, phiên) -> vector thẳng đứng: lấy từ bước hiệu chuẩn; phiên cũ thì lấy trung bình
    các khối đứng sau giây thứ 10. None nếu không có cả hai.
    """
    out, stand = {}, defaultdict(list)
    for b in blocks:
        key = (b.person, b.session)
        out.setdefault(key, None)
        if b.calibration:
            out[key] = b.calibration["up"]
        elif b.activity == "stand":
            stand[key] += [s for s, m in zip(b.samples, b.block_ms) if m > 10000]
    for key, ss in stand.items():
        if out[key] is None and ss:
            out[key] = [sum(getattr(s, k) for s in ss) / len(ss) for k in ("ax_g", "ay_g", "az_g")]
    return out


GYRO_FEATURES = ("gyro_max", "gyro_mean", "gyro_std", "tilt_start", "tilt_end", "tilt_max", "tilt_range")


def angle_deg(a, b) -> float:
    na, nb = math.sqrt(sum(v * v for v in a)), math.sqrt(sum(v * v for v in b))
    if not na or not nb:
        return 0.0
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b)) / (na * nb)))))


def gyro_tilt_features(block: Block, start: int):
    """Đặc trưng con quay cho một cửa sổ, hoặc None nếu thiếu con quay/hiệu chuẩn. Góc nghiêng so với
    vector thẳng đứng đo đầu phiên, tính trên gia tốc trung bình 0,5 s nên chỉ gần đúng khi người đang tăng tốc.
    """
    cal = block.calibration
    rows = [(s, g) for s, g in zip(block.samples, block.gyro) if start <= s.timestamp_ms < start + WINDOW_MS]
    if not cal or len(rows) < 50 or any(g is None for _, g in rows):
        return None
    w = [math.sqrt(sum((v - b) ** 2 for v, b in zip(g, cal["gyro_bias"]))) for _, g in rows]
    mean = sum(w) / len(w)
    tilt = []
    for i in range(0, len(rows) - 24, 25):
        part = [s for s, _ in rows[i:i + 25]]
        tilt.append(angle_deg([sum(getattr(s, k) for s in part) / 25 for k in ("ax_g", "ay_g", "az_g")], cal["up"]))
    return [max(w), mean, math.sqrt(sum((v - mean) ** 2 for v in w) / len(w)),
            tilt[0], tilt[-1], max(tilt), max(tilt) - min(tilt)]


# ► Tìm các cú va đập (|a| >= 1,8 g) trong khối ngã.
def find_impacts(block: Block, min_g: float = 1.8, after_ms: int = 2000, gap_ms: int = 1500):
    """Thời điểm các đỉnh |a| >= min_g tách biệt (ngã lặp lại), cách nhau >= gap_ms."""
    peaks = []
    for s, b in sorted(zip(block.samples, block.block_ms), key=lambda p: -norm(p[0])):
        if b < after_ms or norm(s) < min_g:
            continue
        if all(abs(s.timestamp_ms - t) >= gap_ms for t in peaks):
            peaks.append(s.timestamp_ms)
    return sorted(peaks)


# ★★★ KHU T3: CẮT CỬA SỔ 5 S VÀ TÍNH ĐẶC TRƯNG ★★★
# Mỗi khối 20 s cắt thành cửa sổ 5 s trượt 1 s, tính 10 đặc trưng (cùng công thức với bo, KHU N3).
# Khối ngã: lấy cửa sổ quanh từng cú va đập. Tiếp theo: KHU T4.
def block_windows(block: Block, trim_ms: int = 10000, stride_ms: int = 1000):
    """Trả về (danh sách đặc trưng, thông tin).

    Không ngã: cửa sổ 5 s bắt đầu từ trim_ms trở đi (bỏ đoạn đổi tư thế trễ);
    khối bắt đầu bằng nút chỉ bỏ BUTTON_TRIM_MS.
    Ngã: với mỗi cú va đập tìm được, lấy các cửa sổ đặt va đập ở giây 1..4 của cửa sổ
    (trên firmware, vị trí cửa sổ so với cú ngã là ngẫu nhiên).
    """
    out, info = [], {"skipped": defaultdict(int), "impacts_ms": [], "extra": []}  # thêm: song song với out
    if not block.samples:
        return out, info
    t0 = block.samples[0].timestamp_ms - block.block_ms[0]  # thời gian bo lúc bắt đầu khối
    last = block.samples[-1].timestamp_ms
    if block.label == "fall":
        impacts = find_impacts(block, after_ms=300 if block.confirm == "button" else 2000)
        info["impacts_ms"] = [t - t0 for t in impacts]
        if not impacts:
            info["skipped"]["no_impact"] += 1
        starts = sorted({st for t in impacts for st in range(t - 4000, t - 1000 + 1, 500)})
    else:
        trim = Block.BUTTON_TRIM_MS if block.confirm == "button" else trim_ms
        starts = range(t0 + trim, last - WINDOW_MS + 2, stride_ms)
    for start in starts:
        result = window_features(block.samples, start)
        if result.valid:
            out.append(result.features)
            info["extra"].append(gyro_tilt_features(block, start))
        else:
            info["skipped"][result.reason] += 1
    return out, info


def run_fall_rule(block: Block) -> list[int]:
    """Mốc ms trong khối mà luật firmware sẽ báo FALL_SUSPECT."""
    rule, fired = FallRule(), []
    t0 = block.samples[0].timestamp_ms - block.block_ms[0] if block.samples else 0
    for s in block.samples:
        if rule.update(s.ax_g, s.ay_g, s.az_g, s.timestamp_ms):
            fired.append(s.timestamp_ms - t0)
    return fired
