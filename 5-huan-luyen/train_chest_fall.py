# ========================================================================
# TỔNG QUAN: đánh giá và lưu mô hình ngã/tư thế trên PC
# Kiểm tra chéo chừa từng phiên (không để cửa sổ của cùng phiên vừa ở train vừa ở test),
# so sánh với luật ngưỡng cũ, ghi báo cáo .report.json (có trong du-lieu/mo-hinh/).
# Chạy: python 5-huan-luyen/train_chest_fall.py --data du-lieu/tu-the-imu-nguc --output m.joblib
# ========================================================================
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from chest_fall_ml import (UPRIGHT_FEATURES, FallRule, block_windows, read_sessions, session_up,  # noqa: E402
                           upright_features)
from safewear.ml import schema_metadata  # noqa: E402


# ► Chạy luật ngưỡng cũ liên tục và gán mỗi lần báo cho khối tư thế tương ứng.
def firmware_rule_by_block(blocks):
    """Chạy luật ngưỡng liên tục theo từng phiên (như firmware) và gán mỗi FALL_SUSPECT
    cho khối chứa thời điểm PC của nó.
    """
    fires = defaultdict(list)
    sessions = defaultdict(list)
    for b in blocks:
        sessions[(b.person, b.session)].append(b)
    for items in sessions.values():
        rule = FallRule()
        for b in sorted(items, key=lambda x: x.index):
            t0 = b.samples[0].timestamp_ms - b.block_ms[0]
            for s in b.samples:
                if rule.update(s.ax_g, s.ay_g, s.az_g, s.timestamp_ms):
                    fires[(b.person, b.session, b.index)].append(s.timestamp_ms - t0)
    return fires


# ► Tính precision/recall/F1 và ma trận nhầm lẫn.
def metrics(truth, pred, labels):
    from sklearn.metrics import classification_report, confusion_matrix
    return {"class_order": labels,
            "confusion_matrix": confusion_matrix(truth, pred, labels=labels).tolist(),
            "per_class": classification_report(truth, pred, labels=labels, output_dict=True, zero_division=0)}


# ★★★ KHU T8: ĐÁNH GIÁ: ML SO VỚI LUẬT NGƯỠNG CŨ ★★★
# Kiểm tra chéo chừa từng phiên (GroupKFold theo phiên), ra ma trận nhầm lẫn,
# mức cửa sổ và mức khối; chạy luật ngưỡng cũ trên cùng dữ liệu để so sánh.
def evaluate(blocks, trim_ms=10000, trees=200, max_depth=10, feature_kind="schema1"):
    """Trả về (báo cáo, X, y, tham số). Hàm thuần: không ghi gì ra đĩa."""
    import numpy as np
    from sklearn.ensemble import RandomForestClassifier
    from sklearn.model_selection import GroupKFold

    X, y, groups, block_of, extra = [], [], [], [], []
    skipped, impacts = Counter(), []
    ups = session_up(blocks)
    if feature_kind == "upright":   # phiên không có vector thẳng đứng thì không dùng được
        blocks = [b for b in blocks if ups[(b.person, b.session)]]
    for b in blocks:
        feats, info = block_windows(b, trim_ms=trim_ms)
        if feature_kind == "upright":
            feats = [upright_features(f, ups[(b.person, b.session)]) for f in feats]
        skipped.update(info["skipped"])
        if b.label == "fall":
            impacts.append({"session": b.session, "block": b.index, "activity": b.activity,
                            "impacts_ms_in_block": info["impacts_ms"]})
        extra.extend(info["extra"])
        for f in feats:
            X.append(f); y.append(b.label); groups.append(f"{b.person}/{b.session}")
            block_of.append((b.person, b.session, b.index))
    sessions = sorted({f"{b.person}/{b.session}" for b in blocks})
    report = {"sessions": sessions, "blocks": len(blocks), "windows": len(X),
              "windows_per_label": dict(Counter(y)), "skipped_windows": dict(skipped),
              "fall_impacts": impacts}

    fires = firmware_rule_by_block(blocks)
    fw = {"fall_blocks": 0, "detected": 0, "nonfall_blocks": 0, "false_alarm": 0,
          "false_alarm_activities": Counter(), "missed": []}
    for b in blocks:
        hit = bool(fires.get((b.person, b.session, b.index)))
        if b.label == "fall":
            fw["fall_blocks"] += 1; fw["detected"] += hit
            if not hit:
                fw["missed"].append(f"{b.session}#{b.index} {b.activity}")
        else:
            fw["nonfall_blocks"] += 1
            if hit:
                fw["false_alarm"] += 1; fw["false_alarm_activities"][b.activity] += 1
    fw["false_alarm_activities"] = dict(fw["false_alarm_activities"])
    report["firmware_rule"] = fw

    params = {"n_estimators": trees, "max_depth": max_depth, "class_weight": "balanced",
              "random_state": 42, "n_jobs": 1}
    width, dtype = (len(UPRIGHT_FEATURES), float) if feature_kind == "upright" else (10, np.int16)
    Xa, ya = np.asarray(X, dtype=dtype).reshape(-1, width), np.asarray(y)
    used_sessions = sorted(set(groups))
    if len(used_sessions) < 2 or len(set(y)) < 2:
        report["ml"] = "Cần ít nhất 2 phiên có dữ liệu và 2 lớp để kiểm tra chéo theo phiên."
        return report, Xa, ya, params
    ga = np.asarray(groups)
    labels = sorted(set(y))
    pred = np.empty_like(ya)
    for tr, te in GroupKFold(n_splits=min(5, len(used_sessions))).split(Xa, ya, ga):
        pred[te] = RandomForestClassifier(**params).fit(Xa[tr], ya[tr]).predict(Xa[te])
    yb = np.where(ya == "fall", "fall", "not_fall").tolist()
    pb = np.where(pred == "fall", "fall", "not_fall").tolist()
    per_block = defaultdict(list)
    for key, p in zip(block_of, pred.tolist()):
        per_block[key].append(p)
    lab = {(b.person, b.session, b.index): b for b in blocks}
    mb = {"fall_blocks": 0, "detected": 0, "nonfall_blocks": 0, "false_alarm": 0,
          "false_alarm_activities": Counter()}
    for key, ps in per_block.items():
        b = lab[key]
        if b.label == "fall":
            mb["fall_blocks"] += 1; mb["detected"] += "fall" in ps
        else:
            mb["nonfall_blocks"] += 1
            if "fall" in ps:
                mb["false_alarm"] += 1; mb["false_alarm_activities"][b.activity] += 1
    mb["false_alarm_activities"] = dict(mb["false_alarm_activities"])
    report["ml"] = {"validation": "GroupKFold theo phiên (leave-session-out)", "params": params,
                    "multiclass": metrics(ya.tolist(), pred.tolist(), labels),
                    "fall_vs_not": metrics(yb, pb, ["fall", "not_fall"]), "block_level": mb}
    # Cùng cửa sổ, cùng cách chia: chỉ đặc trưng schema-1 so với schema-1 + con quay/nghiêng.
    keep = np.asarray([e is not None for e in extra])
    if keep.any() and len(set(ga[keep])) >= 2 and len(set(ya[keep])) >= 2:
        Xg, yg, gg = Xa[keep], ya[keep], ga[keep]
        Xe = np.hstack([Xg, np.asarray([e for e in extra if e is not None], dtype=float)])
        compare = {}
        for name, data in (("accel_only", Xg), ("accel_gyro_tilt", Xe)):
            p = np.empty_like(yg)
            for tr, te in GroupKFold(n_splits=min(5, len(set(gg)))).split(data, yg, gg):
                p[te] = RandomForestClassifier(**params).fit(data[tr], yg[tr]).predict(data[te])
            compare[name] = metrics(yg.tolist(), p.tolist(), sorted(set(yg.tolist())))
        report["gyro_comparison"] = {"sessions": sorted(set(gg.tolist())), "windows": int(keep.sum()), **compare}
    else:
        report["gyro_comparison"] = "Cần ít nhất 2 phiên có gyro và hiệu chỉnh."
    return report, Xa, ya, params


# ► Train trên toàn bộ dữ liệu và lưu .joblib kèm thông tin nguồn dữ liệu.
def save_model(path: Path, X, y, params, sources: list[Path], people: list[str], report: dict,
               feature_kind="schema1"):
    import joblib
    import numpy as np
    import sklearn
    from sklearn.ensemble import RandomForestClassifier
    report_path = path.with_suffix(path.suffix + ".report.json")
    if path.exists() or report_path.exists():
        raise ValueError("Output exists; choose a new name")
    est = RandomForestClassifier(**params).fit(X, y)
    meta = {"bundle_version": 1, "model_type": "RandomForestClassifier", **schema_metadata(),
            "data_kind": "REAL",
            "training_data_sha256": hashlib.sha256(b"".join(p.read_bytes() for p in sources)).hexdigest(),
            "created_utc": datetime.now(timezone.utc).isoformat(),
            "class_labels": est.classes_.tolist(), "hyperparameters": params,
            "training_people": people, "holdout_people": [],
            "library_versions": {"python": platform.python_version(), "numpy": np.__version__,
                                 "scikit_learn": sklearn.__version__, "joblib": joblib.__version__},
            "validation_scope": "chest_session_cv_no_person_holdout",
            "training_record_count": int(len(y)), "source_files": [p.name for p in sources],
            "feature_kind": feature_kind,
            "model_feature_names": list(UPRIGHT_FEATURES) if feature_kind == "upright" else None,
            "label_kind": "chest_activity_keys (stand/walk/run/sit/lie/fall), not backend schema-1 labels"}
    path.parent.mkdir(parents=True, exist_ok=True)
    joblib.dump({"metadata": meta, "estimator": est}, path)
    report = {**report, "model": str(path), "metadata": meta}
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2, default=str), encoding="utf-8")


LIMITS = ["Một người/vài phiên: chưa chứng minh tổng quát cho người khác.",
          "Ngã mô phỏng xuống đệm, không phải tai nạn thật.",
          "Nhãn theo lời nhắc web, có thể lệch ~10 s; phần đầu mỗi khối bị bỏ."]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--data", type=Path, required=True, help="Folder or CSV from chest_fall_collect.py")
    ap.add_argument("--output", type=Path, help="New .joblib (never overwritten); omit to only evaluate")
    ap.add_argument("--trim-ms", type=int, default=10000, help="Ignore first ms of each non-fall block")
    ap.add_argument("--trees", type=int, default=200)
    ap.add_argument("--features", choices=["schema1", "upright"], default="upright",
                    help="upright = mount-independent, from the LoRa snapshot plus the session calibration")
    ap.add_argument("--max-depth", type=int, default=10)
    args = ap.parse_args()
    sys.stdout.reconfigure(encoding="utf-8")
    paths = sorted(args.data.glob("*.csv")) if args.data.is_dir() else [args.data]
    if not paths:
        ap.exit(2, "No CSV sessions found\n")
    blocks = read_sessions(paths)
    report, X, y, params = evaluate(blocks, args.trim_ms, args.trees, args.max_depth, args.features)
    report["feature_kind"] = args.features
    report["files"] = [p.name for p in paths]
    report["limits"] = LIMITS
    if args.output and len(set(y.tolist())) >= 2:
        try:
            save_model(args.output, X, y, params, paths, sorted({b.person for b in blocks}), report, args.features)
            report["model"] = str(args.output)
        except ValueError as exc:
            ap.exit(2, f"{exc}\n")
    print(json.dumps(report, ensure_ascii=False, indent=1, default=str))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
