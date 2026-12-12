# ========================================================================
# TỔNG QUAN: huấn luyện mô hình vận động cho server (chạy trên Pi)
# Đầu vào: một CSV có cột person_id, session_id, label, timestamp_ms, ax_g, ay_g, az_g.
# Đầu ra: file .joblib (server nạp bằng --model) và .report.json.
# Lần train 2026-12-12: train P01+P03, thử P04 -> đúng 87,7%; kiểm tra chéo theo người 60-67%.
# Mô hình chỉ để hiển thị, không tạo cảnh báo.
# ========================================================================
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import csv
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import sys
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "server"))
from safewear.ml import (IMUSample, LABELS, WINDOW_MS, extract_features,
                         schema_metadata, validate_metadata)

REQUIRED_COLUMNS = {"person_id", "session_id", "label", "timestamp_ms", "ax_g", "ay_g", "az_g"}


# ★★★ KHU T9: ĐỌC CSV CHO MÔ HÌNH VẬN ĐỘNG ★★★
# Gom mẫu thành cửa sổ 5 s không chồng nhau, bỏ cửa sổ có 2 nhãn hoặc thiếu mẫu,
# tính 10 đặc trưng (KHU S5a). Nhãn gộp: rest/walking/running/fall/other.
def read_csv_windows(path: Path) -> tuple[list[list[int]], list[str], list[str], list[dict], dict]:
    """Giữ người và phiên tách biệt, không nội suy, không đoán nhãn."""
    sessions: dict[tuple[str, str], list[tuple[IMUSample, str]]] = defaultdict(list)
    with path.open("r", encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        if not REQUIRED_COLUMNS <= set(reader.fieldnames or []):
            raise ValueError("CSV needs: " + ",".join(sorted(REQUIRED_COLUMNS)))
        for line, row in enumerate(reader, 2):
            try:
                person, session = row["person_id"].strip(), row["session_id"].strip()
                label = row["label"].strip().lower()
                if not person or not session or label not in LABELS:
                    raise ValueError("Missing person/session or unsupported label")
                timestamp = int(row["timestamp_ms"])
                if timestamp < 0:
                    raise ValueError("Negative timestamp")
                sample = IMUSample(timestamp, float(row["ax_g"]), float(row["ay_g"]), float(row["az_g"]))
                sessions[person, session].append((sample, label))
            except (ValueError, AttributeError, KeyError) as exc:
                raise ValueError(f"CSV line {line}: {exc}") from exc
    if not sessions:
        raise ValueError("CSV has no samples")
    X, y, people, records = [], [], [], []
    skipped = Counter()
    for (person, session), rows in sorted(sessions.items()):
        timestamps = [sample.timestamp_ms for sample, _ in rows]
        if any(b <= a for a, b in zip(timestamps, timestamps[1:])):
            raise ValueError(f"Session {person}/{session}: duplicate, reversed or reset timestamps; start a new session")
        buckets: dict[int, list[tuple[IMUSample, str]]] = defaultdict(list)
        for sample, label in rows:
            buckets[sample.timestamp_ms // WINDOW_MS].append((sample, label))
        for bucket, values in sorted(buckets.items()):
            labels = {label for _, label in values}
            if len(labels) != 1:
                skipped["mixed_labels"] += 1
                continue
            result = extract_features([sample for sample, _ in values], bucket * WINDOW_MS)
            if not result.valid:
                skipped[result.reason] += 1
                continue
            label = next(iter(labels))
            X.append(result.features)
            y.append(label)
            people.append(person)
            records.append({"person_id": person, "session_id": session,
                            "window_start_ms": bucket * WINDOW_MS, "label": label})
    if not X:
        raise ValueError(f"No valid, uniformly labelled 5-second windows: {dict(skipped)}")
    return X, y, people, records, {"valid_windows": len(X), "skipped_windows": dict(skipped),
                                 "sessions": len(sessions), "raw_samples": sum(map(len, sessions.values()))}


# ► Tách người làm bài thi (holdout), không bao giờ dùng để train.
def person_split(people: list[str], holdout_people: list[str] | None = None) -> tuple[list[int], list[int], list[str]]:
    unique = sorted(set(people))
    if len(unique) < 3:
        raise ValueError("Need at least 3 people: at least 2 for grouped training and 1 untouched holdout")
    holdout = sorted(set(holdout_people or [unique[-1]]))
    if not set(holdout) <= set(unique) or not holdout:
        raise ValueError("Unknown or empty holdout person list")
    train = [i for i, person in enumerate(people) if person not in holdout]
    test = [i for i, person in enumerate(people) if person in holdout]
    if len({people[i] for i in train}) < 2:
        raise ValueError("Need at least 2 training people after reserving holdout")
    return train, test, holdout


# ► Kiểm tra chéo theo người (GroupKFold): mỗi lượt chừa một người.
def grouped_folds(people: list[str], folds: int = 5):
    import numpy as np
    from sklearn.model_selection import GroupKFold
    count = min(folds, len(set(people)))
    if count < 2:
        raise ValueError("Need at least two training groups")
    yield from GroupKFold(n_splits=count).split(np.zeros(len(people)), groups=people)


def _metrics(truth, predictions, labels: list[str]) -> dict[str, Any]:
    from sklearn.metrics import classification_report, confusion_matrix
    return {"per_class": classification_report(truth, predictions, labels=labels,
                                               output_dict=True, zero_division=0),
            "confusion_matrix": confusion_matrix(truth, predictions, labels=labels).tolist(),
            "class_order": labels}


# ★★★ KHU T10: HUẤN LUYỆN MÔ HÌNH VẬN ĐỘNG (100 CÂY, SÂU 10) ★★★
# Chừa riêng 1 người làm bài thi (holdout), kiểm tra chéo theo người trên phần còn lại,
# train RandomForest rồi lưu .joblib + báo cáo. Server nạp file này ở KHU S5.
def train(input_path: Path, output_path: Path, *, data_kind: str,
          holdout_people: list[str] | None = None, trees: int = 100,
          max_depth: int = 10, folds: int = 5, seed: int = 42) -> dict[str, Any]:
    import joblib
    import numpy as np
    import sklearn
    from sklearn.ensemble import RandomForestClassifier
    if data_kind not in {"REAL", "SYNTHETIC"}:
        raise ValueError("data_kind must explicitly be REAL or SYNTHETIC")
    if trees < 1 or max_depth < 1 or folds < 2:
        raise ValueError("trees/max_depth must be positive; folds must be at least 2")
    if output_path.resolve() == input_path.resolve():
        raise ValueError("Output must not replace the raw CSV")
    report_path = output_path.with_suffix(output_path.suffix + ".report.json")
    if output_path.exists() or report_path.exists():
        raise ValueError("Output/report already exists; choose a new artifact name")
    X, y, people, records, loading = read_csv_windows(input_path)
    train_i, holdout_i, holdout = person_split(people, holdout_people)
    X, y, people = np.asarray(X, dtype=np.int16), np.asarray(y), np.asarray(people)
    labels = sorted(set(y.tolist()))
    train_labels = sorted(set(y[train_i].tolist()))
    if len(train_labels) < 2:
        raise ValueError("Training people must contain at least two classes")
    if set(labels) != set(train_labels):
        raise ValueError("Holdout contains a class absent from training people")
    params = {"n_estimators": trees, "max_depth": max_depth,
              "class_weight": "balanced", "random_state": seed, "n_jobs": 1}
    fold_reports = []
    for fold, (a, b) in enumerate(grouped_folds(people[train_i].tolist(), folds), 1):
        fit_i, val_i = np.asarray(train_i)[a], np.asarray(train_i)[b]
        estimator = RandomForestClassifier(**params).fit(X[fit_i], y[fit_i])
        fold_reports.append({"fold": fold,
                             "train_people": sorted(set(people[fit_i].tolist())),
                             "validation_people": sorted(set(people[val_i].tolist())),
                             **_metrics(y[val_i], estimator.predict(X[val_i]), labels)})
    # Cấu hình cố định, không chọn siêu tham số/ngưỡng dựa trên tập thử (holdout).
    estimator = RandomForestClassifier(**params).fit(X[train_i], y[train_i])
    report = {"loading": loading, "grouped_cv": fold_reports,
              "holdout_people": holdout, "training_people": sorted(set(people[train_i].tolist())),
              "holdout_windows": len(holdout_i), "training_windows": len(train_i),
              "holdout_metrics": _metrics(y[holdout_i], estimator.predict(X[holdout_i]), labels),
              "limits": ["Offline window classification, not event-level accident detection.",
                         "No real-time alarm latency, false alarms per hour, RF loss or worker safety validation.",
                         "Score is uncalibrated; tiny subject counts and simulated falls limit generalization.",
                         "REAL is a user declaration, not an independently verified provenance claim.",
                         "Do not tune this model or thresholds after reviewing the holdout results."]}
    metadata = {"bundle_version": 1, "model_type": "RandomForestClassifier",
                **schema_metadata(), "data_kind": data_kind,
                "training_data_sha256": hashlib.sha256(input_path.read_bytes()).hexdigest(),
                "created_utc": datetime.now(timezone.utc).isoformat(),
                "class_labels": estimator.classes_.tolist(), "hyperparameters": params,
                "training_people": report["training_people"], "holdout_people": holdout,
                "library_versions": {"python": platform.python_version(), "numpy": np.__version__,
                                     "scikit_learn": sklearn.__version__, "joblib": joblib.__version__},
                "validation_scope": "experimental_offline_person_holdout",
                "training_record_count": len(records)}
    validate_metadata(metadata)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    joblib.dump({"metadata": metadata, "estimator": estimator}, output_path)
    report["metadata"] = metadata
    report["artifact_sha256"] = hashlib.sha256(output_path.read_bytes()).hexdigest()
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, type=Path, help="Trusted local raw 50-Hz CSV")
    parser.add_argument("--output", required=True, type=Path, help="Local .joblib bundle; not a web upload")
    parser.add_argument("--data-kind", required=True, choices=["REAL", "SYNTHETIC"])
    parser.add_argument("--holdout-person", action="append", dest="holdout_people")
    parser.add_argument("--trees", type=int, default=100)
    parser.add_argument("--max-depth", type=int, default=10)
    parser.add_argument("--folds", type=int, default=5)
    args = parser.parse_args()
    try:
        report = train(args.input, args.output, data_kind=args.data_kind,
                       holdout_people=args.holdout_people, trees=args.trees,
                       max_depth=args.max_depth, folds=args.folds)
    except (ValueError, OSError, ImportError) as exc:
        parser.exit(2, f"Training stopped: {exc}\n")
    print(json.dumps({"model": str(args.output), "data_kind": args.data_kind,
                      "training_people": report["training_people"],
                      "holdout_people": report["holdout_people"],
                      "holdout_metrics": report["holdout_metrics"],
                      "limits": report["limits"]}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
