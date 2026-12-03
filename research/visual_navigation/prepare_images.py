#!/usr/bin/env python3
"""Cache lossless enhanced pairs so estimator comparisons use identical timing."""
import argparse
import csv
import hashlib
import json
import sqlite3
import sys
from pathlib import Path
import cv2

for p in [
    "/opt/ros/humble/local/lib/python3.10/dist-packages",
    "/opt/ros/humble/lib/python3.10/site-packages",
]:
    if p not in sys.path:
        sys.path.insert(0, p)
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from frontend import Frontend, rgb


def prepare(dataset):
    dest = dataset / "prepared"
    dest.mkdir(exist_ok=False)
    frontend_source = Path(__file__).with_name("frontend.py").read_bytes()
    (dest / "frontend_snapshot.py").write_bytes(frontend_source)
    frontend_hash = hashlib.sha256(frontend_source).hexdigest()
    source = next((dataset / "bag").glob("*.db3"))
    db = sqlite3.connect(f"file:{source}?mode=ro", uri=True)
    topics = dict(db.execute("SELECT id,name FROM topics"))
    camera_ids = [i for i, t in topics.items() if "/image_raw" in t]
    result = sqlite3.connect(dest / "images.db3")
    result.execute(
        "CREATE TABLE images (method TEXT, timestamp INTEGER, side TEXT, png BLOB, PRIMARY KEY(method,timestamp,side))"
    )
    model = Frontend()
    waiting = {}
    pairs = 0
    metrics = (dest / "frontend.csv").open("w", newline="")
    writer = None
    for topic_id, timestamp, data in db.execute(
        "SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN (?,?) ORDER BY timestamp,id",
        camera_ids,
    ):
        message = deserialize_message(data, Image)
        key = message.header.stamp.sec * 10 ** 9 + message.header.stamp.nanosec
        side = "left" if "/left/" in topics[topic_id] else "right"
        waiting.setdefault(key, {})[side] = rgb(message)
        if len(waiting[key]) < 2:
            continue
        pair = waiting.pop(key)
        outputs, quality, times = model.all_methods([pair["left"], pair["right"]])
        for method, images in outputs.items():
            row = {
                "timestamp_ns": key,
                "method": method,
                "selected": quality[method].get("selected", method),
                "compute_ms": times[method],
                **{k: v for k, v in quality[method].items() if k != "selected"},
            }
            if writer is None:
                writer = csv.DictWriter(metrics, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            if method != "raw":
                for side, im in zip(["left", "right"], images):
                    ok, png = cv2.imencode(".png", cv2.cvtColor(im, cv2.COLOR_RGB2BGR))
                    assert ok
                    result.execute(
                        "INSERT INTO images VALUES (?,?,?,?)",
                        (method, key, side, png.tobytes()),
                    )
            if pairs in (30, 150, 300):
                cv2.imwrite(
                    str(dest / f"frame_{pairs:04d}_{method}.png"),
                    cv2.cvtColor(images[0], cv2.COLOR_RGB2BGR),
                )
        pairs += 1
        if pairs % 50 == 0:
            result.commit()
            metrics.flush()
            print(f"{dataset.name}: {pairs} pairs", flush=True)
    result.commit()
    result.close()
    db.close()
    metrics.close()
    manifest = {
        "pairs": pairs,
        "unmatched_timestamps": len(waiting),
        "input_sha256": hashlib.file_digest(source.open("rb"), "sha256").hexdigest()
        if sys.version_info >= (3, 11)
        else sha(source),
        "frontend_sha256": frontend_hash,
        "weights_sha256": sha(
            Path("/home/zhuchao/tools/MobileIE/pretrain/uieb_best_slim.pkl")
        ),
        "evaluation_mode": "offline preprocessed replay, not real-time latency validation",
    }
    (dest / "manifest.json").write_text(json.dumps(manifest, indent=2))


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("datasets", type=Path, nargs="+")
    a = p.parse_args()
    for dataset in a.datasets:
        prepare(dataset)
