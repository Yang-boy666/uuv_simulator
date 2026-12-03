#!/usr/bin/env python3
"""Each run uses a new ROS domain/process group and frozen VIO parameters."""
import argparse
import hashlib
import json
import os
import subprocess
from pathlib import Path
from capture_all import stop

ROOT = Path(__file__).resolve().parent


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--datasets", type=Path, nargs="+", required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument(
        "--methods", nargs="+", default=["raw", "clahe", "mobileie", "adaptive"]
    )
    p.add_argument("--rate", type=float, default=0.6)
    p.add_argument("--domain", type=int, default=93)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    source = ROOT.parents[1] / "src/project3_sensors/config/svin_pipeline_sim.yaml"
    config = source.read_text().replace(
        'histogramMethod: "CLAHE"', 'histogramMethod: "NONE"'
    )
    binary = Path("/home/zhuchao/svin_ws/install/okvis_ros/lib/okvis_ros/okvis_node")
    binary_hash = hashlib.sha256(binary.read_bytes()).hexdigest()
    for dataset in a.datasets:
        for method in a.methods:
            dest = a.output / dataset.name / method
            dest.mkdir(parents=True, exist_ok=False)
            cfg = dest / "svin.yaml"
            cfg.write_text(config)
            input_manifest = json.loads(
                (dataset / "prepared/manifest.json").read_text()
            )
            (dest / "run.json").write_text(
                json.dumps(
                    {
                        "dataset": str(dataset.resolve()),
                        "method": method,
                        "svin_config_sha256": hashlib.sha256(
                            config.encode()
                        ).hexdigest(),
                        "rate": a.rate,
                        "internal_histogram": "NONE",
                        "okvis_binary_sha256": binary_hash,
                        "prepared_input_manifest": input_manifest,
                    },
                    indent=2,
                )
            )
            env = os.environ.copy()
            env.update(
                ROS_DOMAIN_ID=str(a.domain),
                ROS_LOG_DIR=str(dest / "ros_logs"),
                OMP_NUM_THREADS="2",
                OPENBLAS_NUM_THREADS="2",
            )
            processes = []
            logs = []
            try:
                for executable, extra in [
                    (
                        "stereo_sync",
                        [
                            "-p",
                            "left_img_topic:=/camera/left/image_raw",
                            "-p",
                            "right_img_topic:=/camera/right/image_raw",
                            "-p",
                            "compressed:=false",
                        ],
                    ),
                    (
                        "okvis_node",
                        [
                            "-p",
                            "mesh_file:=firefly.dae",
                            "-r",
                            "camera0:=/cam0/image_raw",
                            "-r",
                            "camera1:=/cam1/image_raw",
                            "-r",
                            "imu:=/imu/data_raw",
                        ],
                    ),
                ]:
                    log = (dest / (executable + ".log")).open("w")
                    logs.append(log)
                    cmd = [
                        "ros2",
                        "run",
                        "okvis_ros",
                        executable,
                        "--ros-args",
                        "-p",
                        "use_sim_time:=true",
                        "-p",
                        f"config_filename:={cfg}",
                        *extra,
                    ]
                    processes.append(
                        subprocess.Popen(
                            cmd,
                            env=env,
                            stdout=log,
                            stderr=subprocess.STDOUT,
                            start_new_session=True,
                        )
                    )
                print(f"RUN {dataset.name} / {method}", flush=True)
                with (dest / "replay.log").open("w") as log:
                    replay = subprocess.run(
                        [
                            "/usr/bin/python3",
                            str(ROOT / "replay.py"),
                            "--dataset",
                            str(dataset),
                            "--output",
                            str(dest),
                            "--method",
                            method,
                            "--rate",
                            str(a.rate),
                        ],
                        env=env,
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        timeout=240,
                    )
                status = {
                    "replay_exit": replay.returncode,
                    "estimator_exits_before_stop": [proc.poll() for proc in processes],
                }
                (dest / "status.json").write_text(json.dumps(status, indent=2))
                print(status, flush=True)
            except Exception as error:
                (dest / "status.json").write_text(
                    json.dumps({"replay_exit": -1, "error": repr(error)}, indent=2)
                )
                raise
            finally:
                for proc in reversed(processes):
                    stop(proc)
                for log in logs:
                    log.close()


if __name__ == "__main__":
    main()
