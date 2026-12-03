#!/usr/bin/env python3
import argparse
import os
import signal
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=12)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--output", type=Path, required=True)
    p.add_argument(
        "--profiles",
        nargs="+",
        default=["normal", "low_light", "weak_texture", "combined"],
    )
    p.add_argument("--duration", type=float, default=50.0)
    p.add_argument("--seed", type=int, default=7)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    for i, profile in enumerate(a.profiles):
        dest = a.output / (profile + "_seed" + str(a.seed))
        if dest.exists():
            raise SystemExit(f"Refusing to overwrite {dest}")
        env = os.environ.copy()
        env.update(
            ROS_DOMAIN_ID=str(83 + i),
            IGN_PARTITION=f"uuv_research_{os.getpid()}_{profile}",
            ROS_LOG_DIR=str(a.output / ("ros_" + profile)),
        )
        env.update(
            __NV_PRIME_RENDER_OFFLOAD="1",
            __GLX_VENDOR_LIBRARY_NAME="nvidia",
            OMP_NUM_THREADS="2",
        )
        with (a.output / (profile + "_gazebo.log")).open("w") as log:
            proc = subprocess.Popen(
                [
                    "ros2",
                    "launch",
                    str(ROOT / "capture.launch.py"),
                    f"world:={ROOT}/worlds/{profile}.sdf",
                    f"seed:={a.seed}",
                ],
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            try:
                time.sleep(5)
                print(f"Capturing {profile}", flush=True)
                subprocess.run(
                    [
                        "/usr/bin/python3",
                        str(ROOT / "capture_dataset.py"),
                        "--output",
                        str(dest),
                        "--duration",
                        str(a.duration),
                        "--ros-args",
                        "-p",
                        "use_sim_time:=true",
                    ],
                    env=env,
                    check=True,
                    timeout=255,
                )
                print(f"Completed {profile}", flush=True)
            finally:
                stop(proc)


if __name__ == "__main__":
    main()
