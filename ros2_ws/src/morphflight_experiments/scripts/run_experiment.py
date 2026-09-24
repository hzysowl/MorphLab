#!/usr/bin/env python3
"""Run a vector-pendulum experiment defined in YAML."""
import argparse
import time
import subprocess
import yaml
from pathlib import Path


def publish_command(thrust, tilt):
    cmd = [
        "ros2", "topic", "pub", "--once",
        "/morphflight/vector_pendulum/command",
        "morphflight_msgs/msg/ActuatorCommand",
        f"{{thrust_cmd: {thrust}, tilt_cmd: {tilt}}}",
    ]
    subprocess.run(cmd, check=True, capture_output=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--yaml", required=True, help="Path to experiment YAML")
    ap.add_argument("--no-record", action="store_true")
    args = ap.parse_args()

    cfg = yaml.safe_load(Path(args.yaml).read_text())
    print(f"[exp] name={cfg['name']}")
    print(f"[exp] duration={cfg['parameters']['duration_s']} s")

    seq = sorted(cfg["sequence"], key=lambda x: x[0])
    t0 = time.time()
    recorder = None

    if not args.no_record:
        out_dir = Path(cfg["record"]["output_dir"]).expanduser()
        out_dir.mkdir(parents=True, exist_ok=True)
        bag_path = out_dir / f"{cfg['name']}_bag"
        topics = cfg["record"]["topics"]
        recorder = subprocess.Popen(
            ["ros2", "bag", "record","-s","mcap", "-o", str(bag_path), "--all"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
        print(f"[exp] recording to {bag_path}")

    for (t, thrust, tilt) in seq:
        wait = t - (time.time() - t0)
        if wait > 0:
            time.sleep(wait)
        print(f"[exp] t={t:.2f}s  thrust={thrust}  tilt={tilt}")
        publish_command(thrust, tilt)

    # 等到 duration 结束
    remaining = cfg["parameters"]["duration_s"] - (time.time() - t0)
    if remaining > 0:
        time.sleep(remaining)

    if recorder:
        recorder.terminate()
        recorder.wait()
        print("[exp] recording stopped")
    print("[exp] done")


if __name__ == "__main__":
    main()
