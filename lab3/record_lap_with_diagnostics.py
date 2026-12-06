#!/usr/bin/env python3
"""Record the official Lab 3 lap and a separate bag of stop diagnostics. Ctrl-C finishes both."""
import argparse
from contextlib import ExitStack
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time

import yaml


def grading_bag(log, bags):
    # Humble's default SQLite writer logs the actual file it opened. This also
    # pairs the files without guessing a name from the wall clock.
    match = re.search(r"Opened database '([^'\n]+\.db3)'", log.read_text(errors="replace"))
    return (bags / match[1]).parent.resolve() if match else None


def topic_counts(bag):
    metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    return {entry["topic_metadata"]["name"]: entry["message_count"]
            for entry in metadata["topics_with_message_count"]}


def stop_recorders(recorders):
    active = [proc for proc in recorders.values() if proc.poll() is None]
    for sig, seconds in ((signal.SIGINT, 60), (signal.SIGTERM, 8), (signal.SIGKILL, 3)):
        if not active:
            return
        if sig != signal.SIGINT:
            print(f"Recorder still closing, sending {sig.name}. Check bag metadata.", flush=True)
        for proc in active:
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + seconds
        for proc in active:
            try:
                proc.wait(timeout=max(0, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:
                pass
        active = [proc for proc in active if proc.poll() is None]


def main():
    argparse.ArgumentParser(description=__doc__).parse_args()
    if not shutil.which("ros2"):
        raise SystemExit("Load the Week 4 ROS environment first (direnv allow).")
    lab = Path(__file__).resolve().parent
    config = lab / "lap_diagnostics"
    bags = lab / "bags"
    bags.mkdir(exist_ok=True)
    session = Path(tempfile.mkdtemp(prefix=datetime.now().strftime("lap-evidence_%Y%m%d-%H%M%S_"), dir=bags))
    topics = [line for line in map(str.strip, (config / "topics.txt").read_text().splitlines())
              if line and not line.startswith("#")]
    diagnostic_bag = session / "diagnostics"
    commands = {
        "grading": [lab / "record_lap.sh"],
        "diagnostics": ["ros2", "bag", "record", "--node-name", "lap_diagnostics_recorder",
                        "--storage", "sqlite3", "--max-cache-size", "4194304",
                        "--qos-profile-overrides-path", config / "qos.yaml", "-o", diagnostic_bag, *topics],
    }

    def git(*args):
        return subprocess.check_output(["git", *args], cwd=lab, text=True).strip()

    manifest = {
        "started_utc": datetime.now(timezone.utc).isoformat(),
        "git_commit": git("rev-parse", "HEAD"), "git_branch": git("branch", "--show-current"),
        "git_status": git("status", "--porcelain"), "ros_domain_id": os.getenv("ROS_DOMAIN_ID", "0"),
        "diagnostic_bag": "diagnostics", "grading_bag_from_session": None,
        "requested_topics": topics,
    }

    def save_manifest():
        temp = session / "session.json.tmp"
        temp.write_text(json.dumps(manifest, indent=2) + "\n")
        temp.replace(session / "session.json")

    stop = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())
    save_manifest()
    print(f"Evidence folder: {session}\nOpening both recorders. Ctrl-C here first after the car stops.", flush=True)
    grading = None
    recorders = {}
    failed = set()
    ready = False
    inventory = session / "publishers.json"
    reported_publishers = False
    with ExitStack() as handles:
        def launch(name, command):
            stream = handles.enter_context((session / (name + ".log")).open("w"))
            return subprocess.Popen(command, cwd=lab.parent, stdin=subprocess.DEVNULL,
                                    stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)

        snapshot = None
        try:
            for name, command in commands.items():
                try:
                    recorders[name] = launch(name, command)
                except OSError as error:
                    failed.add(name)
                    print(f"Could not start {name}: {error}", file=sys.stderr)
                    break
            if not failed:
                try:
                    snapshot = launch("parameters", [sys.executable, config / "snapshot.py", session / "parameters.json", *topics])
                except OSError as error:
                    print(f"Live parameter snapshot unavailable: {error}", file=sys.stderr)
            while len(recorders) == len(commands) and not stop.is_set():
                if grading is None:
                    grading = grading_bag(session / "grading.log", bags)
                    if grading:
                        manifest["grading_bag_from_session"] = os.path.relpath(grading, session)
                        save_manifest()
                        print(f"Grading bag: {grading}", flush=True)
                for name, proc in recorders.items():
                    if proc.poll() is not None and name not in failed:
                        failed.add(name)
                        print(f"{name} recorder exited early ({proc.returncode}). See {session / (name + '.log')}.",
                              file=sys.stderr, flush=True)
                if failed and (not ready or len(failed) == len(recorders)):
                    break
                if not ready and grading and any(diagnostic_bag.glob("*.db3")):
                    ready = True
                    print("Both bags are open. Set the goal when the stack is ready.", flush=True)
                if not reported_publishers and inventory.is_file():
                    publishers = json.loads(inventory.read_text())
                    core = ("/diagnostics", "/diagnostics_graph/struct", "/diagnostics_graph/status",
                            "/localization/pose_estimator/exe_time_ms", "/control/control_validator/validation_status",
                            "/autosdv/actuator_node/debug/mode")
                    missing = [topic for topic in core if not publishers.get(topic)]
                    if missing:
                        print("No startup publisher for " + ", ".join(missing)
                              + ". Check the stack and ROS domain. Recording continues.", flush=True)
                    else:
                        print("Publishers found for the diagnostic graph, NDT timer, control validator and actuator.",
                              flush=True)
                    reported_publishers = True
                stop.wait(0.25)
        finally:
            stop_recorders(recorders)
            if snapshot is not None:
                try:
                    snapshot.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    stop_recorders({"parameters": snapshot})
        # A very short session can close before the first discovery poll.
        if grading is None and (session / "grading.log").exists():
            grading = grading_bag(session / "grading.log", bags)
        manifest["grading_bag_from_session"] = os.path.relpath(grading, session) if grading else None
        manifest["finished_utc"] = datetime.now(timezone.utc).isoformat()
        manifest["recorder_exit_codes"] = {name: p.returncode for name, p in recorders.items()}
        manifest["early_exits"] = sorted(failed)
        counts = {}
        for name, bag in (("grading", grading), ("diagnostics", diagnostic_bag)):
            if bag is None or not (bag / "metadata.yaml").is_file():
                failed.add(name)
                print(f"Missing {name} metadata. Inspect {session / (name + '.log')}.", file=sys.stderr)
            elif name == "diagnostics":
                counts = topic_counts(bag)
        manifest["diagnostic_message_counts"] = {topic: counts.get(topic, 0) for topic in topics}
        save_manifest()
    if not (session / "parameters.json").exists():
        print(f"Live parameter snapshot unavailable. See {session / 'parameters.log'}.", file=sys.stderr)
    missing = [topic for topic in topics if not counts.get(topic)]
    if missing:
        print("No recorded samples (including event-only or hardware-only topics): " + ", ".join(missing))
    print(f"Return the grading bag {grading or '(see grading.log)'} and the whole evidence folder {session}.", flush=True)
    codes = manifest["recorder_exit_codes"].values()
    return int(bool(failed) or any(code not in (0, 130, -signal.SIGINT) for code in codes))


if __name__ == "__main__":
    sys.exit(main())
