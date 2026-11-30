#!/usr/bin/env python3
"""Wrapper around `ros2 bag record` that flushes metadata cleanly on shutdown and fixes host ownership."""

import os
import signal
import subprocess
import sys
from pathlib import Path


def fix_ownership_if_root(target_dir: Path) -> None:
    if os.geteuid() != 0 or not target_dir.exists():
        return
    probe = target_dir.parent
    while probe != probe.parent and not probe.exists():
        probe = probe.parent
    try:
        st = probe.stat()
    except OSError:
        return
    if st.st_uid == 0 and st.st_gid == 0:
        return
    try:
        os.chown(target_dir.parent, st.st_uid, st.st_gid)
    except OSError:
        pass
    for root, dirs, files in os.walk(target_dir):
        try:
            os.chown(root, st.st_uid, st.st_gid)
        except OSError:
            pass
        for name in dirs + files:
            try:
                os.chown(os.path.join(root, name), st.st_uid, st.st_gid)
            except OSError:
                pass


def main() -> int:
    if len(sys.argv) < 3:
        print("Usage: bag_record_wrapper.py <bag_output_dir> <topic1> [topic2 ...]", file=sys.stderr)
        return 2

    bag_dir = Path(sys.argv[1])
    topics = [t for t in sys.argv[2:] if not t.startswith("--ros-args")]
    bag_dir.parent.mkdir(parents=True, exist_ok=True)
    fix_ownership_if_root(bag_dir.parent)

    cmd = [
        "ros2",
        "bag",
        "record",
        "-o",
        str(bag_dir),
        "--max-cache-size",
        "104857600",
        "-b",
        "536870912",
        *topics,
    ]
    print(f"[bag_record_wrapper] Recording topics {topics} -> {bag_dir}", flush=True)
    # Isolate child into its own session so ros2 launch's group SIGINT does not double-hit ros2 bag record.
    proc = subprocess.Popen(cmd, start_new_session=True)
    sent_stop = False

    def forward_stop(_signum, _frame):
        nonlocal sent_stop
        if not sent_stop and proc.poll() is None:
            sent_stop = True
            proc.send_signal(signal.SIGINT)

    signal.signal(signal.SIGINT, forward_stop)
    signal.signal(signal.SIGTERM, forward_stop)

    rc = proc.wait()
    fix_ownership_if_root(bag_dir)
    print(f"[bag_record_wrapper] Bag saved cleanly at {bag_dir} (exit={rc})", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
