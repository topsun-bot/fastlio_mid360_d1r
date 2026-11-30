#!/usr/bin/env python3
"""Countdown timer node that auto-saves PGO maps and triggers clean SLAM shutdown."""

import os
import signal
import sys
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from interface.srv import SaveMaps


def fix_ownership_if_root(target_dir: Path) -> None:
    if os.geteuid() != 0:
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


class AutoSaveTimer(Node):
    def __init__(self) -> None:
        super().__init__("auto_save_timer")
        self.max_duration = float(self.declare_parameter("max_duration", 0.0).value)
        self.save_dir = str(self.declare_parameter("save_dir", "").value).strip()
        self.save_patches = bool(self.declare_parameter("save_patches", True).value)
        self.early_save = False
        self.cli = self.create_client(SaveMaps, "/pgo/save_maps")

    def request_early_save(self, *_args) -> None:
        self.early_save = True


def main() -> int:
    rclpy.init(args=sys.argv)
    node = AutoSaveTimer()
    if node.max_duration <= 0.0:
        node.destroy_node()
        rclpy.shutdown()
        return 0

    if not node.save_dir:
        node.get_logger().error("save_dir parameter must not be empty when max_duration > 0")
        node.destroy_node()
        rclpy.shutdown()
        return 2

    save_path = Path(node.save_dir)
    save_path.mkdir(parents=True, exist_ok=True)
    fix_ownership_if_root(save_path)

    signal.signal(signal.SIGUSR1, node.request_early_save)
    node.get_logger().info(
        f"Armed auto-save timer: max_duration={node.max_duration:.1f}s, "
        f"save_dir={save_path}, save_patches={node.save_patches} "
        f"(send SIGUSR1 to save and stop early)"
    )

    t_start = time.monotonic()
    next_report = 60.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.25)
            elapsed = time.monotonic() - t_start
            if node.early_save or elapsed >= node.max_duration:
                reason = "SIGUSR1 early save" if node.early_save else f"max_duration={node.max_duration:.1f}s"
                node.get_logger().info(f"Triggering auto-save ({reason}) -> {save_path}")
                break
            if elapsed >= next_report:
                remaining = max(0.0, node.max_duration - elapsed)
                node.get_logger().info(
                    f"Mapping elapsed {elapsed:.0f}s / {node.max_duration:.0f}s "
                    f"(remaining {remaining:.0f}s)"
                )
                next_report += 60.0
        else:
            node.destroy_node()
            return 0

        for _ in range(20):
            if node.cli.wait_for_service(timeout_sec=0.5):
                break
        else:
            node.get_logger().error("/pgo/save_maps service unavailable; shutting down")
            node.destroy_node()
            rclpy.shutdown()
            return 1

        req = SaveMaps.Request()
        req.file_path = str(save_path)
        req.save_patches = node.save_patches
        future = node.cli.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=120.0)
        if future.done() and future.result() is not None:
            resp = future.result()
            fix_ownership_if_root(save_path)
            node.get_logger().info(
                f"Auto-save result: success={resp.success} message='{resp.message}' dir={save_path}"
            )
        else:
            node.get_logger().error("Timed out waiting for /pgo/save_maps response")
            node.destroy_node()
            rclpy.shutdown()
            return 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
