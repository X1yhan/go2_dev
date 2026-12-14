#!/usr/bin/env python3
"""Stop Gazebo and the current user's simulation processes on Ubuntu."""

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import re
import signal
import sys
import time


ROOT = Path(__file__).resolve().parents[1]
PROC = Path("/proc")
PROJECT_PACKAGES = {"go2_description", "go2_control", "go2_navigation", "rm75_control",
                    "rm75_manipulation", "mobile_manipulation", "vision_sim"}
ROS_SIM_PACKAGES = PROJECT_PACKAGES | {"ros_gz_sim", "gazebo_ros"}
VISION_SIM_LAUNCHES = {"vision_pipeline.launch.py", "visual_servo.launch.py"}
ORPHAN_NODES = {
    "controller_manager", "ros2_control_node", "spawner", "create",
    "robot_state_publisher", "joint_state_publisher", "joint_state_publisher_gui",
    "parameter_bridge", "static_transform_publisher", "rviz2", "move_group",
    "rqt_image_view", "image_view", "image_bridge",
}
SIM_BRIDGE = re.compile(r"/world/(go2_sim|go2_flat|go2_patrol|arm_bench)/|/go2/patrol/scan@")


@dataclass(frozen=True)
class Process:
    pid: int
    parent: int
    started: str
    argv: tuple[str, ...]
    cwd: Path | None

    @property
    def command(self):
        argv = self.argv
        if re.fullmatch(r"python(?:3(?:\.\d+)?)?|ruby(?:\d+(?:\.\d+)*)?", Path(argv[0]).name):
            argv = argv[1:] or argv
        # Gazebo Fortress can overwrite argv with a single process title.
        if argv[0].startswith(("ign gazebo ", "gz sim ")):
            return tuple(argv[0].split())
        return argv


def own_processes():
    processes = {}
    for entry in PROC.iterdir():
        if not entry.name.isdecimal():
            continue
        try:
            if entry.stat().st_uid != os.getuid():
                continue
            fields = (entry / "stat").read_text().rsplit(") ", 1)[1].split()
            if fields[0] in ("Z", "X"):
                continue
            argv = tuple(os.fsdecode(arg) for arg in
                         (entry / "cmdline").read_bytes().rstrip(b"\0").split(b"\0") if arg)
            if not argv:
                continue
            try:
                cwd = (entry / "cwd").readlink()
            except OSError:
                cwd = None
            pid = int(entry.name)
            processes[pid] = Process(pid, int(fields[1]), fields[19], argv, cwd)
        except (OSError, IndexError, ValueError):
            continue
    return processes


def ancestors(pid, processes):
    while (process := processes.get(pid)) is not None:
        yield process
        pid = process.parent


def is_ros_launch(process):
    cmd = process.command
    return len(cmd) >= 2 and Path(cmd[0]).name == "ros2" and cmd[1] == "launch"


def sim_root(process, root):
    cmd = process.command
    executable = Path(cmd[0])
    name = executable.name
    if name in {"gazebo", "gzserver", "gzclient"}:
        return True
    if (name, *cmd[1:2]) in (("ign", "gazebo"), ("gz", "sim")):
        return True
    if name == "ros2" and len(cmd) >= 4 and cmd[1] in {"launch", "run"}:
        return cmd[2] in ROS_SIM_PACKAGES or (
            cmd[2] == "go2_vision" and cmd[3] in VISION_SIM_LAUNCHES
        )
    if name == "parameter_bridge" and any(SIM_BRIDGE.search(arg) for arg in cmd[1:]):
        return True

    if name.endswith(".py") and (
        PROJECT_PACKAGES.intersection(executable.parts)
        or name == "arm_bench_supervisor.py" and executable.is_relative_to(root)
    ):
        return True
    if name in ORPHAN_NODES:
        return (
            process.cwd is not None and process.cwd.is_relative_to(root)
            or any(Path(arg).is_relative_to(root) for arg in cmd[1:] if arg.startswith("/"))
        )
    return False


def simulation_processes(processes, root, protected=()):
    roots = set()
    for process in processes.values():
        if not sim_root(process, root):
            continue
        roots.add(process.pid)
        for parent in ancestors(process.parent, processes):
            if is_ros_launch(parent) and parent.pid not in protected:
                roots.add(parent.pid)

    return {
        pid: process for pid, process in processes.items()
        if pid not in protected and any(parent.pid in roots for parent in ancestors(pid, processes))
    }


def stop_simulations(force=False, dry_run=False):
    known = {}

    def refresh():
        current = own_processes()
        protected = {p.pid for p in ancestors(os.getpid(), current)}
        fresh = simulation_processes(current, ROOT, protected)
        surviving = {}
        for pid, process in known.items():
            live = current.get(pid)
            if live is not None and live.started == process.started and pid not in protected:
                surviving[pid] = live
        for pid, process in current.items():
            if pid not in protected and any(p.pid in surviving for p in ancestors(pid, current)):
                fresh[pid] = process
        known.clear()
        known.update(surviving)
        known.update(fresh)

    def send(process, sig):
        try:
            with_pidfd = getattr(os, "pidfd_open", None)
            if with_pidfd is not None:
                fd = with_pidfd(process.pid)
                try:
                    stat = (PROC / str(process.pid) / "stat").read_text().rsplit(") ", 1)[1].split()
                    if stat[19] == process.started:
                        signal.pidfd_send_signal(fd, sig)
                finally:
                    os.close(fd)
            else:
                stat = (PROC / str(process.pid) / "stat").read_text().rsplit(") ", 1)[1].split()
                if stat[19] == process.started:
                    os.kill(process.pid, sig)
        except (ProcessLookupError, FileNotFoundError):
            pass

    refresh()
    if dry_run:
        for process in sorted(known.values(), key=lambda p: p.pid):
            print(f"{process.pid:>7}  {' '.join(process.argv)}")
        print(f"[kill] 将停止 {len(known)} 个仿真进程。")
        return 0

    stopped = set()
    stages = [(signal.SIGKILL, 2.0)] if force else [
        (signal.SIGINT, 4.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 2.0),
    ]
    for sig, grace in stages:
        signalled = set()
        deadline = time.monotonic() + grace
        while known:
            for process in known.values():
                identity = process.pid, process.started
                if identity not in signalled:
                    send(process, sig)
                    signalled.add(identity)
                    stopped.add(identity)
            if time.monotonic() >= deadline:
                break
            time.sleep(0.15)
            refresh()

    refresh()
    if known:
        print(f"[kill] 仍在运行的进程 PID：{', '.join(map(str, sorted(known)))}", file=sys.stderr)
        return 1
    print(f"[kill] 已停止 {len(stopped)} 个仿真进程，剩余 0 个。")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--force", action="store_true", help="直接发送 SIGKILL")
    parser.add_argument("--dry-run", action="store_true", help="只列出将停止的进程")
    args = parser.parse_args()
    if not (PROC / "self" / "stat").is_file():
        parser.error("请在运行仿真的 Ubuntu 机器执行此脚本")
    return stop_simulations(args.force, args.dry_run)


if __name__ == "__main__":
    raise SystemExit(main())
