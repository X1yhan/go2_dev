"""Own only this run's process groups; never pkill another simulation."""

import argparse
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def wait_ready(probe, children, timeout=60.0, interval=0.5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if any(p.poll() is not None for p in children):
            raise RuntimeError(
                "a launched process exited before readiness; inspect session logs"
            )
        if probe():
            return
        time.sleep(interval)
    raise TimeoutError("readiness timeout; inspect session logs")


def action_ready(name):
    try:
        p = subprocess.run(
            ["ros2", "action", "list"],
            capture_output=True,
            text=True,
            timeout=4.0,
            check=False,
        )
        return p.returncode == 0 and name in p.stdout.splitlines()
    except subprocess.TimeoutExpired:
        return False


def needs_pallet_scene(plan):
    return any(
        a.target in ("red_cube", "cyan_cube", "purple_cube")
        or a.support in ("red_cube", "cyan_cube", "purple_cube")
        for a in plan.actions
    )


def stop_groups(children, grace=8.0):
    """A process group outlives its Popen leader. Always signal the owned PGID."""

    def alive(proc):
        proc.poll()  # reap the leader without assuming descendants exited
        try:
            os.killpg(proc.pid, 0)
            return True
        except ProcessLookupError:
            return False

    for proc in reversed(children):
        if not alive(proc):
            continue
        try:
            # ros2 launch forwards SIGINT itself. Signalling both the launcher
            # and its children interrupts Python/C++ destructors a second time.
            if proc.poll() is None and list(proc.args[:2]) == ["ros2", "launch"]:
                proc.send_signal(signal.SIGINT)
            else:
                os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            continue
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline and alive(proc):
            time.sleep(0.05)
    for sig, timeout in ((signal.SIGTERM, 2.0), (signal.SIGKILL, 0.5)):
        for proc in children:
            if alive(proc):
                try:
                    os.killpg(proc.pid, sig)
                except ProcessLookupError:
                    pass
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and any(alive(p) for p in children):
            time.sleep(0.05)
    for proc in children:
        try:
            proc.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            print(
                f"owned process did not exit after SIGKILL: {proc.pid}",
                file=sys.stderr,
            )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--no-build", action="store_true")
    parser.add_argument("--moveit-rviz", action="store_true")
    parser.add_argument("--interactive", action="store_true")
    parser.add_argument("--pallet-scene", action="store_true")
    parser.add_argument("--task", choices=["pick_place", "palletize", "sort"])
    parser.add_argument("--instruction")
    parser.add_argument("--session-dir", type=Path)
    args = parser.parse_args(argv)
    if args.interactive and (args.headless or args.task or args.instruction):
        parser.error(
            "--interactive requires a display and cannot run an automatic task"
        )
    if args.task and args.instruction:
        parser.error("choose --task or --instruction")
    instruction = args.instruction or {
        "pick_place": "把蓝方块放到黄盒子上",
        "palletize": "把方块码垛成2层",
        "sort": "把方块分类摆放",
    }.get(args.task)
    # Validate task before spawning anything. Source-tree path is for the
    # repository launcher only; installed nodes retain the package layout.
    sys.path.insert(0, str(ROOT / "ros2_ws/src/rm75_manipulation/scripts"))
    if instruction:
        from arm_bench.tasks import plan_command

        plan = plan_command(instruction)
    from ament_index_python.packages import get_package_share_directory

    share = Path(get_package_share_directory("rm75_manipulation"))
    pallet = args.pallet_scene or bool(instruction and needs_pallet_scene(plan))
    world_path = share / "worlds" / ("arm_pallet.sdf" if pallet else "arm_bench.sdf")
    session = args.session_dir or Path(tempfile.mkdtemp(prefix="rm75-session-"))
    session.mkdir(parents=True, exist_ok=True)
    env = dict(
        os.environ,
        ARM_BENCH_MOVEIT_URDF=str(session / "assembled.urdf"),
        ARM_BENCH_MOVEIT_SRDF=str(session / "assembled.srdf"),
    )
    children = []
    logs = []

    def spawn(label, cmd):
        log = (session / (label + ".log")).open("w")
        logs.append(log)
        process = subprocess.Popen(
            cmd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True
        )
        children.append(process)
        return process

    def stop(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, stop)
    try:
        print(f"RM75 session: {session}", flush=True)
        # Keep RGB-D transport within the bandwidth of software-rendered servers.
        camera_args = (
            ["camera_fps:=15", "camera_width:=424", "camera_height:=240"]
            if args.headless
            else []
        )
        spawn(
            "sim",
            [
                "ros2",
                "launch",
                "rm75_manipulation",
                "arm_bench.launch.py",
                *camera_args,
                "world:=" + str(world_path),
                "moveit_urdf:=" + env["ARM_BENCH_MOVEIT_URDF"],
                "use_gui:=" + str(not args.headless).lower(),
                "rviz:="
                + str(
                    not args.headless and not (args.moveit_rviz or args.interactive)
                ).lower(),
                "view:=" + str(not args.headless).lower(),
            ],
        )
        wait_ready(
            lambda: Path(env["ARM_BENCH_MOVEIT_URDF"]).exists(), children, timeout=40.0
        )
        spawn(
            "moveit",
            [
                "ros2",
                "launch",
                "rm75_manipulation",
                "arm_moveit.launch.py",
                "rviz:="
                + str(
                    not args.headless and (args.moveit_rviz or args.interactive)
                ).lower(),
            ],
        )
        for name in (
            "/move_action",
            "/rm_group_controller/follow_joint_trajectory",
            "/gripper_controller/follow_joint_trajectory",
        ):
            wait_ready(lambda n=name: action_ready(n), children)
        if args.interactive:
            spawn(
                "scene",
                ["ros2", "run", "rm75_manipulation", "arm_bench_planning_scene.py"],
            )
            print("MoveIt interactive ready; Ctrl+C stops this session.", flush=True)
            while True:
                if any(p.poll() is not None for p in children):
                    raise RuntimeError("session process exited")
                time.sleep(0.5)
        spawn(
            "detector",
            [
                "ros2",
                "run",
                "rm75_manipulation",
                "arm_bench_object_detector.py",
                "--ros-args",
                "-p",
                "reliable_rgbd:=true",
                "-p",
                "publish_debug:=" + str(not args.headless).lower(),
            ],
        )
        if instruction:
            plan_path = session / "plan.json"
            plan_path.write_text(
                json.dumps(plan.to_dict(), ensure_ascii=False, indent=2)
            )
            command = [
                "ros2",
                "run",
                "rm75_manipulation",
                "arm_bench_task.py",
                "--plan",
                str(plan_path),
                "--execute",
                "--fresh-sim-world",
                str(world_path),
                "--report",
                str(session / "report.json"),
            ]
        else:
            command = ["ros2", "run", "rm75_manipulation", "arm_bench_language.py"]
        # Foreground program still gets its own group. The parent owns cleanup.
        proc = subprocess.Popen(command, env=env, start_new_session=True)
        children.append(proc)
        while proc.poll() is None:
            if any(p.poll() is not None for p in children[:-1]):
                raise RuntimeError("background process exited")
            time.sleep(0.2)
        return proc.returncode
    except KeyboardInterrupt:
        return 130
    except (TimeoutError, RuntimeError, OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    finally:
        # Clients cancel goals while controllers are still alive. Process
        # groups are owned even when their ros2 launcher already exited.
        stop_groups(children)
        for log in logs:
            log.close()
        print(f"RM75 session stopped; logs retained at {session}", flush=True)


if __name__ == "__main__":
    sys.exit(main())
