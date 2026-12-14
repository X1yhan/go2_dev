"""Run bounded lab demonstrations and verify their own session reports."""

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from .arm_bench_supervisor import stop_groups
from .lab_doctor import diagnose
from .lab_reports import load_record, read_json, render_records, replay

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "ros2_ws/src/go2_navigation/config/go2_patrol.yaml"
ARM_TASKS = {"pick-place": "pick_place", "sort": "sort", "palletize": "palletize"}


def run_task(task, session, gui, timeout):
    env = os.environ.copy()
    report = session / "report.json"
    if task == "patrol":
        shutil.copyfile(CONFIG, session / "mission.yaml")
        flag = str(gui).lower()
        cmd = [
            "scripts/start_go2_patrol.sh",
            f"use_gui:={flag}",
            f"show_map:={flag}",
            "exit_on_finish:=true",
            f"report_file:={report}",
            f"mission_file:={session / 'mission.yaml'}",
        ]
    else:
        env["ROS_DOMAIN_ID"] = env.get("GO2_ARM_ROS_DOMAIN_ID", "74")
        domain = env["ROS_DOMAIN_ID"]
        if not domain.isascii() or not domain.isdecimal() or not 0 <= int(domain) <= 99:
            raise ValueError("GO2_ARM_ROS_DOMAIN_ID 必须是 0 到 99 之间的整数")
        env["ROS_DOMAIN_ID"] = str(int(domain))
        env["IGN_PARTITION"] = env["GZ_PARTITION"] = (
            f"go2-arm-{os.getuid()}-{os.getpid()}"
        )
        cmd = [
            "scripts/start_arm_bench.sh",
            "--task",
            ARM_TASKS[task],
            "--session-dir",
            str(session),
        ]
        if not gui:
            cmd.append("--headless")
        lock_dir = Path(env.get("XDG_RUNTIME_DIR") or Path.home() / ".ros")
        lock_dir.mkdir(parents=True, exist_ok=True)
        lock = lock_dir / f"go2-lab-{env['ROS_DOMAIN_ID']}.lock"
        cmd = ["flock", "-n", "-F", str(lock), *cmd]
    with (session / "console.log").open("w") as log:
        proc = subprocess.Popen(
            cmd,
            cwd=ROOT,
            env=env,
            start_new_session=True,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            deadline = time.monotonic() + timeout
            previous = None
            while proc.poll() is None:
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"超时（{timeout} 秒）")
                if task == "patrol" and report.exists():
                    data = read_json(report)
                    state = data["status"], len(data["visited"]), data["replans"]
                    if state != previous:
                        print(
                            f"{state[0]} · 到站 {state[1]}/{data['stations_total']} · 重规划 {state[2]}",
                            flush=True,
                        )
                        previous = state
                    if state[0] in ("complete", "failed", "cancelled"):
                        proc.wait(timeout=15)
                        break
                time.sleep(0.3)
        finally:
            stop_groups([proc], grace=18)
    if not report.exists():
        raise RuntimeError("未生成报告，请检查 console.log")
    if task == "patrol":
        if proc.returncode and read_json(report)["status"] == "complete":
            raise RuntimeError(f"巡检退出码 {proc.returncode}")
        return replay(report, session / "index.html")
    record = load_record(report)
    if proc.returncode != 0:
        raise RuntimeError(f"机械臂进程退出码 {proc.returncode}")
    for name in ("moveit.log", "sim.log", "detector.log"):
        path = session / name
        if path.exists() and "Segmentation fault" in path.read_text(errors="replace"):
            raise RuntimeError(f"{name} 中发现进程崩溃，请核对退出日志")
    render_records([record], session / "index.html")
    return record["metrics"]


def argument_parser():
    parser = argparse.ArgumentParser(
        prog="./lab", description="Go2 实验室 · 仿真演示与离线回放"
    )
    subs = parser.add_subparsers(dest="task")
    subs.add_parser("doctor", help="检查离线、仿真和机械臂依赖")
    subs.add_parser("check", help="运行离线回归测试")
    player = subs.add_parser("replay", help="校验任务记录并生成独立 HTML")
    player.add_argument("report", type=Path, nargs="?")
    player.add_argument("--output", type=Path)
    go2 = subs.add_parser("go2", help="Go2 机器狗").add_subparsers(dest="task", required=True)
    rm75 = subs.add_parser("rm75", help="RM75 工作台").add_subparsers(dest="task", required=True)
    for name, help_text in (
        ("patrol", "三站巡检"),
        ("pick-place", "蓝方块抓放"),
        ("sort", "分类摆放"),
        ("palletize", "两层码垛"),
    ):
        group = go2 if name == "patrol" else rm75
        for commands in (subs, group):
            sub = commands.add_parser(name, help=help_text)
            sub.add_argument("--gui", action="store_true", help="显示 Gazebo 和 RViz")
            sub.add_argument(
                "--timeout", type=int, default=360 if name == "patrol" else 1200
            )
            sub.add_argument("--runs", type=Path, default=ROOT / "runs")
    return parser


def main(argv=None):
    parser = argument_parser()
    args = parser.parse_args(argv)
    if not args.task:
        parser.print_help()
        return 0
    if args.task == "doctor":
        return diagnose(ROOT)
    if args.task == "check":
        return subprocess.call(["bash", str(ROOT / "scripts/check_project.sh")])
    session = None
    try:
        if args.task == "replay":
            if args.report:
                output = args.output or args.report.with_name("index.html")
                replay(args.report, output)
            else:
                examples = ROOT / "examples"
                output = args.output or examples / "index.html"
                records = [
                    load_record(examples / task / "report.json")
                    for task in ("patrol", *ARM_TASKS)
                ]
                render_records(records, output)
            print(output.resolve())
            return 0
        if not Path("/opt/ros/humble/setup.bash").is_file():
            raise RuntimeError(
                "仿真需要 ROS 2 Humble。可打开 examples/index.html 查看实测记录。"
            )
        if args.gui and not (
            os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
        ):
            raise RuntimeError("没有可用显示器，请省略 --gui")
        if args.timeout <= 0:
            raise ValueError("超时必须为正数")
        args.runs.mkdir(parents=True, exist_ok=True)
        session = Path(
            tempfile.mkdtemp(
                prefix=time.strftime(f"%Y%m%d-%H%M%S-{args.task}-"),
                dir=args.runs.resolve(),
            )
        )
        print(f"实验目录 {session}", flush=True)
        metrics = run_task(args.task, session, args.gui, args.timeout)
        summary = {"passed": True, "task": args.task, "metrics": metrics}
    except (
        ValueError,
        AttributeError,
        KeyError,
        TypeError,
        OSError,
        TimeoutError,
        subprocess.TimeoutExpired,
        RuntimeError,
        KeyboardInterrupt,
    ) as exc:
        summary = {"passed": False, "task": args.task, "reason": str(exc) or "已中断"}
    payload = json.dumps(summary, ensure_ascii=False, indent=2)
    if session:
        (session / "summary.json").write_text(payload + "\n", encoding="utf-8")
    print(payload)
    return 0 if summary["passed"] else 1


if __name__ == "__main__":

    def interrupt(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)
    sys.exit(main())
