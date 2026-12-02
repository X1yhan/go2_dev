#!/usr/bin/env python3
"""Plan offline by default; --execute runs the plan on the ROS arm bench."""
import argparse
import json
from pathlib import Path
import sys
from arm_bench.tasks import TaskPlan, execute_plan, initial_scene_obstacles, plan_command


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--instruction')
    source.add_argument('--plan', type=Path)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--report', type=Path)
    parser.add_argument('--fresh-sim-world', type=Path, help='seed collision obstacles for a newly spawned simulation')
    parser.add_argument('--gripper-profile', choices=['legacy', 'parallel_85'], default='parallel_85')
    args = parser.parse_args(argv)
    try:
        plan = TaskPlan.from_dict(json.loads(args.plan.read_text())) if args.plan else plan_command(args.instruction)
        print(json.dumps({'mode': 'execute' if args.execute else 'preview', 'plan': plan.to_dict()}, ensure_ascii=False, indent=2, allow_nan=False))
        if not args.execute:
            return 0
        from arm_bench.execution import validate_tool_target
        for action in plan.actions:
            validate_tool_target(action.target, args.gripper_profile)
        import rclpy
        from arm_bench.task_ros import RosBackend
        obstacles = initial_scene_obstacles(args.fresh_sim_world) if args.fresh_sim_world else None
        rclpy.init(args=[])
        try:
            report = execute_plan(plan, RosBackend(args.gripper_profile, obstacles))
        finally:
            rclpy.shutdown()
        payload = json.dumps(report.to_dict(), ensure_ascii=False, indent=2, allow_nan=False)
        print(payload)
        if args.report:
            tmp = args.report.with_suffix(args.report.suffix + '.tmp')
            tmp.write_text(payload + '\n'); tmp.replace(args.report)
        return 0 if report.ok else 1
    except (ValueError, OSError, ImportError) as exc:
        print('task error: %s' % exc, file=sys.stderr)
        return 2

if __name__ == '__main__':
    sys.exit(main())
