"""Validation and offline replay for lab records. No ROS imports."""

import json
import math
from itertools import pairwise
from pathlib import Path


def validate_patrol(report, mission):
    """Check the fixed lab scenario independently of the node's success flag."""
    if report["status"] != "complete":
        raise ValueError(report.get("reason") or report["status"])
    # The player draws one grid line per metre. Apply the navigation map limits
    # before handing a user-supplied mission to the browser.
    x0, y0, x1, y1 = mission["bounds"]
    if not (
        all(-100 <= v <= 100 for v in (x0, y0, x1, y1))
        and 0 < x1 - x0 <= 30
        and 0 < y1 - y0 <= 30
    ):
        raise ValueError("巡检地图范围无效")
    visits = report["visited"]
    stations = mission["stations"]
    if not stations or not (len(visits) == report["stations_total"] == len(stations)):
        raise ValueError("站点数量不符")
    events = report["plan_events"]
    if (
        report["demo_obstacle_placed"] is not True
        or not events
        or len(events) != report["replans"]
        or any(
            e["type"] != "path_invalidated"
            or not 0 <= e["elapsed_sec"] <= report["elapsed_sec"]
            for e in events
        )
    ):
        raise ValueError("未记录临时障碍及重规划")
    trail = report["trail_xy"]
    if len(trail) < 2 or not all(
        len(p) == 2 and all(map(math.isfinite, p)) for p in trail
    ):
        raise ValueError("无有效轨迹")
    errors = []
    for visit, station in zip(visits, stations, strict=True):
        if visit["station"] != station["name"] or visit["target_xy"] != station["xy"]:
            raise ValueError("站点顺序或目标坐标不符")
        error = math.dist(visit["actual_xy"], station["xy"])
        if not error <= 0.15 or not math.isclose(
            error, visit["goal_error_m"], abs_tol=1e-6
        ):
            raise ValueError(f"{visit['station']} 到站误差异常")
        laser = visit["laser"]
        if (
            not laser
            or not laser["valid_returns"] > 0
            or not 0 < laser["nearest_return_m"] <= 4.5
        ):
            raise ValueError(f"{visit['station']} 缺少有效测距")
        errors.append(error)
    if math.dist(trail[-1], stations[-1]["xy"]) > 0.151:
        raise ValueError("轨迹未返回终点")
    return {
        "stations": len(visits),
        "max_error_m": max(errors),
        "replans": report["replans"],
        "distance_m": sum(math.dist(a, b) for a, b in pairwise(trail)),
    }


def validate_arm(report, plan):
    if report["instruction"] != plan["instruction"]:
        raise ValueError("执行指令与计划不符")
    steps = report["steps"]
    if report["ok"] is not True or not steps or len(steps) != len(plan["actions"]):
        reason = steps[-1].get("reason") if steps else "没有执行记录"
        raise ValueError(reason or "任务未完成")
    placements = []
    for step, action in zip(steps, plan["actions"], strict=True):
        position = step["observations"].get(action["target"])
        if (
            step["ok"] is not True
            or step["code"] != "ok"
            or step["held_object"]
            or not position
            or len(position) != 3
            or not all(map(math.isfinite, position))
        ):
            raise ValueError(f"{action['target']} 缺少放置确认")
        if action.get("support") == "yellow_box":
            box = step["observations"].get("yellow_box")
            if not box or len(box) != 3 or not all(map(math.isfinite, box)):
                raise ValueError("缺少黄盒子复检坐标")
        goal = step["placement_goal"]
        if not goal or len(goal) != 3 or not all(map(math.isfinite, goal)):
            raise ValueError("缺少放置目标")
        # Stacking uses the detected support pose, not its nominal plan center.
        if action.get("mode") == "on_table" and goal != action["center"]:
            raise ValueError("桌面放置目标与计划不符")
        xy = math.dist(position[:2], goal[:2])
        z = abs(position[2] - goal[2])
        if xy >= 0.035 or z >= 0.025:
            raise ValueError(f"{action['target']} 放置误差超限")
        placements.append(
            {"target": action["target"], "xy_error_m": xy, "z_error_m": z}
        )
    return {
        "steps": len(steps),
        "instruction": report["instruction"],
        "placements": placements,
    }


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def load_record(path):
    report = read_json(path)
    if "steps" in report:
        plan = read_json(path.with_name("plan.json"))
        metrics = validate_arm(report, plan)
        return {"report": report, "plan": plan, "metrics": metrics}

    try:
        import yaml
    except ImportError as error:
        raise RuntimeError("需要 PyYAML，请按 README 安装离线依赖") from error
    config = path.with_name("mission.yaml")
    try:
        mission = yaml.safe_load(config.read_text(encoding="utf-8"))
    except yaml.YAMLError as error:
        raise ValueError(f"无法读取站点配置 {config}") from error
    return {
        "report": report,
        "mission": mission,
        "metrics": validate_patrol(report, mission),
    }


def render_records(records, output):
    template = Path(__file__).with_name("lab_report.html")
    if output.suffix.lower() != ".html" or output.resolve() == template.resolve():
        raise ValueError("请指定独立的 .html 输出文件")
    data = json.dumps(records, ensure_ascii=False, allow_nan=False).replace(
        "<", r"\u003c"
    )
    page = template.read_text(encoding="utf-8").replace("__LAB_DATA__", data)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(page, encoding="utf-8")


def replay(path, output):
    record = load_record(path)
    render_records([record], output)
    return record["metrics"]
