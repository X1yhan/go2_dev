"""Acceptance checks must reject incomplete records even when a node says success."""

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

from scripts import lab
from scripts.lab_reports import read_json, replay, validate_arm, validate_patrol

ROOT = Path(__file__).resolve().parents[1]
EXAMPLE = ROOT / "examples/patrol"


@pytest.fixture
def patrol():
    return read_json(EXAMPLE / "report.json"), yaml.safe_load(
        (EXAMPLE / "mission.yaml").read_text()
    )


def test_real_record_and_portable_player(patrol, tmp_path):
    report, mission = patrol
    summary = validate_patrol(report, mission)
    assert summary["stations"] == 3
    assert 0 < summary["max_error_m"] <= 0.15
    assert 9 < summary["distance_m"]
    output = tmp_path / "replay.html"
    replay(EXAMPLE / "report.json", output)
    assert "站点 A" in output.read_text()


@pytest.mark.parametrize(
    "field,value",
    [
        ("status", "failed"),
        ("visited", []),
        ("demo_obstacle_placed", False),
        ("replans", 0),
        ("trail_xy", [[0, 0], [1, 0]]),
        ("plan_events", []),
    ],
)
def test_false_completion_rejected(patrol, field, value):
    report, mission = patrol
    report[field] = value
    with pytest.raises(ValueError):
        validate_patrol(report, mission)


@pytest.mark.parametrize(
    "field,value",
    [
        ("station", "wrong"),
        ("actual_xy", [20, 20]),
        ("goal_error_m", 0),
        ("laser", None),
        ("actual_xy", [float("nan"), 0]),
    ],
)
def test_station_integrity(patrol, field, value):
    report, mission = patrol
    report["visited"][0][field] = value
    with pytest.raises(ValueError):
        validate_patrol(report, mission)


def test_untrusted_station_label_is_embedded_as_data(patrol, tmp_path):
    report, mission = patrol
    label = "</script><script>alert(1)</script>"
    report["visited"][0]["station"] = mission["stations"][0]["name"] = label
    src, config, out = (
        tmp_path / name for name in ("report.json", "mission.yaml", "view.html")
    )
    src.write_text(json.dumps(report))
    config.write_text(yaml.safe_dump(mission))
    replay(src, out)
    assert label not in out.read_text()
    with pytest.raises(ValueError):
        replay(src, src)


def test_arm_requires_complete_steps_and_observed_release():
    plan = {"instruction": "抓放", "actions": [{"target": "blue_cube"}]}
    step = {
        "ok": True,
        "placement_goal": [0.2, 0, 0.115],
        "code": "ok",
        "held_object": "",
        "observations": {"blue_cube": [0.2, 0, 0.115]},
    }
    record = {"ok": True, "steps": [step], "instruction": "抓放"}
    assert validate_arm(record, plan)["steps"] == 1
    for invalid in (
        {"placement_goal": [0.15, 0, 0.115]},
        {"held_object": "blue_cube"},
        {"ok": False},
        {"observations": {}},
        {"observations": {"blue_cube": [0, 0, float("nan")]}},
    ):
        with pytest.raises(ValueError):
            validate_arm(dict(record, steps=[dict(step, **invalid)]), plan)
    with pytest.raises(ValueError):
        validate_arm(record, dict(plan, actions=plan["actions"] * 2))


def test_wrong_domain_cannot_launch_a_session(monkeypatch, tmp_path):
    monkeypatch.setenv("GO2_ARM_ROS_DOMAIN_ID", "100")
    with pytest.raises(ValueError, match="DOMAIN_ID"):
        lab.run_task("sort", tmp_path, False, 1)


def test_timeout_stops_owned_session_and_preserves_logs(monkeypatch, tmp_path):
    script = tmp_path / "scripts/start_go2_patrol.sh"
    script.parent.mkdir()
    script.write_text("#!/bin/sh\necho starting\nexec sleep 60\n")
    script.chmod(0o755)
    monkeypatch.setattr(lab, "ROOT", tmp_path)
    with pytest.raises(TimeoutError):
        lab.run_task("patrol", tmp_path, False, 1.0)
    assert "starting" in (tmp_path / "console.log").read_text()


def test_replay_cli_from_another_directory(tmp_path):
    output = tmp_path / "my run.html"
    result = subprocess.run(
        [str(ROOT / "lab"), "replay", "--output", str(output)],
        cwd=tmp_path,
        env={**os.environ, "PYTHON_BIN": sys.executable},
        capture_output=True,
        text=True,
        timeout=10,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert output.read_bytes() == (EXAMPLE.parent / "index.html").read_bytes()


@pytest.mark.parametrize("task", ["patrol", "pick-place", "sort", "palletize"])
def test_replay_recomputes_saved_metrics(task, tmp_path):
    folder = ROOT / "examples" / task
    output = tmp_path / "index.html"
    metrics = replay(folder / "report.json", output)
    assert read_json(folder / "summary.json") == {
        "passed": True,
        "task": task,
        "metrics": metrics,
    }
    assert "__LAB_DATA__" not in output.read_text()


def test_arm_rejects_mismatched_plan():
    folder = ROOT / "examples/sort"
    report = read_json(folder / "report.json")
    plan = read_json(folder / "plan.json")
    with pytest.raises(ValueError, match="指令"):
        validate_arm(report, dict(plan, instruction="其他任务"))
    plan["actions"][0]["center"][0] += 0.1
    with pytest.raises(ValueError, match="桌面"):
        validate_arm(report, plan)


def test_replay_rejects_unbounded_grid(patrol):
    report, mission = patrol
    mission["bounds"] = [0, 0, 10**20, 5]
    with pytest.raises(ValueError, match="地图"):
        validate_patrol(report, mission)


def test_pick_place_requires_visible_support():
    folder = ROOT / "examples/pick-place"
    report = read_json(folder / "report.json")
    del report["steps"][0]["observations"]["yellow_box"]
    with pytest.raises(ValueError, match="黄盒子"):
        validate_arm(report, read_json(folder / "plan.json"))
