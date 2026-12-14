from pathlib import Path

from scripts.stop_simulations import Process, simulation_processes


ROOT = Path("/home/han/go2_dev")


def proc(pid, parent, *argv, cwd="/home/han"):
    return Process(pid, parent, "1", argv, Path(cwd))


def test_selects_simulation_trees_and_orphans_without_matching_shell_commands():
    processes = {
        10: proc(10, 1, "/usr/bin/python3", "/opt/ros/humble/bin/ros2", "launch",
                 "go2_navigation", "go2_patrol.launch.py"),
        11: proc(11, 10, "/opt/ros/humble/lib/rviz2/rviz2"),
        12: proc(12, 11, "/bin/sleep", "100"),
        20: proc(20, 1, "ign gazebo -s -r /tmp/world.sdf   "),
        21: proc(21, 1, "gz", "sim", "-g"),
        22: proc(22, 1, "/usr/bin/gzserver"),
        23: proc(23, 1, "python3", str(ROOT / "scripts/arm_bench_supervisor.py")),
        24: proc(24, 1, "python3", str(ROOT / "ros2_ws/install/go2_navigation/lib/go2_navigation/go2_patrol_node.py")),
        25: proc(25, 1, "ros2", "launch", "another_pkg", "sim.launch.py"),
        26: proc(26, 25, "ign", "gazebo", "test.sdf"),
        30: proc(30, 1, "/bin/bash", "-c", "ign gazebo; scripts/kill.sh"),
        31: proc(31, 1, "ros2", "launch", "go2_vision", "yolo_d435i.launch.py"),
        32: proc(32, 1, "rviz2", "-d", "/tmp/hardware.rviz"),
    }
    assert set(simulation_processes(processes, ROOT)) == set(range(10, 13)) | set(range(20, 27))


def test_protected_ancestors_are_never_signalled():
    processes = {10: proc(10, 1, "ign", "gazebo"), 11: proc(11, 10, "sleep", "10")}
    assert set(simulation_processes(processes, ROOT, {10})) == {11}


def test_go2_bridge_orphan_matches_known_world_and_hardware_bridge_survives():
    executable = "/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge"
    processes = {
        10: proc(10, 1, executable, "/world/go2_patrol/set_pose@ros_gz_interfaces/srv/SetEntityPose"),
        11: proc(11, 1, executable, "/hardware/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model"),
    }
    assert set(simulation_processes(processes, ROOT)) == {10}
