"""ROS adapter for typed tasks. Imports are lazy: planning works without ROS."""
from arm_bench.tasks import StepResult
from arm_bench.execution import validate_tool_target

class RosBackend:
    def __init__(self, gripper_profile='parallel_85', initial_obstacles=None):
        self.gripper_profile = gripper_profile
        self.obstacles = dict(initial_obstacles or {})

    def execute(self, action):
        validate_tool_target(action.target, self.gripper_profile)
        from rclpy.parameter import Parameter
        from arm_bench.grasp import VisualGrasp
        from arm_bench.objects import OBJECTS
        node = VisualGrasp(parameter_overrides=[
            Parameter('target_class', value=action.target),
            Parameter('reliable_rgbd', value=True),
            Parameter('use_table_prior', value=False),
            Parameter('gripper_profile', value=self.gripper_profile)])
        try:
            node.target_class = action.target
            node.cfg = dict(OBJECTS[action.target])
            node.grip_offset = node.cfg['grip_offset']
            node.place_mode = action.mode if action.mode != 'pick' else 'on_top'
            node.place_class = action.support
            node.place_cfg = dict(OBJECTS[action.support]) if action.support else None
            if action.center:
                node.place_xy = action.center[:2]
                if action.mode == 'on_top': node.requested_center = action.center
            node.external_obstacles = dict(self.obstacles)
            from arm_bench.grippers import PROFILES
            node.tool = PROFILES[self.gripper_profile]
            node.open_q = node.tool.travel
            node.close_q = 0.
            node.skills.open_q = node.open_q
            node.set_parameters([Parameter('use_table_prior', value=False)])
            # Add small release clearance to avoid planning exactly on a
            # support's collision surface; the object settles after detach.
            node.place_clearance = .004
            rc = node.run()
            observations = dict(node.scene.seen)
            if node.verified_point:
                observations[action.target] = node.verified_point
            if rc == 0:
                self.obstacles.update(observations)
            return StepResult(rc == 0, 'ok' if rc == 0 else node.failure_code,
                              node.failure or ('completed' if rc == 0 else 'motion or perception failed; inspect ROS log'),
                              observations, node.held_object, node.placement_goal)
        finally:
            node.destroy_node()
