"""Execute production adapter methods with only the ROS transport substituted."""
import ast
from pathlib import Path
import time
from types import SimpleNamespace as NS
import unittest

BASE=Path(__file__).resolve().parents[1]/'ros2_ws/src/rm75_manipulation/scripts/arm_bench'

def method(file, cls, name, globals_):
    tree=ast.parse((BASE/file).read_text())
    c=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name==cls)
    f=next(n for n in c.body if isinstance(n,ast.FunctionDef) and n.name==name)
    module=ast.Module(body=[f],type_ignores=[])
    exec(compile(ast.fix_missing_locations(module),str(BASE/file),'exec'),globals_)
    return globals_[name]

class Future:
    def __init__(self,value): self.value=value
    def done(self): return True
    def result(self): return self.value

class RosBoundaryTests(unittest.TestCase):
    def test_scene_false_response_is_failure(self):
        apply=method('world.py','SceneClient','apply',{'time':time,'rclpy':NS(), 'ApplyPlanningScene':NS(Request=lambda:NS())})
        client=NS(wait_for_service=lambda **kw:True,call_async=lambda _:Future(NS(success=False)))
        self.assertFalse(apply(NS(client=client),object()))

    def test_interruption_cancels_accepted_action(self):
        events=[]
        class Handle:
            accepted=True
            def get_result_async(self): return NS(done=lambda:False)
            def cancel_goal_async(self): events.append('cancel');return Future(None)
        node=NS(get_logger=lambda:NS(error=lambda s:events.append(s)))
        def spin(*args,**kw): raise KeyboardInterrupt()
        ros=NS(spin_once=spin,spin_until_future_complete=lambda *a,**k:None)
        send=method('skills.py','ArmSkills','send',{'time':time,'rclpy':ros})
        client=NS(wait_for_server=lambda **k:True,send_goal_async=lambda g:Future(Handle()))
        with self.assertRaises(KeyboardInterrupt): send(NS(node=node),client,NS(),1)
        self.assertIn('cancel',events)

    def test_aborted_action_cannot_pass_with_success_error_code(self):
        outcome=NS(status=6,result=NS(error_code=0))
        handle=NS(accepted=True,get_result_async=lambda:Future(outcome))
        send=method('skills.py','ArmSkills','send',{'time':time,'rclpy':NS()})
        client=NS(wait_for_server=lambda **kw:True,send_goal_async=lambda g:Future(handle))
        self.assertFalse(send(NS(node=None),client,NS(),0))
    def test_scan_scene_keeps_the_current_target_as_obstacle(self):
        from arm_bench.objects import OBJECTS
        scene=NS(seen={'blue_cube':(.21,0.,.035)})
        captured=[]
        world=NS(table_object=lambda:'table', collision_object=lambda label,*a:label,
                 pose=lambda c:c, diff_scene=lambda objs:objs)
        build=method('grasp.py','VisualGrasp','set_scene',{'world':world,'OBJECTS':OBJECTS})
        node=NS(target_class='blue_cube',scan_only=True,detect_only=False,scene=scene,external_obstacles={},
                scene_client=NS(apply=lambda objects,**k:captured.extend(objects) or True))
        build(node)
        self.assertIn('blue_cube',captured)
    def test_attachment_requires_plugin_acknowledgement(self):
        events=[]
        class Clock:
            tick=0.
            @classmethod
            def monotonic(cls): cls.tick+=1.;return cls.tick
        node=NS(get_logger=lambda:NS(error=events.append,warn=events.append))
        ros=NS(spin_once=lambda *a,**k:None)
        detach=method('skills.py','ArmSkills','detach',{'time':Clock,'rclpy':ros,'subprocess':NS(run=lambda *a,**k:None)})
        skills=NS(node=node,attachment_states={})
        self.assertFalse(detach(skills,'attach','blue_cube'))
        self.assertIn('not acknowledged',events[-1])
        ros.spin_once=lambda *a,**k:skills.attachment_states.__setitem__('blue_cube','attached')
        self.assertTrue(detach(skills,'attach','blue_cube'))

    def test_camera_info_dimensions_and_age_are_checked(self):
        from arm_bench.rgbd import valid_frame_set,stamp_seconds
        def image(width=30,age=0):
            return NS(height=20,width=width,header=NS(stamp=NS(sec=10-age,nanosec=0)),k=[500,0,15,0,500,10,0,0,1])
        check=method('vision.py','VisionFrontend','coherent',{'valid_frame_set':valid_frame_set,'stamp_seconds':stamp_seconds})
        vision=NS(ready=lambda:True,color=image(),depth=image(),detections=image(),camera_info=image(),node=NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=10_000_000_000))))
        self.assertTrue(check(vision))
        vision.camera_info=image(width=60)
        self.assertFalse(check(vision))
        vision.camera_info=image(age=5)
        self.assertFalse(check(vision))
    def test_support_drift_rejected_before_pick(self):
        import math
        from arm_bench import geometry
        from arm_bench.execution import checked, validate_drop, carry_height, StageFailure
        from arm_bench.objects import OBJECTS
        placement=method('grasp.py','VisualGrasp','placement_geometry',
                         {'math':math,'geometry':geometry,'checked':checked,
                          'validate_drop':validate_drop,'carry_height':carry_height})
        scene=NS(best=lambda _: (.22,.18,.035),seen={'blue_cube':(.22,.18,.035)})
        node=NS(place_mode='on_top',place_class='blue_cube',target_class='cyan_cube',
                cfg=OBJECTS['cyan_cube'],place_cfg=OBJECTS['blue_cube'],scene=scene,
                grip_offset=.17,place_clearance=.004,requested_center=(.17,.18,.105),external_obstacles={})
        with self.assertRaises(StageFailure) as error: placement(node)
        self.assertEqual(error.exception.code,'destination_changed')

    def test_empty_moveit_scene_does_not_send_removals(self):
        from arm_bench.objects import OBJECTS
        world = NS(TABLE_ID='table', removal=lambda name: name, diff_scene=list)
        clear = method('grasp.py', 'VisualGrasp', 'clear_scene',
                       {'world': world, 'OBJECTS': OBJECTS})
        applied = []
        client = NS(world_ids=lambda: set(), apply=lambda value, **_: applied.append(value) or True)
        self.assertTrue(clear(NS(scene_client=client)))
        self.assertEqual(applied, [])
        client.world_ids = lambda: {'blue_cube', 'unmanaged'}
        self.assertTrue(clear(NS(scene_client=client)))
        self.assertEqual(applied, [['blue_cube']])

    def test_fresh_waits_for_tf_without_replacing_capture(self):
        frame = NS(header=NS(stamp=1))
        next_frame = NS(header=NS(stamp=2))
        node = NS()
        vision = NS(node=node, base_frame='base', camera_frame='optical',
                    color=None, depth=None, camera_info=None, detections=None,
                    reset=lambda: None)
        vision.coherent = lambda: vision.depth is not None
        attempts = []
        def spin(*args, **kwargs):
            selected = frame if not attempts else next_frame
            vision.color = vision.depth = vision.camera_info = vision.detections = selected
        def can_transform(base, camera, stamp):
            attempts.append(stamp)
            return len(attempts) == 2
        vision.tf_buffer = NS(can_transform=can_transform)
        fresh = method('vision.py', 'VisionFrontend', 'fresh',
                       {'rclpy': NS(spin_once=spin), 'time': time, 'Time': NS(from_msg=lambda stamp: stamp)})
        self.assertTrue(fresh(vision))
        self.assertEqual(attempts, [1, 1])
        self.assertIs(vision.depth, frame)

    def test_simulation_release_retries_until_acknowledged(self):
        messages = []
        class Clock:
            tick = 0.
            @classmethod
            def monotonic(cls):
                cls.tick += 1.
                return cls.tick
        node = NS(get_logger=lambda: NS(error=lambda _: None, warn=lambda _: None))
        skills = NS(node=node, attachment_states={'blue_cube': 'attached'})
        def publish(*args, **kwargs):
            messages.append(args[0])
        def spin(*args, **kwargs):
            if len(messages) >= 2:
                skills.attachment_states['blue_cube'] = 'detached'
        ros = NS(spin_once=spin)
        release = method('skills.py', 'ArmSkills', 'detach',
                         {'time': Clock, 'rclpy': ros,
                          'subprocess': NS(run=publish, SubprocessError=RuntimeError)})
        self.assertTrue(release(skills, 'detach', 'blue_cube'))
        self.assertEqual(len(messages), 2)


def test_pose_replan_only_for_unexecuted_invalid_plan():
    send = method('skills.py', 'ArmSkills', 'send', {'time': time, 'rclpy': NS()})
    for status, code, points, second, expected, count in [
        (6, -2, [], 1, True, 2),
        (6, -2, [], -2, False, 2),
        (6, -2, [1], 1, False, 1),
        (6, -4, [], 1, False, 1),
        (5, -2, [], 1, False, 1),
    ]:
        calls = []

        def submit(goal):
            calls.append(goal)
            val = code if len(calls) == 1 else second
            trajectory = NS(joint_trajectory=NS(points=points),
                            multi_dof_joint_trajectory=NS(points=[]))
            result = NS(error_code=NS(val=val, INVALID_MOTION_PLAN=-2),
                        executed_trajectory=trajectory)
            outcome = NS(status=4 if val == 1 else status, result=result)
            return Future(NS(accepted=True, get_result_async=lambda: Future(outcome)))

        client = NS(wait_for_server=lambda **kw: True, send_goal_async=submit)
        arm = NS(node=NS(get_logger=lambda: NS(warn=lambda msg: None)))
        arm.send = lambda *args: send(arm, *args)
        assert send(arm, client, NS(), 1, retry_invalid_plan=True) is expected
        assert len(calls) == count
