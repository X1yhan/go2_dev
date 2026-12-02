import unittest
from arm_bench.execution import StageFailure, checked, validate_drop, carry_height
from arm_bench.objects import OBJECTS

class ExecutionTests(unittest.TestCase):
    def test_failed_stage_stops_before_next_stage(self):
        events=[]
        with self.assertRaises(StageFailure) as err:
            checked(False,'gripper_failed','closing failed')
            events.append('lift')
        self.assertEqual(err.exception.code,'gripper_failed')
        self.assertEqual(events,[])
    def test_drop_cannot_cover_source_or_neighbour(self):
        seen={'blue_cube':(.17,-.11,.035),'red_cube':(.29,-.11,.035)}
        with self.assertRaises(ValueError): validate_drop((.17,-.11,.035),'blue_cube','',seen)
        with self.assertRaises(ValueError): validate_drop((.29,-.11,.035),'blue_cube','',seen)
        validate_drop((.17,.18,.035),'blue_cube','',seen)
    def test_stack_requires_full_support(self):
        seen={'red_cube':(.17,.18,.035)}
        validate_drop((.17,.18,.105),'blue_cube','red_cube',seen)
        with self.assertRaises(ValueError): validate_drop((.20,.18,.105),'blue_cube','red_cube',seen)
    def test_carry_above_stack_and_release(self):
        self.assertGreater(carry_height(.4,[(.17,.18,.2)],.17),.4)
    def test_cartesian_retiming_caps_joint_speed(self):
        from arm_bench.execution import trajectory_times
        times=trajectory_times([[0.]*7,[.3]*7,[.31]*7],[0.,.01,.02])
        self.assertGreaterEqual(times[1]-times[0],2.)
        self.assertTrue(all(b>a for a,b in zip(times,times[1:])))
    def test_tool_rejects_ungraspable_object(self):
        from arm_bench.execution import validate_tool_target
        with self.assertRaises(ValueError): validate_tool_target('yellow_box','parallel_85')
        validate_tool_target('blue_cube','parallel_85')
