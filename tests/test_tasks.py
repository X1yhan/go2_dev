import math
import unittest
from arm_bench import tasks

class TaskTests(unittest.TestCase):
    def test_language_pick_place(self):
        p = tasks.plan_command('把蓝方块放到黄盒子上')
        self.assertEqual((p.actions[0].target, p.actions[0].support), ('blue_cube', 'yellow_box'))

    def test_pallet_bottom_up_with_support(self):
        p = tasks.pallet_plan(['blue_cube', 'red_cube', 'cyan_cube', 'purple_cube'])
        self.assertEqual([a.support for a in p.actions], ['', '', 'blue_cube', 'red_cube'])
        self.assertAlmostEqual(p.actions[2].center[2], .105)
        self.assertEqual(p.actions[0].center[:2], p.actions[2].center[:2])

    def test_invalid_layouts_rejected(self):
        for kwargs in ({'origin': (math.nan, .1)}, {'spacing': .01}, {'columns': 0}, {'origin': (.7, .1)}, {'layers': 8}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                tasks.pallet_plan(['blue_cube', 'red_cube'], **kwargs)
        with self.assertRaises(ValueError):
            tasks.pallet_plan(['blue_cube', 'blue_cube'])

    def test_abort_after_failure(self):
        p = tasks.pallet_plan(['blue_cube', 'red_cube'])
        class Backend:
            def __init__(self): self.calls = []
            def execute(self, a):
                self.calls.append(a)
                return tasks.StepResult(False, 'gripper_failed', 'closing failed')
        b = Backend()
        report = tasks.execute_plan(p, b)
        self.assertFalse(report.ok)
        self.assertEqual(len(b.calls), 1)
        self.assertEqual(report.steps[0].code, 'gripper_failed')

    def test_backend_exception_reported(self):
        class Backend:
            def execute(self, a): raise RuntimeError('controller disconnected')
        r = tasks.execute_plan(tasks.plan_command('抓蓝方块'), Backend())
        self.assertFalse(r.ok)
        self.assertIn('disconnected', r.steps[0].reason)

    def test_json_roundtrip_and_unknown_fields(self):
        p = tasks.pallet_plan(['blue_cube', 'red_cube'])
        self.assertEqual(tasks.TaskPlan.from_dict(p.to_dict()), p)
        bad = p.to_dict(); bad['actions'][0]['shell'] = 'anything'
        with self.assertRaises(ValueError): tasks.TaskPlan.from_dict(bad)

    def test_sort_and_chinese_pallet(self):
        self.assertEqual(len(tasks.plan_command('把方块码垛成2层').actions), 4)
        self.assertEqual(len(tasks.plan_command('把方块分类摆放').actions), 4)
