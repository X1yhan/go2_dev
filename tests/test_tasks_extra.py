import unittest
from arm_bench.tasks import plan_command, TaskPlan, TaskAction

class ExtraTasks(unittest.TestCase):
    def test_named_colored_cubes(self):
        self.assertEqual(plan_command('把红方块放到蓝方块上').actions[0].target,'red_cube')
    def test_unknown_pallet_geometry_is_not_silently_ignored(self):
        with self.assertRaises(ValueError): plan_command('码垛到危险区域一百层')
    def test_plan_validates_existing_slot_collisions(self):
        with self.assertRaises(ValueError):
            TaskPlan('bad', (TaskAction('blue_cube','on_table',center=(.17,.18,.035)),
                             TaskAction('red_cube','on_table',center=(.17,.18,.035))))
    def test_non_object_json_rejected(self):
        for value in (None, [], 'bad'):
            with self.subTest(value=value), self.assertRaises(ValueError): TaskPlan.from_dict(value)
    def test_beside_center_not_accepted_and_ignored(self):
        with self.assertRaises(ValueError): TaskAction('blue_cube','beside','yellow_box',(.25,-.1,.035))
