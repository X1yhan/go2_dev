import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS, ModuleType
import sys
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
class VlaEntryTests(unittest.TestCase):
    def test_initial_run_is_scan_only_before_any_policy_action(self):
        spec=importlib.util.spec_from_file_location('vla_entry',ROOT/'ros2_ws/src/rm75_manipulation/scripts/arm_bench_vla.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        events=[]
        class Parameter:
            def __init__(self,name,value): self.name=name;self.value=value
        class Node:
            def __init__(self,parameter_overrides=None):
                params={p.name:p.value for p in (parameter_overrides or [])}
                self.scan_only=params.get('scan_only',False)
                self.skills=NS(move_to_joint=lambda a:True,grip_to=lambda q:True)
            def run(self): events.append('scan' if self.scan_only else 'grasp');return 0
            def destroy_node(self): pass
        class Cache:
            def __init__(self,*a): pass
            def wait(self): return 1,None,None,[0.]*7+[.05],None
        rclpy=ModuleType('rclpy');rclpy.init=lambda **k:None;rclpy.shutdown=lambda:None
        parameter=ModuleType('rclpy.parameter');parameter.Parameter=Parameter
        grasp=ModuleType('arm_bench.grasp');grasp.VisualGrasp=Node
        capture=ModuleType('arm_bench.capture');capture.ObservationCache=Cache
        modules={'rclpy':rclpy,'rclpy.parameter':parameter,'arm_bench.grasp':grasp,'arm_bench.capture':capture}
        policy=NS(tool_profile='parallel_85',predict=lambda *a:[0.]*7+[.05])
        with patch.dict(sys.modules,modules), patch('arm_bench.policy.SmolVLAAdapter',return_value=policy), patch('arm_bench.policy.urdf_limits',return_value=[(-2,2)]*7), patch.object(sys,'argv',['vla','--checkpoint','/unused','--instruction','抓蓝方块','--steps','1']):
            self.assertEqual(module.main(),0)
        self.assertEqual(events,['scan'])
