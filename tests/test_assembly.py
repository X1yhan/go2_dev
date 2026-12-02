import importlib.util
from pathlib import Path
import unittest
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET
from arm_bench import grippers

ROOT = Path(__file__).resolve().parents[1]
class AssemblyTests(unittest.TestCase):
    def test_profile_mapping(self):
        p = grippers.PROFILES['parallel_85']
        self.assertAlmostEqual(p.aperture(p.joint_position(.07)), .07)
        self.assertLessEqual(p.joint_position(.085), p.travel)
        with self.assertRaises(ValueError): p.joint_position(.09)
    def test_model_limits_and_tcp(self):
        path=ROOT/'ros2_ws/src/go2_description/scripts/build_arm_model.py'
        spec=importlib.util.spec_from_file_location('builder', path)
        b=importlib.util.module_from_spec(spec); spec.loader.exec_module(b)
        model=b._simple_gripper_children(profile='parallel_85')
        j=model.find("joint[@name='gripper_finger1_joint']/limit")
        self.assertAlmostEqual(float(j.get('upper')),grippers.PROFILES['parallel_85'].travel)
        self.assertIsNotNone(model.find("link[@name='gripper_tcp']"))
    def test_world_xml_well_formed(self):
        ET.parse(ROOT/'ros2_ws/src/go2_description/worlds/arm_bench.sdf')
    def test_all_worlds_well_formed(self):
        for path in (ROOT/'ros2_ws/src').rglob('*.sdf'):
            with self.subTest(path=str(path)): ET.parse(path)

    def test_rm75_loads_the_standalone_gripper_model(self):
        package = ROOT / 'ros2_ws/src/go2_description'
        spec = importlib.util.spec_from_file_location(
            'builder', package / 'scripts/build_arm_model.py')
        builder = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(builder)
        with TemporaryDirectory() as directory:
            arm = Path(directory) / 'arm.urdf'
            arm.write_text('<robot name="rm75"><link name="base_link"/><link name="Link7"/></robot>')
            assembled = ET.fromstring(builder.build(
                '', str(arm), str(package), '', standalone=True,
                gripper='rm75_parallel_85'))
        model = ET.parse(package / 'urdf/rm75_parallel_85.urdf').getroot()
        base = assembled.find("link[@name='gripper_base_link']")
        self.assertEqual(ET.tostring(base), ET.tostring(model.find("link[@name='gripper_base_link']")))
        self.assertGreaterEqual(len(base.findall('collision')), 3)
        for index in (1, 2):
            jaw = assembled.find(f"link[@name='gripper_finger{index}_link']")
            self.assertIsNotNone(jaw.find("collision[@name='contact_pad']"))
            limit = assembled.find(f"joint[@name='gripper_finger{index}_joint']/limit")
            self.assertAlmostEqual(float(limit.get('upper')), grippers.PROFILES['parallel_85'].travel)
        self.assertEqual(assembled.find("joint[@name='tool0_gripper_joint']/parent").get('link'), 'tool0')
        flange = assembled.find("joint[@name='tool0_gripper_joint']/origin")
        tcp = assembled.find("joint[@name='gripper_tcp_joint']/origin")
        self.assertAlmostEqual(sum(float(origin.get('xyz').split()[2]) for origin in (flange, tcp)),
                               grippers.PROFILES['parallel_85'].tcp_offset)
