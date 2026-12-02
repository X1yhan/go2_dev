import importlib.util
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
class LauncherTests(unittest.TestCase):
    def test_help_does_not_require_ros(self):
        p=subprocess.run(['bash',str(ROOT/'scripts/start_arm_bench.sh'),'--help'],capture_output=True,text=True)
        self.assertEqual(p.returncode,0)
        self.assertIn('--task',p.stdout)
    def test_wait_for_readiness_has_real_timeout(self):
        spec=importlib.util.spec_from_file_location('supervisor',ROOT/'scripts/arm_bench_supervisor.py')
        m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
        with self.assertRaises(TimeoutError):
            m.wait_ready(lambda:False,[],timeout=.02,interval=.001)
    def test_scene_is_derived_from_actions(self):
        spec=importlib.util.spec_from_file_location('supervisor',ROOT/'scripts/arm_bench_supervisor.py')
        m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
        from arm_bench.tasks import plan_command
        self.assertTrue(m.needs_pallet_scene(plan_command('palletize')))
        self.assertTrue(m.needs_pallet_scene(plan_command('sort')))
        self.assertFalse(m.needs_pallet_scene(plan_command('把蓝方块放到黄盒子上')))
    def test_cleanup_signals_group_after_leader_exits(self):
        import os
        import signal
        import sys
        import time
        spec=importlib.util.spec_from_file_location('supervisor',ROOT/'scripts/arm_bench_supervisor.py')
        m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
        with tempfile.TemporaryDirectory() as d:
            marker=Path(d)/'stopped'
            child_code='import signal,time,pathlib; signal.signal(signal.SIGINT,lambda *a:(pathlib.Path('+repr(str(marker))+').write_text("stopped"),exit(0))); print("ready",flush=True); time.sleep(30)'
            leader=subprocess.Popen([sys.executable,'-c','import subprocess,sys; p=subprocess.Popen([sys.executable,"-c",sys.argv[1]],stdout=subprocess.PIPE,text=True); p.stdout.readline()',child_code],start_new_session=True)
            try:
                leader.wait(timeout=3)
                m.stop_groups([leader],grace=.5)
                deadline=time.monotonic()+2
                while time.monotonic()<deadline and not marker.exists(): time.sleep(.02)
                self.assertTrue(marker.exists())
            finally:
                try: os.killpg(leader.pid,signal.SIGKILL)
                except ProcessLookupError: pass

    def test_task_scripts_need_no_arguments_and_adapt_to_ssh(self):
        import os
        import shutil
        with tempfile.TemporaryDirectory() as directory:
            scripts = Path(directory)
            for name in ('run_arm_task', 'start_pick_place', 'start_palletize', 'start_sort'):
                shutil.copy2(ROOT / 'scripts' / (name + '.sh'), scripts)
            launcher = scripts / 'start_arm_bench.sh'
            launcher.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$@"\n')
            launcher.chmod(0o755)
            env = dict(os.environ, DISPLAY='', WAYLAND_DISPLAY='')
            for name in ('pick_place', 'palletize', 'sort'):
                start = str(scripts / ('start_' + name + '.sh'))
                self.assertEqual(subprocess.check_output([start], env=env, text=True).splitlines(),
                                 ['--task', name, '--headless'])
                self.assertEqual(subprocess.check_output([start], env=dict(env, DISPLAY=':0'), text=True).splitlines(),
                                 ['--task', name])
