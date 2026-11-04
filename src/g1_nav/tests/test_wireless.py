import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
import yaml

from g1_nav import wireless
from g1_nav.camera import camera_control


class WirelessTests(unittest.TestCase):
    def test_profile_contains_local_and_remote_discovery_without_robot_ethernet(self):
        root = ET.fromstring(wireless.profile('192.168.1.22', '192.168.1.20'))
        ns = {'d': 'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
        self.assertEqual([e.text for e in root.findall('.//d:interfaceWhiteList/d:address', ns)],
                         ['127.0.0.1', '192.168.1.22'])
        self.assertEqual([e.text for e in root.findall('.//d:initialPeersList//d:address', ns)],
                         ['127.0.0.1', '192.168.1.20'])

    def test_unsafe_session_path_is_rejected(self):
        for value in ('../maps', '/tmp/result', 'a;exit', ''):
            with self.assertRaises(ValueError): wireless.session_directory(value)

    def test_fetch_preserves_source_and_all_files(self):
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            with patch.object(wireless, 'LOGS', Path(folder)), patch.object(wireless.subprocess, 'run') as run:
                run.return_value.returncode = 0
                config = dict(pc2='unitree@192.168.1.20', project='/home/unitree/g1_nav')
                self.assertEqual(wireless.fetch(config, 'test_session'), 0)
                command = run.call_args.args[0]
                self.assertNotIn('--delete', command)
                self.assertIn('unitree@192.168.1.20:/home/unitree/g1_nav/logs/wireless/test_session/pc2/', command)

    def test_remote_run_always_records_and_uses_existing_navigation(self):
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            root = Path(folder); (root / 'config').mkdir()
            (root / 'config/hardware.yaml').write_text('dds: {navigation: fastdds}\n')
            (root / 'config/camera.yaml').write_text('enable_depth: false\n')
            with patch.object(wireless, 'ROOT', root), patch.object(wireless, 'LOGS', root / 'logs/wireless'), \
                    patch.object(wireless, 'record_process', return_value=0) as record:
                wireless.remote_record('session', ['enable_motion:=true', 'evaluation:=false', 'camera:=true'])
                command, directory, env = record.call_args.args
                self.assertIn('navigation', command)
                self.assertIn('enable_motion:=true', command)
                self.assertIn('camera:=false', command)
                self.assertIn('evaluation:=true', command)
                self.assertNotIn('evaluation:=false', command)
                self.assertTrue((directory / 'hardware.yaml').is_file())
                self.assertEqual(json.loads((directory / 'session.json').read_text())['returncode'], 0)
                self.assertEqual(env['ROS_LOG_DIR'], str(directory / 'ros'))

    def test_interrupt_leaves_time_for_child_report_and_flushes_console(self):
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            directory = Path(folder)
            child = directory / 'child.py'
            child.write_text('import signal,time\nfrom pathlib import Path\n'
                'def stop(*_):\n Path(__file__).with_suffix(".report").write_text("closed")\n raise SystemExit(0)\n'
                'signal.signal(signal.SIGINT,stop)\nprint("ready",flush=True)\nwhile True: time.sleep(.1)\n')
            code = 'from pathlib import Path; from g1_nav.wireless import record_process; import sys; '
            code += 'sys.exit(record_process([sys.executable,sys.argv[1]],Path(sys.argv[2])))'
            process = subprocess.Popen([sys.executable, '-c', code, str(child), str(directory)],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
            try:
                deadline = time.monotonic() + 10
                while time.monotonic() < deadline:
                    if (directory / 'console.log').exists() and 'ready' in (directory / 'console.log').read_text(): break
                    time.sleep(.03)
                else: self.fail('child did not start')
                process.send_signal(signal.SIGINT)
                _, error = process.communicate(timeout=8)
                self.assertEqual(process.returncode, 0, error.decode())
                self.assertEqual(child.with_suffix('.report').read_text(), 'closed')
                self.assertIn('ready', (directory / 'console.log').read_text())
            finally:
                if process.poll() is None: process.kill(); process.communicate()

    def test_optional_camera_streams_reach_service_parameters(self):
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            path = Path(folder) / 'camera.yaml'
            config = yaml.safe_load((wireless.ROOT / 'config/camera.yaml').read_text())
            config.update(enable_depth=True, align_depth=True, enable_pointcloud=True,
                          enable_infra1=True, enable_gyro=True)
            path.write_text(yaml.safe_dump(config))
            loaded = camera_control.load_config(path)
            files = camera_control.service_files(loaded)
            params = yaml.safe_load(files[loaded['workspace'] + '/g1_camera_params.yaml'][0])['/camera/camera']['ros__parameters']
            for key in ('align_depth.enable', 'pointcloud.enable', 'enable_infra1', 'enable_gyro'):
                self.assertIs(params[key], True)
            config['enable_depth'] = False; path.write_text(yaml.safe_dump(config))
            with self.assertRaises(ValueError): camera_control.load_config(path)
