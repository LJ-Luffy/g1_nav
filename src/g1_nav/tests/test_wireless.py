import io
from contextlib import redirect_stdout
import json
import os
from pathlib import Path
import signal
import shlex
import subprocess
import sys
import tarfile
import tempfile
import time
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
import yaml

from g1_nav import wireless
from g1_nav.camera import camera_control
from g1_nav.configuration import common


class WirelessTests(unittest.TestCase):
    def test_configure_migrates_both_sides_to_cyclone_and_preserves_hardware(self):
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            local, peer = Path(folder) / 'computer', Path(folder) / 'pc2'
            original = ('# Keep hardware calibration\nnetwork_interface: eth0\nhost_ip: 192.168.123.164\n'
                        'map_name: user_map\ndds:\n  navigation: fastdds # navigation\n  camera: fastdds\n'
                        'max_forward_speed: 0.3\n')
            for root in (local, peer):
                (root / 'config/generated').mkdir(parents=True)
                (root / 'config/hardware.yaml').write_text(original)
                (root / 'config/camera.yaml').write_text('pc2: old@192.168.1.10\nreceiver_address: 192.168.1.11\n')
                (root / 'DEFAULT_FASTRTPS_PROFILES.xml').write_text('legacy profile')
            commands = []
            def run(command, **kwargs):
                commands.append(command)
                if command[0] == 'ssh':
                    remote = shlex.split(command[-1])[2]
                    exec(compile(remote, '<remote-configure>', 'exec'), {})
                return subprocess.CompletedProcess(command, 0)
            settings = dict(pc2='unitree@192.168.1.20', computer_ip='192.168.1.22',
                            project=str(peer), container='g1-nav')
            with patch.object(wireless, 'ROOT', local), patch.object(wireless.subprocess, 'run', side_effect=run):
                wireless.configure(settings)
            for root, address in ((local, '192.168.1.22'), (peer, '192.168.1.20')):
                hardware = yaml.safe_load((root / 'config/hardware.yaml').read_text())
                self.assertEqual(hardware.pop('dds'), {'navigation': 'cyclonedds', 'camera': 'cyclonedds'})
                expected = yaml.safe_load(original); expected.pop('dds')
                self.assertEqual(hardware, expected)
                self.assertIn('# navigation', (root / 'config/hardware.yaml').read_text())
                xml = ET.fromstring((root / 'config/generated/cyclonedds_wireless.xml').read_text())
                self.assertEqual(xml.findtext('.//NetworkInterfaceAddress'), address)
                self.assertFalse((root / 'DEFAULT_FASTRTPS_PROFILES.xml').exists())
                saved = list((root / 'logs/development').glob('wireless_config_*/DEFAULT_FASTRTPS_PROFILES.xml'))
                self.assertEqual(saved[0].read_text(), 'legacy profile')
            self.assertTrue(any(c[0] == 'docker' and c[-1] == 'config' for c in commands))

    def test_cyclone_profile_is_absolute_and_survives_launch_environment_cleanup(self):
        from launch import LaunchContext
        from g1_nav.bringup.launch_common import dds_launch_actions
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            root = Path(folder)
            profile = root / 'config/generated/cyclonedds_wireless.xml'
            profile.parent.mkdir(parents=True)
            profile.write_text(wireless.profile('192.168.1.22', '192.168.1.20'))
            with patch.object(common, 'ROOT', root):
                with patch.dict(os.environ, ROS_LOG_DIR=str(wireless.ROOT / 'logs/development/ros')):
                    context = LaunchContext()
                context.environment['CYCLONEDDS_URI'] = 'stale-camera-profile'
                context.environment['FASTDDS_DEFAULT_PROFILES_FILE'] = '/stale/profile.xml'
                context.environment['ROS_LOCALHOST_ONLY'] = '1'
                for action in dds_launch_actions({'dds': {'navigation': 'cyclonedds'}, 'ros_domain_id': 45}):
                    action.execute(context)
                self.assertEqual(context.environment['CYCLONEDDS_URI'], profile.resolve().as_uri())
                self.assertEqual(context.environment['RMW_IMPLEMENTATION'], 'rmw_cyclonedds_cpp')
                self.assertEqual(context.environment['ROS_DOMAIN_ID'], '45')
                self.assertEqual(context.environment['ROS_LOCALHOST_ONLY'], '0')
                self.assertNotIn('FASTRTPS_DEFAULT_PROFILES_FILE', context.environment)
                self.assertNotIn('FASTDDS_DEFAULT_PROFILES_FILE', context.environment)
                cyclone = common.dds_environment('cyclonedds', base=context.environment,
                                                 cyclone_uri='camera-profile')
                self.assertNotIn('FASTRTPS_DEFAULT_PROFILES_FILE', cyclone)
                self.assertEqual(cyclone['CYCLONEDDS_URI'], 'camera-profile')
                self.assertNotIn('CYCLONEDDS_URI', common.dds_environment(
                    'cyclonedds', base={}, local_only=True))
            profile.unlink()
            with patch.object(common, 'ROOT', root):
                self.assertNotIn('CYCLONEDDS_URI', common.dds_environment('cyclonedds', base={}))

    def test_mapping_view_works_without_navigation_session_and_uses_mapping_topics(self):
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            root = Path(folder); (root / 'config').mkdir()
            (root / 'config/hardware.yaml').write_text('ros_domain_id: 45\n')
            profile = root / 'config/generated/cyclonedds_wireless.xml'
            profile.parent.mkdir()
            profile.write_text(wireless.profile('192.168.1.22', '192.168.1.20'))
            logs = root / 'logs/wireless'
            with patch.object(wireless, 'ROOT', root), patch.object(common, 'ROOT', root), \
                    patch.object(wireless, 'LOGS', logs), \
                    patch.object(wireless, 'record_process', return_value=0) as record:
                for mapping in (True, False):
                    self.assertEqual(wireless.view(mapping=mapping), 0)
                    command, directory, env = record.call_args.args
                    self.assertEqual(record.call_args.kwargs['shutdown_timeout'], 3.)
                    layout = 'mapping.rviz' if mapping else 'navigation.rviz'
                    self.assertEqual(command, ['rviz2', '-d', str(root / 'config/rviz' / layout)])
                    self.assertEqual(env['ROS_DOMAIN_ID'], '45')
                    self.assertEqual(env['ROS_LOCALHOST_ONLY'], '0')
                    self.assertEqual(env['CYCLONEDDS_URI'], profile.as_uri())
                    self.assertEqual(env['RMW_IMPLEMENTATION'], 'rmw_cyclonedds_cpp')
                    self.assertTrue(directory.is_relative_to(logs))
                self.assertFalse((logs / 'latest.json').exists())
                logs.mkdir(parents=True)
                (logs / 'latest.json').write_text(json.dumps({'session': 'navigation_session'}))
                wireless.view(mapping=True)
                self.assertNotIn('navigation_session', str(record.call_args.args[1]))
                self.assertEqual(wireless.latest_session(), 'navigation_session')
                wireless.view()
                first_view = record.call_args.args[1]
                self.assertEqual(first_view.parent, logs / 'navigation_session/computer/rviz')
                wireless.view()
                self.assertNotEqual(record.call_args.args[1], first_view)

    def test_profile_contains_local_and_remote_discovery_without_robot_ethernet(self):
        root = ET.fromstring(wireless.profile('192.168.1.22', '192.168.1.20'))
        self.assertEqual(root.findtext('.//NetworkInterfaceAddress'), '192.168.1.22')
        self.assertEqual([e.attrib['address'] for e in root.findall('.//Peers/Peer')],
                         ['192.168.1.22', '192.168.1.20'])
        self.assertEqual(root.findtext('.//AllowMulticast'), 'false')
        self.assertEqual(root.findtext('.//ParticipantIndex'), 'auto')

    def test_unsafe_session_path_is_rejected(self):
        for value in ('../maps', '/tmp/result', 'a;exit', ''):
            with self.assertRaises(ValueError): wireless.session_directory(value)

    def test_fetch_preserves_source_and_all_files(self):
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            with patch.object(wireless, 'LOGS', Path(folder)), patch.object(wireless.subprocess, 'run') as run:
                run.return_value.returncode = 0
                config = dict(pc2='unitree@192.168.1.20', project='/home/unitree/g1_nav')
                evaluation = Path(folder) / 'test_session/pc2/evaluation'
                for name, marker in (('nav', 'goals.csv'), ('arm', 'arm_summary.json'), ('old', None)):
                    directory = evaluation / name
                    directory.mkdir(parents=True)
                    (directory / 'report.html').touch()
                    if marker:
                        (directory / marker).touch()
                with redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(wireless.fetch(config, 'test_session'), 0)
                self.assertIn(f'本机导航报告 {evaluation / "nav/report.html"}', output.getvalue())
                self.assertIn(f'本机工位动作报告 {evaluation / "arm/report.html"}', output.getvalue())
                self.assertIn(f'本机报告 {evaluation / "old/report.html"}', output.getvalue())
                command = run.call_args.args[0]
                self.assertNotIn('--delete', command)
                self.assertIn('unitree@192.168.1.20:/home/unitree/g1_nav/logs/wireless/test_session/pc2/', command)

    def test_remote_run_always_records_and_uses_existing_navigation(self):
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            root = Path(folder); (root / 'config').mkdir()
            (root / 'config/hardware.yaml').write_text('dds: {navigation: cyclonedds}\n')
            (root / 'config/camera.yaml').write_text('enable_depth: false\n')
            def emit_logs(command, directory, env):
                (directory/'console.log').write_bytes(b'remote console\r\n')
                ros = Path(env['ROS_LOG_DIR'])
                ros.mkdir()
                (ros/'test.log').write_bytes(b'ROS logging record\n')
                return 0
            with patch.object(wireless, 'ROOT', root), patch.object(wireless, 'LOGS', root / 'logs/wireless'), \
                    patch.object(wireless, 'record_process', side_effect=emit_logs) as record:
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
                self.assertEqual(env['G1_WIRELESS_SESSION'], 'session')
                with tarfile.open(directory/'diagnostics.tar.gz', 'r:gz') as archive:
                    self.assertEqual(archive.extractfile('console.log').read(), b'remote console\r\n')
                    self.assertEqual(archive.extractfile('ros/test.log').read(), b'ROS logging record\n')
                self.assertFalse((directory/'console.log').exists())
                self.assertFalse((directory/'ros').exists())

    def test_local_start_records_ssh_errors_without_duplicating_remote_stdout(self):
        with tempfile.TemporaryDirectory(dir=wireless.ROOT / 'logs/development') as folder:
            root = Path(folder)
            settings = root/'wireless.yaml'
            settings.write_text('pc2: unitree@192.168.1.20\n')
            config = dict(pc2='unitree@192.168.1.20', project='/home/unitree/g1_nav', container='g1-nav')
            error = b'initial diagnostics\n' * 5000 + b'Connection to PC2 closed.\n'
            with patch.object(wireless, 'SETTINGS', settings), patch.object(wireless, 'LOGS', root/'logs'), \
                    patch.object(wireless.subprocess, 'Popen') as popen, patch.object(wireless, 'fetch', return_value=0), \
                    patch.object(wireless.sys, 'stderr', io.TextIOWrapper(io.BytesIO())):
                popen.return_value.stderr = io.BytesIO(error)
                popen.return_value.wait.return_value = 0
                self.assertEqual(wireless.start(config, []), 0)
                self.assertEqual(popen.call_args.kwargs, {'stderr': subprocess.PIPE})
                local = wireless.session_directory(wireless.latest_session())/'computer'
                self.assertEqual((local/'ssh.log').read_bytes(), error[-wireless.SSH_LOG_LIMIT:])
                self.assertFalse((local/'console.log').exists())
                self.assertEqual(json.loads((local/'session.json').read_text())['returncode'], 0)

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

    def test_interrupt_terminates_stuck_child_even_after_stdout_eof(self):
        for close_output, repeat in ((False, False), (True, False), (False, True), (True, True)):
            with self.subTest(close_output=close_output, repeat=repeat), tempfile.TemporaryDirectory(
                    dir=wireless.ROOT / 'logs/development') as folder:
                directory = Path(folder)
                child = directory / 'child.py'
                child.write_text('import os,signal,time\nfrom pathlib import Path\n'
                    'signal.signal(signal.SIGINT,signal.SIG_IGN)\n'
                    'Path(__file__).with_suffix(".pid").write_text(str(os.getpid()))\n'
                    'print("ready",flush=True)\n' +
                    ('os.close(1);os.close(2)\n' if close_output else '') +
                    'while True: time.sleep(.1)\n')
                code = ('from pathlib import Path; from g1_nav.wireless import record_process; import sys; '
                        'sys.exit(record_process([sys.executable,sys.argv[1]],Path(sys.argv[2]),'
                        f'shutdown_timeout={40. if repeat else .3}))')
                process = subprocess.Popen([sys.executable, '-c', code, str(child), str(directory)],
                                           stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
                try:
                    deadline = time.monotonic() + 10
                    while time.monotonic() < deadline:
                        if (directory / 'console.log').exists() and 'ready' in (directory / 'console.log').read_text():
                            break
                        time.sleep(.03)
                    else: self.fail('child did not start')
                    process.send_signal(signal.SIGINT)
                    if repeat:
                        time.sleep(.25)
                        self.assertIsNone(process.poll())
                        process.send_signal(signal.SIGINT)
                    _, error = process.communicate(timeout=2)
                    self.assertEqual(process.returncode, 256 - signal.SIGKILL, error.decode())
                finally:
                    if child.with_suffix('.pid').exists():
                        try: os.killpg(int(child.with_suffix('.pid').read_text()), signal.SIGKILL)
                        except ProcessLookupError: pass
                    if process.poll() is None: process.kill()
                    process.communicate()
