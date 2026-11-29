"""Start and finish local navigation launches without closing the dashboard."""
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import threading
import time
from urllib.parse import quote

from g1_nav.bringup.session import active_session, finish_session
from g1_nav.paths import ROOT


class Runtime:
    def __init__(self, bridge, reports_dir):
        self.bridge, self.reports_dir = bridge, reports_dir
        self.simulation = getattr(bridge, 'simulation', False) is True
        self.lock = threading.Lock()
        self.operation = None
        self.error = None
        self.process = None
        self.log = None
        self.zero_confirmed = None

    def snapshot(self):
        with self.lock:
            session = active_session(self.simulation)
            if self.process is not None and self.process.poll() is not None:
                if self.process.returncode and not session.get('running'):
                    self.error = f'导航启动或运行退出，请查看 {self.log}'
                self.process = None
            report = session.get('report', {})
            directory = Path(report.get('directory', ''))
            if report.get('phase') == 'ready' and directory.parent == self.reports_dir:
                report['url'] = f'/reports/{quote(directory.name, safe="")}/report.html'
            elif report.get('phase') == 'ready' and directory.is_relative_to(ROOT / 'logs'):
                report['url'] = f'/session-reports/{session["id"]}/report.html'
            starting = self.process is not None and not session.get('running')
            return dict(session=session, operation=self.operation or ('starting' if starting else None),
                        error=self.error, simulation=self.simulation,
                        can_start=not self.operation and not starting and not session.get('running'),
                        can_finish=not self.operation and session.get('running', False),
                        zero_confirmed=self.zero_confirmed)

    def options(self, values):
        if not isinstance(values, dict):
            raise ValueError('请选择启动设置')
        allowed = {'scene', 'pedestrians', 'gui', 'locomotion'} if self.simulation else set()
        if set(values)-allowed:
            raise ValueError('启动设置包含不支持的选项')
        for key, value in values.items():
            if key == 'scene':
                if value not in ('normal', 'complex', '305'):
                    raise ValueError('请选择普通、复杂或 305 场景')
            elif key == 'locomotion':
                if value not in ('unitree_29', 'gr00t_decoupled'):
                    raise ValueError('请选择仿真控制器')
            elif type(value) is not bool:
                raise ValueError(f'{key} 需要为开或关')
        defaults = dict(scene='normal', pedestrians=True, gui=False) if self.simulation else {}
        return {**defaults, **values}

    def begin(self, action, data):
        options = self.options(data.get('options', {})) if action in ('start', 'restart') else None
        with self.lock:
            state = active_session(self.simulation)
            if self.operation or (self.process is not None and self.process.poll() is None and not state.get('running')):
                raise RuntimeError('正在启动或结束导航，请等待完成')
            if action == 'start':
                if state.get('running'):
                    raise RuntimeError('导航已经运行')
            elif not state.get('running') or data.get('session_id') != state.get('id'):
                raise RuntimeError('导航会话已变化，请刷新后再操作')
            self.operation = 'starting' if action == 'start' else 'stopping'
            self.error = None
            self.zero_confirmed = None
            threading.Thread(target=self.work, args=(action, state, options), name='g1-web-session', daemon=True).start()
        return {'accepted': True}

    def work(self, action, session, options):
        try:
            if action != 'start':
                try:
                    self.zero_confirmed = self.bridge.finish_goals(session['id'])
                except (OSError, RuntimeError, ValueError):
                    # The launch can still stop its command bridge if a ROS service has disappeared.
                    self.zero_confirmed = False
                finish_session(session['id'])
                deadline = time.monotonic()+40.
                while True:
                    current = active_session(self.simulation)
                    if not current.get('running') or current.get('id') != session['id']:
                        break
                    if time.monotonic() > deadline:
                        raise RuntimeError('导航仍在退出，请查看运行终端或日志')
                    time.sleep(.2)
            if action in ('start', 'restart'):
                with self.lock:
                    self.operation = 'starting'
                if action == 'restart':
                    previous = session.get('options', {})
                    options = {**previous, **options}
                    if self.simulation and options['scene'] != previous.get('scene'):
                        for key in ('doors', 'door_seed', 'map_source'):
                            options.pop(key, None)
                command = ['bash', str(ROOT/'scripts/start.sh'), 'simulation' if self.simulation else 'navigation']
                launch_options = {**options, 'rviz': False}
                launch_options.pop('rviz_on_computer', None)
                if not self.simulation:
                    launch_options['enable_motion'] = True
                command += [f'{key}:={str(value).lower() if type(value) is bool else value}' for key, value in launch_options.items()]
                command += [f'evaluation_dir:={self.reports_dir}']
                # Each launch writes its own log; its report has an independent exact directory.
                folder = self.reports_dir / datetime.now().strftime('web_%Y%m%d_%H%M%S_%f')
                folder.mkdir(parents=True)
                self.log = folder/'launch.log'
                (folder/'command.json').write_text(json.dumps(command, ensure_ascii=False, indent=2))
                with self.log.open('w') as output:
                    if not self.simulation:
                        subprocess.run(['bash', str(ROOT/'scripts/start.sh'), 'config'], cwd=ROOT,
                            stdout=output, stderr=subprocess.STDOUT, check=True)
                    process = subprocess.Popen(command, cwd=ROOT, start_new_session=True,
                        stdout=output, stderr=subprocess.STDOUT,
                        env={**os.environ, 'ROS_LOG_DIR': str(folder/'ros')})
                    self.process = process
                deadline = time.monotonic()+45.
                while True:
                    current = active_session(self.simulation)
                    if current.get('running') and current.get('id') != session.get('id'):
                        break
                    if process.poll() is not None:
                        raise RuntimeError(f'导航启动失败，请查看 {self.log}')
                    if time.monotonic() > deadline:
                        raise RuntimeError(f'导航尚未就绪，请查看 {self.log}')
                    time.sleep(.2)
        except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
            self.error = str(error)
        finally:
            with self.lock:
                self.operation = None
