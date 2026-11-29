"""Launch an explicit hardware demo independently of the navigation process."""
import fcntl
import os
import signal
from pathlib import Path
import subprocess
from uuid import uuid4

import yaml

from g1_nav.arms.motion import DEMOS
from g1_nav.bringup.session import CACHE, active_session, process_identity, read_json, write_json
from g1_nav.paths import ROOT


TRIAL = CACHE / 'arm_trial.json'


def snapshot(session_id):
    record = read_json(TRIAL)
    if record.get('session_id') != session_id:
        return dict(session_id=session_id, ready=True, active=False, phase='idle', result=None)
    live = process_identity(record.get('pid', -1)) == tuple(record.get('identity') or ())
    if record.get('active') and not live:
        record.update(active=False, ready=True, result='interrupted', message='测试进程已退出')
    return record


def launch(name, session=None):
    if name not in DEMOS:
        raise ValueError('请选择工位动作')
    session = session or active_session(False)
    identifier = session.get('id') or uuid4().hex
    CACHE.mkdir(parents=True, exist_ok=True)
    (CACHE / identifier).mkdir(exist_ok=True)
    with (CACHE / 'arm_launch.lock').open('a') as lease:
        fcntl.flock(lease, fcntl.LOCK_EX)
        previous = read_json(TRIAL)
        if previous.get('active') and process_identity(previous.get('pid', -1)) == tuple(previous.get('identity') or ()):
            raise RuntimeError('已有手臂测试正在运行')
        trial = uuid4().hex
        directory = Path(session.get('options', {}).get('evaluation_dir', ROOT / 'logs/evaluation'))
        directory.mkdir(parents=True, exist_ok=True)
        config = yaml.safe_load((ROOT / 'config/hardware.yaml').read_text())
        prefix = config['cyclonedds_prefix']
        environment = {**os.environ, 'G1_NAV_SESSION_ID': identifier, 'CYCLONEDDS_HOME': prefix,
                       'LD_LIBRARY_PATH': str(Path(prefix) / 'lib') + ':' + os.environ.get('LD_LIBRARY_PATH', ''),
                       'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1', 'MKL_NUM_THREADS': '1',
                       'ROS_LOG_DIR': str(directory / ('arm_' + trial) / 'ros')}
        with (directory / ('arm_' + trial + '.log')).open('w') as output:
            process = subprocess.Popen(['/usr/bin/python3', '-m', 'g1_nav.arms.runner', name,
                                        '--id', trial, '--output-dir', str(directory)],
                                       cwd=ROOT, env=environment, stdin=subprocess.DEVNULL,
                                       stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
        write_json(TRIAL, dict(id=trial, session_id=identifier, demo=name, phase='starting',
                              phase_label='正在启动独立测试', active=True, ready=False, result=None,
                              pid=process.pid, identity=process_identity(process.pid)))
    return dict(id=trial, label=DEMOS[name], session_id=identifier)


def stop(session_id):
    record = read_json(TRIAL)
    if record.get('session_id') == session_id and record.get('active') and (
            process_identity(record.get('pid', -1)) == tuple(record.get('identity') or ())):
        os.kill(record['pid'], signal.SIGINT)
    return dict(accepted=True, message='正在结束手臂测试并归还上肢控制权')
