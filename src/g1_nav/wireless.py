"""Use this checkout to operate PC2 and retain a session on both computers."""
import argparse
from datetime import datetime
import ipaddress
import json
import os
from pathlib import Path
import re
import selectors
import shlex
import shutil
import signal
import subprocess
import sys
import time
import uuid

import yaml
from g1_nav.paths import ROOT


SETTINGS = ROOT / 'config/wireless.yaml'
LOGS = ROOT / 'logs/wireless'


def load_settings():
    config = yaml.safe_load(SETTINGS.read_text())
    if not re.fullmatch(r'[a-z_][a-z0-9_-]*@[0-9.]+', config['pc2']):
        raise ValueError('pc2 必须是 user@IPv4')
    for address in (config['pc2'].split('@')[1], config['computer_ip']):
        parsed = ipaddress.IPv4Address(address)
        if parsed.is_loopback or parsed.is_unspecified or parsed.is_multicast:
            raise ValueError('请填写两台电脑实际的无线 IPv4')
    if config['pc2'].split('@')[1] == config['computer_ip']:
        raise ValueError('两台电脑的无线IP不能相同')
    if not re.fullmatch(r'/[A-Za-z0-9_./-]+', config['project']):
        raise ValueError('project 必须是PC2项目绝对路径')
    if not re.fullmatch(r'[A-Za-z0-9_-]+', config['container']):
        raise ValueError('container 名称无效')
    return config


def profile(local, peer):
    # The same proven UDP + local SHM profile on both sides; only IPs differ.
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
 <transport_descriptors>
  <transport_descriptor><transport_id>wifi</transport_id><type>UDPv4</type>
   <maxInitialPeersRange>32</maxInitialPeersRange><interfaceWhiteList>
    <address>127.0.0.1</address><address>{local}</address>
   </interfaceWhiteList></transport_descriptor>
  <transport_descriptor><transport_id>local</transport_id><type>SHM</type></transport_descriptor>
 </transport_descriptors>
 <participant profile_name="g1_wifi" is_default_profile="true"><rtps>
  <userTransports><transport_id>wifi</transport_id><transport_id>local</transport_id></userTransports>
  <useBuiltinTransports>false</useBuiltinTransports><builtin>
   <initialPeersList><locator><udpv4><address>127.0.0.1</address></udpv4></locator>
    <locator><udpv4><address>{peer}</address></udpv4></locator></initialPeersList>
   <metatrafficUnicastLocatorList><locator/></metatrafficUnicastLocatorList>
  </builtin></rtps></participant>
</profiles>
'''


def ssh(config, command, tty=False):
    return ['ssh', '-tt' if tty else '-T', '-o', 'ConnectTimeout=8',
            config['pc2'], shlex.join(command)]


def configure(config):
    stamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S_%f')
    robot = config['pc2'].split('@')[1]
    # Navigation is stopped by the operator before changing the Wi-Fi profile.
    remote = f'''from pathlib import Path
import shutil
root=Path({config['project']!r})
path=root/'DEFAULT_FASTRTPS_PROFILES.xml'
backup=root/'logs/development'/('wireless_config_'+{stamp!r})
backup.mkdir(parents=True)
if path.exists(): shutil.copy2(path,backup/path.name)
path.write_text({profile(robot,config['computer_ip'])!r})
print('PC2无线XML已保存')
'''
    subprocess.run(ssh(config, ['python3', '-c', remote]), check=True)
    backup = ROOT / 'logs/development' / ('wireless_config_' + stamp)
    backup.mkdir(parents=True)
    for name in ('DEFAULT_FASTRTPS_PROFILES.xml', 'config/hardware.yaml', 'config/camera.yaml'):
        path = ROOT / name
        if path.exists():
            shutil.copy2(path, backup / path.name)
    (ROOT / 'DEFAULT_FASTRTPS_PROFILES.xml').write_text(profile(config['computer_ip'], robot))
    hardware = ROOT / 'config/hardware.yaml'
    # Preserve comments and all navigation/SDK parameters in the existing YAML.
    text = hardware.read_text()
    text, count = re.subn(r'(?m)^(  navigation:)\s*(?:cyclonedds|fastdds)', r'\1 fastdds', text)
    if count != 1:
        raise ValueError('请在本机 hardware.yaml 的 dds 中设置 navigation: fastdds')
    hardware.write_text(text)
    camera = ROOT / 'config/camera.yaml'
    text = camera.read_text()
    text = re.sub(r'(?m)^pc2:.*$', 'pc2: ' + config['pc2'], text)
    text = re.sub(r'(?m)^receiver_address:.*$', 'receiver_address: ' + config['computer_ip'], text)
    camera.write_text(text)
    print('两端无线XML已更新；本机相机地址已更新。PC2的机内网卡、外参、导航参数未改变。')


def session_directory(session):
    if not re.fullmatch(r'[A-Za-z0-9_-]+', session):
        raise ValueError('测试目录名称无效')
    return LOGS / session


def save_latest(session):
    LOGS.mkdir(parents=True, exist_ok=True)
    (LOGS / 'latest.json').write_text(json.dumps({'session': session}, indent=2))


def latest_session():
    return json.loads((LOGS / 'latest.json').read_text())['session']


def record_process(command, directory, env=None):
    """Tee a process; forward Ctrl+C/HUP once and leave time for ROS reports."""
    directory.mkdir(parents=True, exist_ok=True)
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               env=env, start_new_session=True)
    deadline = [None]
    def stop(signum, frame):
        if deadline[0] is None and process.poll() is None:
            deadline[0] = time.monotonic() + 40
            os.killpg(process.pid, signal.SIGINT)
    previous = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    selector = selectors.DefaultSelector()
    selector.register(process.stdout, selectors.EVENT_READ)
    try:
        with (directory / 'console.log').open('ab') as log:
            while selector.get_map():
                if deadline[0] is not None and time.monotonic() > deadline[0]:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    deadline[0] = None
                for key, _ in selector.select(.2):
                    block = os.read(key.fd, 65536)
                    if not block:
                        selector.unregister(key.fileobj)
                        continue
                    log.write(block); log.flush()
                    sys.stdout.buffer.write(block); sys.stdout.buffer.flush()
        return process.wait()
    finally:
        selector.close(); process.stdout.close()
        for s, handler in previous.items(): signal.signal(s, handler)


def remote_record(session, arguments):
    config = yaml.safe_load((ROOT / 'config/hardware.yaml').read_text())
    if config.get('dds', {}).get('navigation') != 'fastdds':
        raise ValueError('PC2无线导航需在 hardware.yaml 设置 dds.navigation: fastdds 并重新生成配置')
    directory = session_directory(session) / 'pc2'
    directory.mkdir(parents=True, exist_ok=False)
    save_latest(session)
    for name in ('hardware.yaml', 'camera.yaml'):
        shutil.copy2(ROOT / 'config' / name, directory / name)
    env = dict(os.environ, ROS_LOG_DIR=str(directory / 'ros'))
    # This entry always records and has no camera/RViz workload on PC2.
    arguments = [a for a in arguments if not a.startswith(
        ('rviz:=', 'camera:=', 'evaluation:=', 'evaluation_dir:='))]
    code = record_process(['bash', str(ROOT / 'scripts/start.sh'), 'navigation', *arguments,
        'rviz:=false', 'camera:=false', 'evaluation:=true',
        'evaluation_dir:=' + str(directory / 'evaluation')], directory, env)
    (directory / 'session.json').write_text(json.dumps(dict(session=session, returncode=code,
        ended_at=datetime.now().astimezone().isoformat(), command_arguments=arguments), ensure_ascii=False, indent=2))
    return code


def fetch(config, session):
    directory = session_directory(session)
    directory.mkdir(parents=True, exist_ok=True)
    source = config['pc2'] + ':' + config['project'] + '/logs/wireless/' + session + '/pc2/'
    code = subprocess.run(['rsync', '-a', '--timeout=15', '-e', 'ssh -o ConnectTimeout=8',
                           source, str(directory / 'pc2') + '/']).returncode
    print('两端记录已保留：' + str(directory) if code == 0 else
          '日志取回未完成。PC2原记录保留，恢复网络后执行 wireless fetch ' + session)
    return code


def start(config, arguments):
    session = datetime.now().strftime('%Y-%m-%d_%H-%M-%S') + '_' + uuid.uuid4().hex[:6]
    directory = session_directory(session) / 'computer'
    directory.mkdir(parents=True)
    save_latest(session)
    shutil.copy2(SETTINGS, directory / 'wireless.yaml')
    (directory / 'session.json').write_text(json.dumps(dict(session=session, pc2=config['pc2'],
        started_at=datetime.now().astimezone().isoformat(), arguments=arguments), ensure_ascii=False, indent=2))
    remote = 'docker start ' + shlex.quote(config['container']) + ' >/dev/null && ' + shlex.join([
        'docker', 'exec', '-it', '-w', config['project'], config['container'],
        'bash', 'scripts/start.sh', 'wireless', '_record', session, *arguments])
    print('本轮记录：' + str(directory.parent), flush=True)
    # SSH owns the terminal so Ctrl+C reaches the container PTY and the recorder.
    command = ['ssh', '-tt', '-o', 'ConnectTimeout=8', config['pc2'], remote]
    code = 255
    try:
        with (directory / 'console.log').open('ab') as log:
            process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            try:
                for block in iter(lambda: process.stdout.read1(65536), b''):
                    log.write(block); log.flush()
                    sys.stdout.buffer.write(block); sys.stdout.buffer.flush()
                code = process.wait()
            except KeyboardInterrupt:
                # Normally handled by the remote PTY; retain local evidence if SSH exits.
                try:
                    process.wait(timeout=45)
                except subprocess.TimeoutExpired:
                    process.terminate(); process.wait(timeout=5)
                code = process.returncode
            finally:
                process.stdout.close()
    finally:
        (directory / 'ended_at.txt').write_text(datetime.now().astimezone().isoformat())
        copied = fetch(config, session)
    return code if code else copied


def view(camera=False):
    session = latest_session()
    directory = session_directory(session) / 'computer'
    from g1_nav.configuration.common import dds_environment
    env = dds_environment('fastdds', domain=42, local_only=False)
    env.update(ROS_LOG_DIR=str(directory / 'rviz_ros'),
               FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT / 'DEFAULT_FASTRTPS_PROFILES.xml'))
    relay = subprocess.Popen(['/usr/bin/python3', '-m', 'g1_nav.camera.camera_relay'], env=env) if camera else None
    try:
        return record_process(['rviz2', '-d', str(ROOT / 'config/rviz/navigation.rviz')], directory / 'rviz', env)
    finally:
        if relay:
            relay.send_signal(signal.SIGINT); relay.wait(timeout=10)


def main():
    if len(sys.argv) >= 3 and sys.argv[1] == '_record':
        return remote_record(sys.argv[2], sys.argv[3:])
    parser = argparse.ArgumentParser(description='本项目无线操作：配置、启动、显示、取回两端日志')
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('configure', help='按 config/wireless.yaml 更新两端无线XML；先退出导航')
    sub.add_parser('start', help='启动PC2导航并保存两端记录；默认不发实机速度')
    p = sub.add_parser('view', help='本机打开RViz，不启动导航'); p.add_argument('--camera', action='store_true')
    p = sub.add_parser('fetch', help='补取PC2记录，默认最近一轮'); p.add_argument('session', nargs='?')
    args, extra = parser.parse_known_args()
    if extra and (args.command != 'start' or any(':=' not in a for a in extra)):
        parser.error('额外参数仅供start使用，格式如 enable_motion:=true')
    if args.command == 'view': return view(args.camera)
    config = load_settings()
    if args.command == 'configure': configure(config); return 0
    if args.command == 'fetch': return fetch(config, args.session or latest_session())
    return start(config, extra)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        raise SystemExit('无线操作失败：' + str(error))
