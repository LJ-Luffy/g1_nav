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
import tarfile
import tempfile
import time
import uuid

import yaml
from g1_nav.paths import ROOT


SETTINGS = ROOT / 'config/wireless.yaml'
LOGS = ROOT / 'logs/wireless'
SSH_LOG_LIMIT = 64 * 1024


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
    # Explicit peers avoid depending on Wi-Fi multicast. Limit UDP datagrams
    # to the link MTU, including large maps, robot descriptions and clouds.
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS><Domain id="any">
 <General>
  <NetworkInterfaceAddress>{local}</NetworkInterfaceAddress>
  <AllowMulticast>false</AllowMulticast>
  <MaxMessageSize>1400B</MaxMessageSize><FragmentSize>1280B</FragmentSize>
 </General>
 <Discovery>
  <ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>80</MaxAutoParticipantIndex>
  <Peers><Peer address="{local}"/><Peer address="{peer}"/></Peers>
 </Discovery>
</Domain></CycloneDDS>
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
import re
import subprocess
root=Path({config['project']!r})
path=root/'config/generated/cyclonedds_wireless.xml'
backup=root/'logs/development'/('wireless_config_'+{stamp!r})
backup.mkdir(parents=True)
if path.exists(): shutil.copy2(path,backup/path.name)
shutil.copytree(root/'config/generated',backup/'generated',dirs_exist_ok=True)
hardware=root/'config/hardware.yaml'
shutil.copy2(hardware,backup/'hardware.yaml')
text,count=re.subn(r'(?m)^(  (?:navigation|camera):)[ \\t]*(?:cyclonedds|fastdds)(?=\\s|$)',r'\\1 cyclonedds',hardware.read_text())
if count != 2: raise ValueError('PC2 hardware.yaml 的 dds 需要 navigation 和 camera 两项')
hardware.write_text(text)
path.parent.mkdir(parents=True,exist_ok=True)
path.write_text({profile(robot,config['computer_ip'])!r})
subprocess.run(['docker','start',{config['container']!r}],check=True,stdout=subprocess.DEVNULL)
subprocess.run(['docker','exec','-w',str(root),{config['container']!r},'bash','scripts/start.sh','config'],check=True)
legacy=root/'DEFAULT_FASTRTPS_PROFILES.xml'
if legacy.exists(): shutil.move(str(legacy),str(backup/legacy.name))
print('PC2 CycloneDDS无线XML及运行配置已保存')
'''
    subprocess.run(ssh(config, ['python3', '-c', remote]), check=True)
    backup = ROOT / 'logs/development' / ('wireless_config_' + stamp)
    backup.mkdir(parents=True)
    for name in ('config/generated/cyclonedds_wireless.xml', 'config/hardware.yaml', 'config/camera.yaml'):
        path = ROOT / name
        if path.exists():
            shutil.copy2(path, backup / path.name)
    path = ROOT / 'config/generated/cyclonedds_wireless.xml'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(profile(config['computer_ip'], robot))
    hardware = ROOT / 'config/hardware.yaml'
    # Preserve comments and all navigation/SDK parameters in the existing YAML.
    text = hardware.read_text()
    text, count = re.subn(r'(?m)^(  (?:navigation|camera):)[ \t]*(?:cyclonedds|fastdds)(?=\s|$)',
                          r'\1 cyclonedds', text)
    if count != 2:
        raise ValueError('本机 hardware.yaml 的 dds 需要 navigation 和 camera 两项')
    hardware.write_text(text)
    camera = ROOT / 'config/camera.yaml'
    text = camera.read_text()
    text = re.sub(r'(?m)^pc2:.*$', 'pc2: ' + config['pc2'], text)
    text = re.sub(r'(?m)^receiver_address:.*$', 'receiver_address: ' + config['computer_ip'], text)
    camera.write_text(text)
    legacy = ROOT / 'DEFAULT_FASTRTPS_PROFILES.xml'
    if legacy.exists():
        shutil.move(str(legacy), str(backup / legacy.name))
    print('两端已统一CycloneDDS，无线XML和本机相机地址已更新。PC2的机内网卡、外参、导航参数未改变。')


def session_directory(session):
    if not re.fullmatch(r'[A-Za-z0-9_-]+', session):
        raise ValueError('测试目录名称无效')
    return LOGS / session


def save_latest(session):
    LOGS.mkdir(parents=True, exist_ok=True)
    (LOGS / 'latest.json').write_text(json.dumps({'session': session}, indent=2))


def latest_session():
    return json.loads((LOGS / 'latest.json').read_text())['session']


def record_process(command, directory, env=None, *, shutdown_timeout=40.):
    """Tee an owned process group; allow bounded cleanup, then force exit."""
    directory.mkdir(parents=True, exist_ok=True)
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               env=env, start_new_session=True)
    deadline = [None]
    def send(signum):
        try:
            os.killpg(process.pid, signum)
        except ProcessLookupError:
            pass
    def stop(signum, frame):
        if deadline[0] is None:
            deadline[0] = time.monotonic() + shutdown_timeout
            send(signal.SIGINT)
        else:
            # A second interrupt explicitly asks to skip graceful cleanup.
            deadline[0] = time.monotonic()
    previous = {s: signal.signal(s, stop) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    selector = selectors.DefaultSelector()
    selector.register(process.stdout, selectors.EVENT_READ)
    try:
        with (directory / 'console.log').open('ab') as log:
            # Closing stdout does not imply exit. Keep checking the deadline
            # until the process exits AND all its output has been drained.
            while selector.get_map() or process.poll() is None:
                if deadline[0] is not None and time.monotonic() > deadline[0]:
                    send(signal.SIGKILL)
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


def archive_process_logs(directory):
    """Bundle the console and ROS files of a finished, owned process."""
    sources = [path for path in (directory / 'console.log', directory / 'ros') if path.exists()]
    if not sources:
        return
    target = directory / 'diagnostics.tar.gz'
    if target.exists():
        return
    try:
        with tempfile.TemporaryDirectory(prefix='.diagnostics-', dir=directory) as folder:
            archive_path = Path(folder) / target.name
            with tarfile.open(archive_path, 'w:gz', compresslevel=5) as archive:
                for path in sources:
                    archive.add(path, arcname=path.name)
            archive_path.replace(target)
    except (OSError, tarfile.TarError) as error:
        print(f'日志打包失败，原日志已保留于 {directory}（{error}）', file=sys.stderr)
        return
    for path in sources:
        try:
            if path.is_dir() and not path.is_symlink():
                shutil.rmtree(path)
            else:
                path.unlink()
        except OSError as error:
            print(f'日志已打包，临时文件清理失败（{error}）', file=sys.stderr)


def remote_record(session, arguments):
    config = yaml.safe_load((ROOT / 'config/hardware.yaml').read_text())
    if config.get('dds', {}).get('navigation') != 'cyclonedds':
        raise ValueError('PC2无线导航需在 hardware.yaml 设置 dds.navigation: cyclonedds 并重新生成配置')
    directory = session_directory(session) / 'pc2'
    directory.mkdir(parents=True, exist_ok=False)
    save_latest(session)
    for name in ('hardware.yaml', 'camera.yaml'):
        shutil.copy2(ROOT / 'config' / name, directory / name)
    env = dict(os.environ, ROS_LOG_DIR=str(directory / 'ros'), G1_WIRELESS_SESSION=session)
    # This entry always records and has no camera/RViz workload on PC2.
    arguments = [a for a in arguments if not a.startswith(
        ('rviz:=', 'camera:=', 'evaluation:=', 'evaluation_dir:='))]
    code = record_process(['bash', str(ROOT / 'scripts/start.sh'), 'navigation', *arguments,
        'rviz:=false', 'camera:=false', 'evaluation:=true',
        'evaluation_dir:=' + str(directory / 'evaluation')], directory, env)
    archive_process_logs(directory)
    (directory / 'session.json').write_text(json.dumps(dict(session=session, returncode=code,
        ended_at=datetime.now().astimezone().isoformat(), command_arguments=arguments), ensure_ascii=False, indent=2))
    return code


def fetch(config, session):
    directory = session_directory(session)
    directory.mkdir(parents=True, exist_ok=True)
    source = config['pc2'] + ':' + config['project'] + '/logs/wireless/' + session + '/pc2/'
    code = subprocess.run(['rsync', '-az', '--timeout=15', '-e', 'ssh -o ConnectTimeout=8',
                           source, str(directory / 'pc2') + '/']).returncode
    if code == 0:
        print('两端记录已保留：' + str(directory))
        for report in sorted((directory / 'pc2' / 'evaluation').glob('*/report.html')):
            if (report.parent / 'arm_summary.json').is_file():
                label = '本机工位动作报告'
            elif (report.parent / 'goals.csv').is_file():
                label = '本机导航报告'
            else:
                label = '本机报告'
            print(f'{label} {report}')
    else:
        print('日志取回未完成。PC2原记录保留，恢复网络后执行 wireless fetch ' + session)
    return code


def start(config, arguments):
    session = datetime.now().strftime('%Y-%m-%d_%H-%M-%S') + '_' + uuid.uuid4().hex[:6]
    directory = session_directory(session) / 'computer'
    directory.mkdir(parents=True)
    save_latest(session)
    shutil.copy2(SETTINGS, directory / 'wireless.yaml')
    metadata = dict(session=session, pc2=config['pc2'],
                    started_at=datetime.now().astimezone().isoformat(), arguments=arguments)
    session_file = directory / 'session.json'
    session_file.write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
    remote = 'docker start ' + shlex.quote(config['container']) + ' >/dev/null && ' + shlex.join([
        'docker', 'exec', '-it', '-w', config['project'], config['container'],
        'bash', 'scripts/start.sh', 'wireless', '_record', session, *arguments])
    print('本轮记录：' + str(directory.parent), flush=True)
    # SSH owns the terminal so Ctrl+C reaches the container PTY and the recorder.
    command = ['ssh', '-tt', '-o', 'ConnectTimeout=8', config['pc2'], remote]
    code = 255
    ssh_log = bytearray()
    try:
        # Remote PTY output goes directly to this terminal. PC2 already records
        # it, while the separate SSH stderr contains local connection messages.
        process = subprocess.Popen(command, stderr=subprocess.PIPE)
        try:
            for block in iter(lambda: process.stderr.read1(65536), b''):
                sys.stderr.buffer.write(block)
                sys.stderr.buffer.flush()
                ssh_log.extend(block)
                del ssh_log[:-SSH_LOG_LIMIT]
            code = process.wait()
        except KeyboardInterrupt:
            # Normally handled by the remote PTY; allow the recorder to close.
            try:
                process.wait(timeout=45)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=5)
            code = process.returncode
        finally:
            process.stderr.close()
    finally:
        metadata.update(ended_at=datetime.now().astimezone().isoformat(), returncode=code)
        try:
            session_file.write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
            if ssh_log:
                (directory / 'ssh.log').write_bytes(ssh_log)
        except OSError as error:
            print(f'本机连接记录写入失败（{error}）', file=sys.stderr)
        copied = fetch(config, session)
    return code if code else copied


def view(camera=False, mapping=False, directory=None):
    try:
        session = latest_session() if not mapping else None
    except FileNotFoundError:
        session = None
    if session is None:
        # SSH-started mapping has no wireless navigation session to attach to.
        kind = 'mapping_view' if mapping else 'navigation_view'
        session = kind + '_' + datetime.now().strftime('%Y-%m-%d_%H-%M-%S') + '_' + uuid.uuid4().hex[:6]
    directory = Path(directory) if directory else session_directory(session) / 'computer' / 'rviz' / uuid.uuid4().hex[:8]
    from g1_nav.configuration.common import dds_environment
    if not (ROOT / 'config/generated/cyclonedds_wireless.xml').is_file():
        raise ValueError('无线XML缺失，请先运行 bash scripts/start.sh wireless configure')
    hardware = yaml.safe_load((ROOT / 'config/hardware.yaml').read_text())
    env = dds_environment('cyclonedds', domain=hardware['ros_domain_id'], local_only=False)
    env['ROS_LOG_DIR'] = str(directory / 'ros')
    relay = subprocess.Popen(['/usr/bin/python3', '-m', 'g1_nav.camera.camera_relay'],
                             env=env, start_new_session=True) if camera else None
    try:
        layout = 'mapping.rviz' if mapping else 'navigation.rviz'
        return record_process(['rviz2', '-d', str(ROOT / 'config/rviz' / layout)],
                              directory, env, shutdown_timeout=3.)
    finally:
        if relay:
            relay.send_signal(signal.SIGINT)
            try:
                relay.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(relay.pid, signal.SIGKILL)
                relay.wait()
        archive_process_logs(directory)


def main():
    if len(sys.argv) >= 3 and sys.argv[1] == '_record':
        return remote_record(sys.argv[2], sys.argv[3:])
    parser = argparse.ArgumentParser(description='本项目无线操作：配置、启动、显示、取回两端日志')
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('configure', help='按 config/wireless.yaml 更新两端无线XML；先退出导航')
    sub.add_parser('start', help='启动PC2导航并保存两端记录；默认不发实机速度')
    p = sub.add_parser('view', help='本机打开RViz，不启动建图或导航')
    p.add_argument('--camera', action='store_true')
    p.add_argument('--mapping', action='store_true', help='查看PC2建图；不要求先运行wireless start')
    p.add_argument('--output-dir', type=Path)
    p = sub.add_parser('fetch', help='补取PC2记录，默认最近一轮'); p.add_argument('session', nargs='?')
    args, extra = parser.parse_known_args()
    if extra and (args.command != 'start' or any(':=' not in a for a in extra)):
        parser.error('额外参数仅供start使用，格式如 enable_motion:=true')
    if args.command == 'view': return view(args.camera, args.mapping, args.output_dir)
    config = load_settings()
    if args.command == 'configure':
        configure(config)
        return 0
    if args.command == 'fetch': return fetch(config, args.session or latest_session())
    return start(config, extra)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
        raise SystemExit('无线操作失败：' + str(error))
