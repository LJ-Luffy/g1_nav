#!/usr/bin/env python3
"""从导航电脑管理PC2相机服务，检查原始图像是否实际到达。"""
from g1_nav.paths import ROOT
import argparse
import ipaddress
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile
import time
import uuid

import yaml

from g1_nav.configuration.common import dds_settings, dds_rmw, dds_environment, require_dds


SERVICE = 'g1-camera.service'
MARKER = '# Managed by g1_nav camera setup.'
DISPLAY_TOPIC = '/g1_camera/image_raw'


def camera_dds_uri(config, *, remote=False):
    if not remote and config.get('cyclonedds_uri'):
        return config['cyclonedds_uri']
    # Keep UDP datagrams below the Ethernet MTU. Megabyte raw images are split
    # by DDS rather than occupying the kernel's shared IP reassembly queues.
    address = config['pc2'].split('@', 1)[1] if remote else config.get('receiver_address', 'auto')
    try:
        address = str(ipaddress.IPv4Address(address))
    except ipaddress.AddressValueError:
        address = 'auto'
    interface = '' if address == 'auto' else '<NetworkInterfaceAddress>' + address + '</NetworkInterfaceAddress>'
    return ('<CycloneDDS><Domain id="any"><General>' + interface +
            '<MaxMessageSize>1400B</MaxMessageSize><FragmentSize>1280B</FragmentSize>'
            '</General></Domain></CycloneDDS>')


def load_config(path, hardware_path=None):
    config = yaml.safe_load(path.read_text())
    if not isinstance(config, dict):
        raise ValueError('相机配置必须是 YAML 字典')
    if not re.fullmatch(r'[a-z_][a-z0-9_-]*@[A-Za-z0-9.-]+', config['pc2']):
        raise ValueError('pc2 应填写 user@IP 或 user@hostname')
    if not re.fullmatch(r'/[A-Za-z0-9_./-]+', config['workspace']):
        raise ValueError('workspace 应为不含空格的 PC2 绝对路径')
    config['ssh_key'] = Path(config['ssh_key']).expanduser().resolve()
    config['ros_domain_id'] = int(config['ros_domain_id'])
    if not 0 <= config['ros_domain_id'] <= 232:
        raise ValueError('ros_domain_id 应在 0~232 之间')
    config['startup_timeout'] = float(config['startup_timeout'])
    if not 1 <= config['startup_timeout'] <= 300:
        raise ValueError('startup_timeout 应在 1~300 秒之间')
    topic = config['image_topic']
    if topic != 'auto' and not re.fullmatch(r'/[A-Za-z0-9_/]+', topic):
        raise ValueError('image_topic 应为 auto 或完整 ROS 话题名称')
    uri = config.get('cyclonedds_uri')
    if uri is not None and not isinstance(uri, str):
        raise ValueError('cyclonedds_uri 应为字符串或 null')
    config['color_profile'] = config.get('color_profile', '0,0,0')
    if not isinstance(config['color_profile'], str) or not re.fullmatch(
            r'(?:0,0,0|[1-9][0-9]*,[1-9][0-9]*,[1-9][0-9]*)', config['color_profile']):
        raise ValueError('color_profile 应为宽,高,帧率，例如 848,480,30')
    config['color_qos'] = config.get('color_qos', 'SYSTEM_DEFAULT')
    if config['color_qos'] not in ('SENSOR_DATA', 'SYSTEM_DEFAULT'):
        raise ValueError('color_qos 应为 SENSOR_DATA 或 SYSTEM_DEFAULT')
    config['initial_reset'] = config.get('initial_reset', False)
    if not isinstance(config['initial_reset'], bool):
        raise ValueError('initial_reset 应为 true 或 false')
    config['enable_depth'] = config.get('enable_depth', False)
    if not isinstance(config['enable_depth'], bool):
        raise ValueError('enable_depth 应为 true 或 false')
    for key in ('enable_infra1', 'enable_infra2', 'enable_gyro', 'enable_accel',
                'align_depth', 'enable_pointcloud'):
        config[key] = config.get(key, False)
        if not isinstance(config[key], bool):
            raise ValueError(f'{key} 应为 true 或 false')
    if (config['align_depth'] or config['enable_pointcloud']) and not config['enable_depth']:
        raise ValueError('对齐深度或点云需要 enable_depth: true')
    address = config.get('receiver_address', 'auto')
    if address != 'auto':
        try:
            parsed = ipaddress.IPv4Address(address)
        except ipaddress.AddressValueError as error:
            raise ValueError('receiver_address 应为本机有线 IPv4 地址或 auto') from error
        if parsed.is_unspecified or parsed.is_multicast:
            raise ValueError('receiver_address 不可使用未指定地址或多播地址')
    for key, default, upper in [('display_max_fps', 30.0, 60.0), ('display_timeout', 0.4, 5.0)]:
        value = config.get(key, default)
        if not isinstance(value, (int, float)) or not 0 < value <= upper:
            raise ValueError(f'{key} 应为大于 0 且不超过 {upper} 的数值')
        config[key] = float(value)
    config['dds'] = dds_settings(path=hardware_path)
    return config


def ssh_options(config, interactive=False):
    options = ['-o', 'ConnectTimeout=8', '-o', 'IdentitiesOnly=yes',
               '-i', str(config['ssh_key'])]
    if not interactive:
        options += ['-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes']
    return options


def ssh(config, command, interactive=False, capture=False, check=True):
    try:
        return subprocess.run(
            ['ssh', '-tt' if interactive else '-T', *ssh_options(config, interactive),
             config['pc2'], command], check=check, text=True,
            capture_output=capture, timeout=None if interactive else 60)
    except subprocess.CalledProcessError as error:
        if capture:
            raise RuntimeError('PC2 远程命令失败：' + (error.stderr or str(error)).strip()) from error
        raise


def service_state(config):
    command = ('/usr/bin/systemctl show ' + SERVICE +
               ' --property=LoadState,ActiveState,SubState,UnitFileState,Result,MainPID,NRestarts,ExecMainStartTimestamp --no-pager')
    result = ssh(config, command, capture=True)
    state = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
    if state.get('LoadState') != 'loaded':
        raise RuntimeError('PC2 相机服务尚未安装，请先运行 camera setup')
    return state


def service_files(config):
    """Render the launcher and ROS parameter file shared by setup and startup."""
    workspace = config['workspace']
    launcher = workspace + '/g1_camera_service.sh'
    params_path = workspace + '/g1_camera_params.yaml'
    params = MARKER + '\n' + yaml.safe_dump({'/camera/camera': {'ros__parameters': {
        'rgb_camera.profile': config['color_profile'], 'color_qos': config['color_qos'],
        'enable_depth': config['enable_depth'], 'enable_sync': False,
        **{key: config[key] for key in ('enable_infra1', 'enable_infra2', 'enable_gyro', 'enable_accel')},
        'align_depth.enable': config['align_depth'],
        'pointcloud.enable': config['enable_pointcloud']}}},
        sort_keys=False)
    # This installed Foxy wrapper evaluates config_file as a Python expression.
    # Keep literal quotes around the path inside the launch argument.
    config_argument = shlex.quote('config_file:=' + repr(params_path))
    profile_argument = shlex.quote('rgb_camera.profile:=' + config['color_profile'])
    reset_argument = 'initial_reset:=' + str(config['initial_reset']).lower()
    depth_argument = 'enable_depth:=' + str(config['enable_depth']).lower()
    camera_dds = config['dds']['camera']
    rmw = dds_rmw(camera_dds)
    # Clear inherited profiles; a Cyclone XML must never leak into FastDDS (or vice versa).
    profile_environment = ('export CYCLONEDDS_URI=' + shlex.quote(camera_dds_uri(config, remote=True))
                           if camera_dds == 'cyclonedds' else '')
    start = f'''#!/usr/bin/env bash
{MARKER}
set -e
source /opt/ros/foxy/setup.bash
source {shlex.quote(workspace + '/install/setup.bash')}
export ROS_DOMAIN_ID={config['ros_domain_id']}
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION={rmw}
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
{profile_environment}
ros2 pkg prefix {rmw} >/dev/null || {{ echo 'PC2 缺少所选 DDS 组件：{rmw}' >&2; exit 1; }}
export LD_LIBRARY_PATH=/opt/ros/noetic/lib/aarch64-linux-gnu${{LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}}
exec ros2 launch realsense2_camera rs_launch.py {config_argument} {profile_argument} {reset_argument} {depth_argument}
'''
    return {params_path: (params, 0o644), launcher: (start, 0o755)}


def sync_camera_configuration(config):
    """Update only the marked, user-owned camera files; do not restart a stream."""
    # Check before writing files or restarting the existing service.
    rmw = dds_rmw(config['dds']['camera'])
    check = ('source /opt/ros/foxy/setup.bash && '
             'source ' + shlex.quote(config['workspace'] + '/install/setup.bash') + ' && '
             f'ros2 pkg prefix {rmw} >/dev/null || '
             f'{{ echo "PC2 缺少所选 DDS 组件：{rmw}，请先安装后重试" >&2; exit 1; }}')
    ssh(config, 'bash -c ' + shlex.quote(check), capture=True)
    files = service_files(config)
    launcher = config['workspace'] + '/g1_camera_service.sh'
    remote = f'''import os, pathlib, tempfile
files = {files!r}
launcher = pathlib.Path({launcher!r})
marker = {MARKER!r}
if not launcher.is_file() or marker not in launcher.read_text():
    raise RuntimeError('PC2 相机启动文件不由本项目管理，请运行 camera setup 核对配置')
for name in files:
    path = pathlib.Path(name)
    if path.exists() and marker not in path.read_text():
        raise RuntimeError('拒绝覆盖未由本项目管理的文件：' + name)
changed = False
for name, (content, mode) in files.items():
    path = pathlib.Path(name)
    if path.exists() and path.read_text() == content:
        continue
    with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, prefix='.g1-camera-', delete=False) as stream:
        temporary = pathlib.Path(stream.name)
        stream.write(content)
    try:
        temporary.chmod(mode)
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)
    changed = True
print('updated' if changed else 'unchanged')
'''
    return ssh(config, 'python3 -c ' + shlex.quote(remote), capture=True).stdout.strip() == 'updated'


def installer(config):
    """Render a one-time installer; keep autostart off and existing streams intact."""
    user = config['pc2'].split('@', 1)[0]
    workspace = config['workspace']
    launcher = workspace + '/g1_camera_service.sh'
    params_path = workspace + '/g1_camera_params.yaml'
    files = service_files(config)
    start, _ = files[launcher]
    params, _ = files[params_path]
    rmw = dds_rmw(config['dds']['camera'])
    unit = f'''{MARKER}
[Unit]
Description=G1 D435i ROS 2 camera (on demand)
After=network.target
StartLimitIntervalSec=60
StartLimitBurst=5

[Service]
Type=simple
User={user}
WorkingDirectory={workspace}
ExecStart=/bin/bash {launcher}
KillMode=control-group
KillSignal=SIGINT
TimeoutStopSec=20
Restart=on-failure
RestartSec=3

[Install]
WantedBy=multi-user.target
'''
    sudoers = (MARKER + '\n' + user + ' ALL=(root) NOPASSWD: ' + ', '.join([
        '/usr/bin/systemctl start ' + SERVICE,
        '/usr/bin/systemctl stop ' + SERVICE,
        '/usr/bin/systemctl restart ' + SERVICE,
        '/usr/bin/journalctl -u ' + SERVICE + ' -n 60 --no-pager',
    ]) + '\n')
    return f'''#!/usr/bin/env bash
set -e
camera_stage="$(mktemp -d /tmp/g1-camera-install.XXXXXX)"
trap 'rm -rf -- "$camera_stage"; rm -f -- "$0"' EXIT
if [ "$(id -un)" != {shlex.quote(user)} ]; then
  echo '错误：SSH 用户与服务运行用户不一致' >&2
  exit 1
fi
test -r /opt/ros/foxy/setup.bash
test -r {shlex.quote(workspace + '/install/setup.bash')}
source /opt/ros/foxy/setup.bash
source {shlex.quote(workspace + '/install/setup.bash')}
export ROS_DOMAIN_ID={config['ros_domain_id']}
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION={rmw}
unset CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE RMW_FASTRTPS_USE_QOS_FROM_XML
ros2 pkg prefix realsense2_camera >/dev/null
ros2 pkg prefix {rmw} >/dev/null || {{ echo 'PC2 缺少所选 DDS 组件：{rmw}' >&2; exit 1; }}
test -x /usr/bin/systemctl
test -x /usr/bin/journalctl
for camera_file in {shlex.quote(launcher)} {shlex.quote(params_path)} /etc/systemd/system/{SERVICE} /etc/sudoers.d/g1-camera; do
  if sudo test -e "$camera_file" && ! sudo grep -qF {shlex.quote(MARKER)} "$camera_file"; then
    echo "错误：$camera_file 已存在且不由本项目管理，请先核对" >&2
    exit 1
  fi
done
cat > "$camera_stage/start.sh" <<'G1_CAMERA_START'
{start}G1_CAMERA_START
cat > "$camera_stage/params.yaml" <<'G1_CAMERA_PARAMS'
{params}G1_CAMERA_PARAMS
cat > "$camera_stage/service" <<'G1_CAMERA_UNIT'
{unit}G1_CAMERA_UNIT
cat > "$camera_stage/sudoers" <<'G1_CAMERA_SUDOERS'
{sudoers}G1_CAMERA_SUDOERS
sudo /usr/sbin/visudo -cf "$camera_stage/sudoers"
install -m 755 "$camera_stage/start.sh" {shlex.quote(launcher)}
install -m 644 "$camera_stage/params.yaml" {shlex.quote(params_path)}
sudo install -m 644 "$camera_stage/service" /etc/systemd/system/{SERVICE}
sudo install -m 440 "$camera_stage/sudoers" /etc/sudoers.d/g1-camera
sudo /usr/bin/systemctl daemon-reload
sudo /usr/bin/systemctl disable {SERVICE}
echo 'PC2 相机服务已安装，开机自启已关闭；本次安装没有启动相机。'
'''


def setup(config):
    key = config['ssh_key']
    if not key.exists():
        key.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', str(key),
                        '-C', 'g1-camera-control'], check=True)
    if not Path(str(key) + '.pub').exists():
        raise RuntimeError('专用 SSH 密钥缺少 .pub 文件，请先核对该密钥')
    if ssh(config, 'true', capture=True, check=False).returncode != 0:
        print('首次配置：请在当前终端按提示输入 PC2 登录密码。', flush=True)
        subprocess.run(['ssh-copy-id', '-i', str(key) + '.pub',
                        '-o', 'ConnectTimeout=8', config['pc2']], check=True)
    ssh(config, 'true')
    remote_path = '/tmp/g1-camera-setup-' + uuid.uuid4().hex + '.sh'
    with tempfile.TemporaryDirectory(prefix='g1-camera-setup-') as stage:
        script = Path(stage) / 'setup.sh'
        script.write_text(installer(config))
        subprocess.run(['scp', *ssh_options(config), str(script),
                        config['pc2'] + ':' + remote_path], check=True, timeout=30)
        print('安装 PC2 相机服务：请在当前终端按提示输入 PC2 sudo 密码。', flush=True)
        ssh(config, 'bash ' + shlex.quote(remote_path), interactive=True)
    print('配置完成。若原来的相机终端还在采集，请先在那个终端按 Ctrl+C，'
          '然后运行 bash scripts/start.sh camera start。')


def wait_for_image(config):
    choice = config['dds']['camera']
    require_dds(choice)
    environment = dds_environment(choice, domain=config['ros_domain_id'], local_only=False,
                                  cyclone_uri=camera_dds_uri(config) if choice == 'cyclonedds' else None)
    os.environ.clear()
    os.environ.update(environment)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('g1_camera_ready_' + str(os.getpid()))
    frames = []
    subscription = None
    topic = config['image_topic']
    expected_width, expected_height, _ = map(int, config['color_profile'].split(','))
    deadline = time.monotonic() + config['startup_timeout']

    def receive(message):
        if (message.width > 0 and message.height > 0 and message.step > 0
                and (expected_width == 0 or
                     (message.width == expected_width and message.height == expected_height))
                and len(message.data) == message.height * message.step):
            frames.append((message.width, message.height))

    try:
        print('PC2 启动命令已完成，正在等待电脑收到实际图像……', flush=True)
        while time.monotonic() < deadline:
            if subscription is None:
                if topic == 'auto':
                    candidates = [name for name, types in node.get_topic_names_and_types()
                                  if 'sensor_msgs/msg/Image' in types
                                  and name.endswith('/color/image_raw')]
                    if len(candidates) > 1:
                        raise RuntimeError('发现多个彩色图像话题，请在 config/camera.yaml '
                                           '指定 image_topic：' + ', '.join(candidates))
                    if candidates:
                        topic = candidates[0]
                if topic != 'auto':
                    subscription = node.create_subscription(
                        Image, topic, receive, qos_profile_sensor_data)
            rclpy.spin_once(node, timeout_sec=0.2)
            if len(frames) >= 2:
                width, height = frames[-1]
                print(f'相机已就绪：{topic}，{width}×{height}。'
                      '关闭当前终端后 PC2 会继续采集；停止请运行 camera stop。')
                return
        raise RuntimeError('等待图像超时。PC2 服务仍由 systemd 管理；'
                           '请运行 camera status 和 camera logs 查看原因。')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description='PC2 相机按需启停（不打开新终端）')
    parser.add_argument('action', choices=['setup', 'start', 'stop', 'restart', 'status', 'logs'])
    parser.add_argument('--config', type=Path, default=ROOT / 'config' / 'camera.yaml')
    parser.add_argument('--hardware-config', type=Path, default=ROOT / 'config/hardware.yaml',
                        help='统一 DDS 选择位置；独立相机使用时也读取此文件')
    parser.add_argument('--no-wait', action='store_true',
                        help='启动后立即返回，由 RViz 接收图像；供导航并行启动使用')
    args = parser.parse_args()
    config = load_config(args.config, args.hardware_config)
    if args.action in ('setup', 'start', 'restart'):
        require_dds(config['dds']['camera'])
        print(f"相机传输 DDS：{config['dds']['camera']}（PC2 与电脑接收端共用）", flush=True)
    if args.action == 'setup':
        setup(config)
        return
    if not config['ssh_key'].exists():
        raise RuntimeError('尚未配置相机 SSH 登录，请先运行 camera setup')
    state = service_state(config)
    if args.action == 'status':
        print(f"PC2 相机：{state.get('ActiveState')}/{state.get('SubState')}；"
              f"开机自启状态：{state.get('UnitFileState')}；"
              f"最近服务结果：{state.get('Result')}。")
        print('服务运行状态不代表已经收到图像；camera start 会检查实际图像帧。')
    elif args.action == 'logs':
        ssh(config, 'sudo -n /usr/bin/journalctl -u ' + SERVICE + ' -n 60 --no-pager')
    else:
        if (args.action in ('start', 'restart')
                and state.get('ActiveState') not in ('active', 'activating')):
            result = ssh(config, "pgrep -af '[r]ealsense2_camera_node'", capture=True, check=False)
            if result.returncode == 0:
                raise RuntimeError('PC2 仍有其他 RealSense 相机进程。请在原相机启动终端按 '
                                   'Ctrl+C，再运行 camera start；不会自动结束其他进程。')
            if result.returncode != 1:
                raise RuntimeError('无法检查 PC2 相机进程：' + result.stderr.strip())
        if args.action in ('start', 'restart'):
            changed = sync_camera_configuration(config)
            if changed and args.action == 'start' and state.get('ActiveState') in ('active', 'activating'):
                print('PC2 采集配置已更新；当前服务继续运行，camera restart 后应用新参数。', flush=True)
        ssh(config, 'sudo -n /usr/bin/systemctl ' + args.action + ' ' + SERVICE)
        if args.action == 'stop':
            print('PC2 相机服务已停止。')
        elif args.no_wait:
            print('PC2 相机启动命令已完成，RViz 将接收图像。')
        else:
            wait_for_image(config)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n本机操作已取消；如需停止 PC2 相机，请运行 camera stop。', file=sys.stderr)
        sys.exit(130)
    except (OSError, ValueError, TypeError, KeyError, RuntimeError, yaml.YAMLError, subprocess.SubprocessError) as error:
        print('相机操作失败：' + str(error), file=sys.stderr)
        sys.exit(1)
