"""Serve the G1 dashboard and its browser-facing navigation API."""
import argparse
from http import HTTPStatus
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import ipaddress
import json
from io import BytesIO
import mimetypes
import os
from pathlib import Path
import signal
import threading
import uuid
from zipfile import ZipFile, ZIP_DEFLATED
from urllib.parse import quote, unquote, urlsplit

from g1_nav.paths import ROOT
from g1_nav.web.settings import Settings
from g1_nav.web.runtime import Runtime
from g1_nav.bringup.session import CACHE, read_json


ASSETS = {'/': 'index.html', '/app.js': 'app.js', '/style.css': 'style.css'}
REPORT_FILES = {'report.html': 'text/html', 'goals.csv': 'text/csv',
                'trace.csv': 'text/csv', 'trace.csv.gz': 'application/gzip',
                'arm_summary.json': 'application/json'}
DASHBOARD_POLICY = "default-src 'self'; img-src 'self' data:; object-src 'none'; base-uri 'none'; frame-ancestors 'none'"
REPORT_POLICY = ("sandbox allow-scripts allow-downloads; default-src 'none'; "
                 "script-src 'unsafe-inline'; style-src 'unsafe-inline'; img-src data: blob:")


class DashboardServer(ThreadingHTTPServer):
    daemon_threads = False

    def __init__(self, address, bridge, assets, reports_dir):
        self.bridge = bridge
        self.assets = assets
        self.reports_dir = reports_dir.resolve()
        self.settings = Settings(ROOT)
        self.runtime = Runtime(bridge, self.reports_dir)
        super().__init__(address, DashboardRequest)
        host, port = self.server_address
        self.authorities = {f'{host}:{port}'}
        if ipaddress.IPv4Address(host).is_loopback:
            self.authorities.add(f'localhost:{port}')
        if port == 80:
            self.authorities.update({authority.rsplit(':', 1)[0] for authority in self.authorities})

    def report(self, name, filename='report.html'):
        folder = self.reports_dir / name
        report = folder / 'report.html'
        if name and folder.parent == self.reports_dir and report.resolve() == report and report.is_file():
            artifact = folder / filename
            if artifact.resolve() == artifact and artifact.is_file():
                return artifact
        return None

    def reports(self):
        found = (path.parent.name for path in self.reports_dir.glob('*/report.html'))
        return [{'name': name, 'url': f'/reports/{quote(name, safe="")}/report.html'}
                for name in sorted(found, reverse=True) if self.report(name)][:30]

    def session_report(self, identifier, filename, arms=False):
        try:
            identifier = uuid.UUID(hex=identifier).hex
        except ValueError:
            return None
        record = read_json(CACHE / identifier / ('arm_report.json' if arms else 'report.json'))
        if not record or (not arms and record.get('phase') != 'ready'):
            return None
        folder = Path(record['directory']).resolve()
        artifact = folder / filename
        if (folder.is_relative_to(ROOT / 'logs') and artifact.resolve() == artifact
                and artifact.is_file()):
            return artifact
        return None

    def report_bundle(self, identifier):
        report = self.session_report(identifier, 'report.html')
        if report is None:
            return None
        folders = [report.parent]
        for summary in report.parent.parent.glob('*/arm_summary.json'):
            if (read_json(summary) or {}).get('session_id') == identifier:
                folders.append(summary.parent)
        output = BytesIO()
        with ZipFile(output, 'w', compression=ZIP_DEFLATED) as archive:
            for folder in folders:
                for name in REPORT_FILES:
                    path = folder / name
                    if path.is_file():
                        archive.write(path, f'{folder.name}/{name}')
        return output.getvalue()


class DashboardRequest(BaseHTTPRequestHandler):
    timeout = 5

    def respond(self, status, body, content_type, *, policy=DASHBOARD_POLICY, download=None):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Security-Policy', policy)
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        if download is not None:
            self.send_header('Content-Disposition', f'attachment; filename="{download}"')
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json_response(self, status, data, **kwargs):
        self.respond(status, json.dumps(data, ensure_ascii=False, allow_nan=False).encode(),
                     'application/json; charset=utf-8', **kwargs)

    def error(self, status, message):
        self.json_response(status, {'error': message})

    def authority(self):
        return self.headers.get('Host', '').lower()

    def do_GET(self):
        if self.authority() not in self.server.authorities:
            return self.error(HTTPStatus.BAD_REQUEST, '请使用服务终端显示的网址')
        path = urlsplit(self.path).path
        if path.startswith('/session-bundle/') and path.endswith('.zip'):
            identifier = path.removeprefix('/session-bundle/').removesuffix('.zip')
            data = self.server.report_bundle(identifier)
            if data is not None:
                return self.respond(HTTPStatus.OK, data, 'application/zip', download=f'g1_report_{identifier}.zip')
            return self.error(HTTPStatus.NOT_FOUND, '本轮报告尚未生成')
        if path == '/api/runtime':
            return self.json_response(HTTPStatus.OK, self.server.runtime.snapshot())
        if path == '/api/settings':
            return self.json_response(HTTPStatus.OK, self.server.settings.read())
        if path == '/api/state':
            return self.json_response(HTTPStatus.OK, dict(self.server.bridge.snapshot(), runtime=self.server.runtime.snapshot()))
        if path == '/api/map':
            data = self.server.bridge.map_data()
            if data is not None:
                return self.json_response(HTTPStatus.OK, data)
            return self.error(HTTPStatus.NOT_FOUND, '等待导航发布地图')
        if path == '/api/reports':
            return self.json_response(HTTPStatus.OK, {'reports': self.server.reports()})
        if path in ASSETS:
            asset = self.server.assets / ASSETS[path]
            content_type = mimetypes.guess_type(asset.name)[0]
            return self.file_response(asset, content_type, DASHBOARD_POLICY)
        parts = path.split('/')
        if len(parts) == 4 and parts[1] in ('reports', 'session-reports', 'arm-reports') and parts[3] in REPORT_FILES:
            filename = parts[3]
            report = (self.server.report(unquote(parts[2]), filename) if parts[1] == 'reports'
                      else self.server.session_report(parts[2], filename, arms=parts[1] == 'arm-reports'))
            if report is not None:
                download = filename if filename != 'report.html' else None
                return self.file_response(report, REPORT_FILES[filename], REPORT_POLICY, download=download)
        self.error(HTTPStatus.NOT_FOUND, '未找到页面')

    def file_response(self, path, content_type, policy, *, download=None):
        try:
            data = path.read_bytes()
        except (FileNotFoundError, PermissionError):
            return self.error(HTTPStatus.NOT_FOUND, '未找到文件')
        if content_type.startswith('text/') or content_type == 'application/javascript':
            content_type += '; charset=utf-8'
        self.respond(HTTPStatus.OK, data, content_type, policy=policy, download=download)

    def body(self):
        size = int(self.headers.get('Content-Length', '0'))
        if not 0 < size <= 4096 or self.headers.get_content_type() != 'application/json':
            raise ValueError('请提交 JSON 请求')
        data = json.loads(self.rfile.read(size))
        if not isinstance(data, dict):
            raise ValueError('请求需要是 JSON 对象')
        return data

    def do_POST(self):
        authority = self.authority()
        if authority not in self.server.authorities or self.headers.get('Origin') != f'http://{authority}':
            return self.error(HTTPStatus.FORBIDDEN, '请从本面板提交操作')
        path = urlsplit(self.path).path
        try:
            if path in ('/api/session/start', '/api/session/finish', '/api/session/restart'):
                result = self.server.runtime.begin(path.rsplit('/', 1)[1], self.body())
                return self.json_response(HTTPStatus.OK, result)
            if path == '/api/settings':
                result = self.server.settings.save(self.body())
                return self.json_response(HTTPStatus.OK, result)
            if path in ('/api/stations/save', '/api/stations/delete'):
                result = self.server.bridge.edit_station(path.rsplit('/', 1)[1], self.body())
                return self.json_response(HTTPStatus.OK, result)
            if path == '/api/localize':
                return self.json_response(HTTPStatus.OK, self.server.bridge.localize(self.body()))
            if path in ('/api/arms/run', '/api/arms/stop'):
                return self.json_response(HTTPStatus.OK,
                    self.server.bridge.arm_action(path.rsplit('/', 1)[1], self.body()))
            if path not in ('/api/preview', '/api/start', '/api/cancel'):
                return self.error(HTTPStatus.NOT_FOUND, '未找到操作')
            bridge = self.server.bridge
            if path == '/api/preview':
                result = bridge.preview(self.body())
            elif path == '/api/start':
                result = bridge.start(self.body())
            else:
                goal_id = self.body().get('goal_id')
                if not isinstance(goal_id, str) or not goal_id:
                    raise ValueError('请选择要取消的当前任务')
                result = bridge.cancel(goal_id)
            self.json_response(HTTPStatus.OK, result)
        except (ValueError, TimeoutError) as error:
            self.error(HTTPStatus.BAD_REQUEST, str(error))
        except RuntimeError as error:
            self.error(HTTPStatus.CONFLICT, str(error))

    def log_request(self, code='-', size='-'):
        # Frequent telemetry fetches need no terminal output.
        if self.command == 'POST':
            super().log_request(code, size)


def ipv4(value):
    try:
        address = ipaddress.IPv4Address(value)
    except ipaddress.AddressValueError as error:
        raise argparse.ArgumentTypeError('填写 127.0.0.1 或本机 Wi-Fi 的 IPv4 地址') from error
    if address.is_unspecified or address.is_multicast:
        raise argparse.ArgumentTypeError('请选择本机具体的 IPv4 地址')
    return str(address)


def existing_dashboard(host, port, simulation):
    """Recognize a running dashboard before creating another ROS bridge."""
    if port == 0:
        return False
    connection = HTTPConnection(host, port, timeout=1.)
    try:
        connection.request('GET', '/api/runtime')
        response = connection.getresponse()
        if response.status != 200:
            return False
        state = json.loads(response.read())
    except (OSError, HTTPException, ValueError):
        return False
    finally:
        connection.close()
    if not isinstance(state, dict) or not {'simulation', 'session', 'can_start'} <= state.keys():
        return False
    if state['simulation'] is not simulation:
        mode = '仿真' if state['simulation'] else '实机'
        raise ValueError(f'http://{host}:{port} 已运行{mode}网页；另一种模式请使用 --port 8081')
    return True


def main():
    parser = argparse.ArgumentParser(description='打开 G1 地图、速度诊断和导航任务网页')
    parser.add_argument('--simulation', action='store_true', help='连接本机 MuJoCo 导航')
    parser.add_argument('--host', type=ipv4, default='127.0.0.1', help='浏览地址，默认仅本机')
    parser.add_argument('--port', type=int, default=8080, help='网页端口，默认 8080')
    parser.add_argument('--reports-dir', type=Path, default=Path('logs/evaluation'),
                        help='读取报告的目录，网页启动的导航也写入这里')
    args = parser.parse_args()
    if not 0 <= args.port <= 65535:
        parser.error('--port 需要在 0～65535 之间')
    try:
        if existing_dashboard(args.host, args.port, args.simulation):
            print(f'网页已在运行：http://{args.host}:{args.port}', flush=True)
            print('直接打开该网址即可，沿用已有服务的启动设置。', flush=True)
            return
    except ValueError as error:
        parser.exit(1, str(error) + '\n')

    from ament_index_python.packages import get_package_share_directory
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from g1_nav.web.ros_bridge import DashboardBridge

    from g1_nav.configuration.common import DDS_PROFILE_VARIABLES
    for name in DDS_PROFILE_VARIABLES:
        os.environ.pop(name, None)
    if args.simulation:
        from g1_nav.simulation.bridge import DDS_URI
        os.environ.update(ROS_DOMAIN_ID='84', ROS_LOCALHOST_ONLY='1',
                          RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', CYCLONEDDS_URI=DDS_URI)
    else:
        import yaml
        from g1_nav.configuration.common import expand_config, dds_settings, dds_environment
        config = expand_config(yaml.safe_load((ROOT / 'config/hardware.yaml').read_text()))
        os.environ.update(dds_environment(dds_settings(config)['navigation'], base=os.environ,
                                          domain=config['ros_domain_id'], local_only=False))
    assets = Path(__file__).with_name('static')
    if not assets.is_dir():
        assets = Path(get_package_share_directory('g1_nav')) / 'web' / 'static'

    def stop(*_):
        raise KeyboardInterrupt

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    bridge = DashboardBridge(simulation=args.simulation)
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    worker = threading.Thread(target=executor.spin, name='g1-web-ros')
    worker.start()
    try:
        with DashboardServer((args.host, args.port), bridge, assets, ROOT / args.reports_dir) as server:
            host, port = server.server_address
            print(f'G1 导航网页 http://{host}:{port}', flush=True)
            mode = '本机仿真' if args.simulation else 'PC2 导航'
            print(f'连接模式为{mode}，报告目录为 {server.reports_dir}', flush=True)
            print('请保持本终端运行，在浏览器打开上方网址。启动与操作步骤见网页左侧「使用指南」。', flush=True)
            print('在网页启动或结束导航。结束网页服务按 Ctrl+C。', flush=True)
            signal.signal(signal.SIGTERM, stop)
            server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    except OSError as error:
        parser.exit(1, f'网页服务启动失败：{error}\n')
    finally:
        goal = bridge.snapshot()['goal']
        if goal and goal['can_cancel']:
            try:
                bridge.cancel()
            except RuntimeError as error:
                print(f'退出网页时取消任务的结果未确认：{error}', flush=True)
        executor.shutdown()
        worker.join()
        bridge.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
