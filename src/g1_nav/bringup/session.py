"""A launch-owned endpoint for ending exactly one navigation session."""
import atexit
import json
import os
from pathlib import Path
import socket
import threading
import uuid


CACHE = Path.home() / '.cache/g1_nav/sessions'


def write_json(path, value):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2))
    temporary.replace(path)


def read_json(path):
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError, ValueError):
        return {}


def process_identity(pid):
    try:
        # comm may contain spaces; starttime is field 22 after the closing ')'.
        return (Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19],
                Path('/proc/sys/kernel/random/boot_id').read_text().strip())
    except FileNotFoundError:
        return None


def active_session(simulation):
    value = read_json(CACHE / ('simulation.json' if simulation else 'hardware.json'))
    if not value:
        return {}
    state = read_json(CACHE / value['id'] / 'session.json')
    state['running'] = bool(state.get('phase') != 'finished' and state.get('identity') and
                            process_identity(state['pid']) == tuple(state['identity']))
    if not state['running']:
        state['phase'] = 'finished'
    state['report'] = read_json(CACHE / value['id'] / 'report.json')
    return state


def finish_session(identifier):
    identifier = uuid.UUID(hex=identifier).hex
    with socket.socket(socket.AF_UNIX) as client:
        client.settimeout(3.)
        client.connect(str(CACHE / identifier / 'control.sock'))
        client.sendall(b'finish\n')
        if client.recv(64) != b'ending\n':
            raise RuntimeError('导航会话没有接受结束请求')


class LaunchSession:
    def __init__(self, mode, options, report_enabled, request_shutdown):
        self.request_shutdown = request_shutdown
        self.identifier = uuid.uuid4().hex
        self.directory = CACHE / self.identifier
        self.directory.mkdir(parents=True, mode=0o700)
        self.state = dict(id=self.identifier, pid=os.getpid(), identity=process_identity(os.getpid()),
                          mode=mode, options=options, phase='running', report_enabled=report_enabled)
        self.path = self.directory / 'session.json'
        write_json(self.path, self.state)
        write_json(CACHE / ('simulation.json' if mode == 'simulation' else 'hardware.json'),
                   {'id': self.identifier})
        self.socket = socket.socket(socket.AF_UNIX)
        self.closed = False
        self.socket.settimeout(.5)
        self.socket.bind(str(self.directory / 'control.sock'))
        self.socket.listen(1)
        self.worker = threading.Thread(target=self.serve, name='g1-session-control', daemon=True)
        self.worker.start()
        atexit.register(self.close)

    def serve(self):
        while not self.closed:
            try:
                connection, _ = self.socket.accept()
            except TimeoutError:
                continue
            except OSError:
                return
            with connection:
                connection.settimeout(2.)
                try:
                    if connection.recv(64) != b'finish\n':
                        continue
                    if self.state['phase'] != 'stopping':
                        self.state['phase'] = 'stopping'
                        write_json(self.path, self.state)
                        self.request_shutdown()
                    connection.sendall(b'ending\n')
                except (OSError, TimeoutError):
                    continue

    @property
    def environment(self):
        return {'G1_NAV_SESSION_ID': self.identifier}

    def close(self):
        if self.closed:
            return
        self.closed = True
        atexit.unregister(self.close)
        self.socket.close()
        self.worker.join(timeout=1.)
        (self.directory / 'control.sock').unlink(missing_ok=True)
        self.state['phase'] = 'finished'
        write_json(self.path, self.state)


def report_status(**state):
    identifier = os.environ.get('G1_NAV_SESSION_ID')
    if identifier:
        write_json(CACHE / identifier / 'report.json', state)
