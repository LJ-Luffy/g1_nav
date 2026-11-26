"""Loopback HTTP checks using a stand-in for the ROS bridge."""
from http.client import HTTPConnection
import gzip
import json
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch
from uuid import uuid4

from g1_nav.paths import LOGS
from g1_nav.web.server import DashboardServer


class DashboardHttpTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='web_http_', dir=LOGS / 'development')
        self.addCleanup(temporary.cleanup)
        storage = Path(temporary.name)
        self.reports = storage / 'reports'
        self.reports.mkdir()
        self.bridge = Mock()
        self.bridge.snapshot.return_value = {'session': {'mode': 'dry_run'}, 'goal': None}
        self.bridge.map_data.return_value = {'revision': 1, 'data': 'AA=='}
        self.bridge.preview.return_value = {'path': [[0, 0], [1, 2]], 'distance': 2.24}
        self.bridge.start.return_value = {'state': 'accepted'}
        self.bridge.cancel.return_value = {'state': 'canceling'}
        self.server = DashboardServer(('127.0.0.1', 0), self.bridge, storage, self.reports)
        self.port = self.server.server_address[1]
        self.origin = f'http://127.0.0.1:{self.port}'
        worker = threading.Thread(target=self.server.serve_forever, kwargs={'poll_interval': .01})
        worker.start()
        self.addCleanup(worker.join)
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def request(self, route, data=None, *, headers=None):
        request_headers = {'Origin': self.origin}
        if data is not None:
            request_headers['Content-Type'] = 'application/json'
        request_headers.update(headers or {})
        connection = HTTPConnection('127.0.0.1', self.port, timeout=2)
        try:
            connection.request('GET' if data is None else 'POST', route,
                               body=None if data is None else json.dumps(data), headers=request_headers)
            response = connection.getresponse()
            return response.status, dict(response.getheaders()), response.read()
        finally:
            connection.close()

    def test_page_can_read_state_and_map(self):
        self.assertEqual(json.loads(self.request('/api/state')[2])['session']['mode'], 'dry_run')
        self.assertEqual(json.loads(self.request('/api/map')[2])['revision'], 1)

    def test_preview_submit_and_scoped_cancel_need_no_login(self):
        goal = {'x': 1, 'y': 2, 'yaw': 0}
        status, headers, _ = self.request('/api/preview', goal)
        self.assertEqual(status, 200)
        self.assertNotIn('Set-Cookie', headers)
        self.bridge.preview.assert_called_once_with(goal)
        self.bridge.start.assert_not_called()
        self.assertEqual(self.request('/api/start', goal)[0], 200)
        self.bridge.start.assert_called_once_with(goal)
        self.assertEqual(self.request('/api/cancel', {})[0], 400)
        self.assertEqual(self.request('/api/cancel', {'goal_id': 'one'})[0], 200)
        self.bridge.cancel.assert_called_once_with('one')

    def test_foreign_origin_and_unexpected_host_cannot_submit(self):
        self.assertEqual(self.request('/api/start', {}, headers={'Origin': 'http://other.example'})[0], 403)
        self.assertEqual(self.request('/api/state', headers={'Host': 'other.example'})[0], 400)
        self.bridge.start.assert_not_called()

    def test_session_controls_are_scoped_and_use_the_same_origin_rule(self):
        runtime = self.server.runtime = Mock()
        runtime.begin.return_value = {'accepted': True}
        for action in ('start','finish','restart'):
            payload = {'session_id':'this-session'}
            self.assertEqual(self.request('/api/session/'+action, payload)[0],200)
            runtime.begin.assert_called_with(action,payload)
        runtime.begin.reset_mock()
        self.assertEqual(self.request('/api/session/finish', {}, headers={'Origin':'http://other.example'})[0],403)
        runtime.begin.assert_not_called()
        runtime.begin.side_effect = RuntimeError('导航会话已变化')
        self.assertEqual(self.request('/api/session/finish', {'session_id':'old'})[0],409)

    def test_settings_api_uses_saved_config_and_reports_invalid_values(self):
        settings = self.server.settings = Mock()
        settings.read.return_value = {'map_name': 'lab', 'version': 'abc'}
        self.assertEqual(json.loads(self.request('/api/settings')[2])['map_name'], 'lab')
        settings.save.return_value = {'map_name': 'new', 'version': 'def'}
        status, _, body = self.request('/api/settings', {'map_name': 'new'})
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(body)['version'], 'def')
        settings.save.assert_called_once_with({'map_name': 'new'})
        settings.save.side_effect = ValueError('速度不符合限幅')
        self.assertEqual(self.request('/api/settings', {})[0], 400)
        self.bridge.start.assert_not_called()

    def test_station_edits_use_the_same_origin_and_do_not_send_goals(self):
        scope = {'session_id': 'active', 'map_sha256': 'map', 'map_revision': 'revision'}
        saved = {'name': '实验台', 'x': 2., 'y': 1., 'yaw': 1.57}
        payload = {**scope, **saved, 'source': 'target'}
        self.bridge.edit_station.return_value = {'stations': [saved]}
        status, _, response = self.request('/api/stations/save', payload)
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(response)['stations'], [saved])
        self.bridge.edit_station.assert_called_once_with('save', payload)
        removal = {**scope, 'name': saved['name']}
        self.assertEqual(self.request('/api/stations/delete', removal, headers={'Origin': 'http://other.example'})[0], 403)
        self.bridge.edit_station.return_value = {'stations': []}
        self.assertEqual(self.request('/api/stations/delete', removal)[0], 200)
        self.bridge.edit_station.assert_called_with('delete', removal)
        self.assertEqual(self.bridge.edit_station.call_count, 2)
        self.bridge.start.assert_not_called()

    def test_localization_is_a_separate_action_from_navigation(self):
        self.bridge.localize.return_value = {'accepted': True}
        pose = dict(x=1., y=2., yaw=.5, session_id='one', map_revision='map')
        self.assertEqual(self.request('/api/localize', pose)[0], 200)
        self.bridge.localize.assert_called_once_with(pose)
        self.bridge.start.assert_not_called()

    def test_wireless_session_report_keeps_its_original_directory(self):
        folder = self.reports.parent / 'wireless' / 'run' / 'pc2' / 'evaluation' / 'one'
        folder.mkdir(parents=True)
        (folder / 'report.html').write_text('<html>无线报告</html>')
        (folder / 'goals.csv').write_text('goal,result\nA,succeeded\n')
        identifier = uuid4().hex
        cache = self.reports.parent / 'cache'
        record = cache / identifier / 'report.json'
        record.parent.mkdir(parents=True)
        record.write_text(json.dumps(dict(phase='ready', directory=str(folder))))
        with patch('g1_nav.web.server.CACHE', cache):
            route = f'/session-reports/{identifier}'
            self.assertEqual(self.request(route + '/report.html')[2].decode(), '<html>无线报告</html>')
            self.assertEqual(self.request(route + '/goals.csv')[0], 200)
            self.assertEqual(self.request(f'/session-reports/{uuid4().hex}/report.html')[0], 404)
        self.assertEqual(json.loads(self.request('/api/reports')[2])['reports'], [])

    def test_reports_are_sandboxed_and_confined_to_report_directory(self):
        current = self.reports / '2026-11-24_短程'
        current.mkdir()
        (current / 'report.html').write_text('<html>报告</html>')
        (current / 'goals.csv').write_text('goal,result\nA,succeeded\n')
        (current / 'trace.csv').symlink_to(current / 'goals.csv')
        (current / 'trace.csv.gz').write_bytes(gzip.compress(b't_s,x_m\n0,1\n'))
        (current.parent / 'linked').symlink_to(current, target_is_directory=True)
        entries = json.loads(self.request('/api/reports')[2])['reports']
        self.assertEqual([item['name'] for item in entries], [current.name])
        status, headers, body = self.request(entries[0]['url'])
        self.assertEqual(status, 200)
        self.assertEqual(body.decode(), '<html>报告</html>')
        self.assertTrue(headers['Content-Security-Policy'].startswith('sandbox allow-scripts'))
        folder = entries[0]['url'].rsplit('/', 1)[0]
        status, headers, body = self.request(f'{folder}/goals.csv')
        self.assertEqual(status, 200)
        self.assertEqual(headers['Content-Disposition'], 'attachment; filename="goals.csv"')
        self.assertEqual(body, b'goal,result\nA,succeeded\n')
        status, headers, body = self.request(f'{folder}/trace.csv.gz')
        self.assertEqual(status, 200)
        self.assertEqual(headers['Content-Type'], 'application/gzip')
        self.assertEqual(headers['Content-Disposition'], 'attachment; filename="trace.csv.gz"')
        self.assertEqual(gzip.decompress(body), b't_s,x_m\n0,1\n')
        self.assertEqual(self.request(f'{folder}/trace.csv')[0], 404)
        self.assertEqual(self.request('/reports/linked/report.html')[0], 404)
        self.assertEqual(self.request('/reports/%2e%2e%2f/report.html')[0], 404)
