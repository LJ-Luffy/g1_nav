"""The report command must use the explicitly requested results directory."""
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from g1_nav.evaluation import recording
from g1_nav.paths import LOGS


class EvaluationReportTest(unittest.TestCase):
    def test_latest_report_uses_the_requested_output_directory(self):
        with tempfile.TemporaryDirectory(dir=LOGS / 'development') as root:
            root = Path(root)
            daily = root / 'evaluation/daily'
            development = root / 'development/test'
            for directory in (daily, development):
                directory.mkdir(parents=True)
                (directory / 'goals.csv').touch()
            with patch.object(recording, 'OUTPUT', daily.parent), \
                 patch.object(sys, 'argv', ['report', '--report', '--output-dir', str(development.parent)]), \
                 patch.object(recording, 'build_report', return_value=development / 'report.html') as build:
                recording.main()
            build.assert_called_once_with(development)
