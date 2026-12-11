"""Check successful, failed and absent report publication using real files."""

import base64
import html
import json
from pathlib import Path
import tempfile
import unittest
from zipfile import ZipFile

from prepare_pages_report import prepare, sha256


RUN = {
    'id': 42, 'run_number': 12, 'run_attempt': 1,
    'html_url': 'https://github.com/upstream-organisation/navigation/actions/runs/42',
    'head_branch': 'codex/report<&>', 'head_sha': '1234567890abcdef',
    'conclusion': 'success', 'run_started_at': '2026-12-11T00:00:00Z',
    'updated_at': '2026-12-11T00:05:00Z', 'jobs': [],
}


class PublicationTests(unittest.TestCase):

    def setUp(self):
        self.scratch = tempfile.TemporaryDirectory()
        self.addCleanup(self.scratch.cleanup)
        self.root = Path(self.scratch.name)
        self.report = self.root / 'report'
        self.report.mkdir()
        self.output = self.root / 'site'

    def fixture(self, failure=False):
        svg = b'<svg xmlns="http://www.w3.org/2000/svg"><text>proof</text></svg>'
        (self.report / 'proof.svg').write_bytes(svg)
        image = base64.b64encode(svg).decode()
        (self.report / 'report.html').write_text(
            f'<html><body><h1>Tests</h1><img src="data:image/svg+xml;base64,{image}">'
            '<section id="evidence"></section></body></html>')
        case = '<failure message="collision"/>' if failure else ''
        (self.report / 'junit.xml').write_text(
            f'<testsuite><testcase name="voyage">{case}</testcase>'
            '<testcase name="copyright"><skipped/></testcase></testsuite>')
        (self.report / 'voyage.log').write_text('plain log\n')

    def test_green_report_preserves_evidence_and_flat_zip(self):
        self.fixture()
        result = prepare(self.report, self.output, RUN)
        self.assertEqual(result['tests'], {'total': 2, 'passed': 1, 'failed': 0, 'skipped': 1})
        self.assertEqual(result['embedded_images'], 1)
        document = (self.output / 'report.html').read_text()
        self.assertIn('SUCCESS', document)
        self.assertIn('codex/report&lt;&amp;&gt;', document)
        self.assertIn(result['zip_name'], document)
        with ZipFile(self.output / result['zip_name']) as archive:
            self.assertTrue(all('/' not in n for n in archive.namelist()))
            self.assertEqual(archive.read('proof.svg'), (self.report / 'proof.svg').read_bytes())
            offline = archive.read('report.html').decode()
            self.assertIn('Downloaded report archive', offline)
            self.assertNotIn(f'href="{result["zip_name"]}"', offline)
            self.assertIn(base64.b64encode((self.report / 'proof.svg').read_bytes()).decode(),
                          offline)
            self.assertIn('publication.json', archive.namelist())
        for name, digest in result['files'].items():
            self.assertEqual(sha256((self.output / name).read_bytes()), digest)

    def test_failed_tests_remain_red_even_if_build_metadata_says_success(self):
        self.fixture(failure=True)
        result = prepare(self.report, self.output, RUN)
        self.assertEqual(result['tests']['failed'], 1)
        document = (self.output / 'report.html').read_text()
        self.assertIn('#991b1b', document)
        self.assertIn('1 failed/errors', document)
        with ZipFile(self.output / result['zip_name']) as archive:
            self.assertIn(b'collision', archive.read('junit.xml'))

    def test_missing_report_replaces_old_green_content_with_diagnostic_and_zip(self):
        result = prepare(self.report, self.output, dict(RUN, conclusion='failure'))
        self.assertEqual(result['report_state'], 'missing')
        self.assertIsNone(result['tests'])
        document = (self.output / 'report.html').read_text()
        self.assertIn('FAILURE', document)
        self.assertIn('Test report unavailable', document)
        self.assertIn(RUN['html_url'], document)
        with ZipFile(self.output / result['zip_name']) as archive:
            self.assertIn('Test report unavailable', archive.read('report.html').decode())

    def test_unembedded_screenshot_is_included_and_corrupt_junit_is_not_green(self):
        self.fixture()
        png = b'additional screenshot bytes'
        (self.report / 'screenshot.png').write_bytes(png)
        (self.report / 'junit.xml').write_text('<broken>')
        result = prepare(self.report, self.output, RUN)
        self.assertEqual(result['report_state'], 'invalid')
        self.assertEqual(result['embedded_images'], 2)
        document = (self.output / 'report.html').read_text()
        self.assertIn(base64.b64encode(png).decode(), document)
        self.assertIn('Test report unavailable', document)

    def test_gps_smoke_case_and_replay_survive_pages_and_flat_zip(self):
        for failed in (False, True):
            with self.subTest(failed=failed):
                self.fixture()
                document = (self.report / 'report.html').read_text()
                replay = '<html><body>GPS replay<script>/* offline player */</script></body></html>'
                document = document.replace('</body>',
                                            '<section id="gps-replay"><iframe srcdoc="'
                                            + html.escape(replay, quote=True)
                                            + '"></iframe></section></body>')
                (self.report / 'report.html').write_text(document)
                (self.report / 'gps-replay.html').write_text(replay)
                (self.report / 'gps_smoke.json').write_text(json.dumps({'passed': not failed}))
                (self.report / 'gps_smoke.launch.log').write_text('GPS startup log')
                svg = b'<svg xmlns="http://www.w3.org/2000/svg"><text>GPS smoke</text></svg>'
                (self.report / 'gps_smoke.svg').write_bytes(svg)
                junit = (self.report / 'junit.xml').read_text()
                error = '<failure message="GPS deadline exceeded"/>' if failed else ''
                junit = junit.replace('</testsuite>',
                                      f'<testcase name="gps_smoke">{error}</testcase></testsuite>')
                (self.report / 'junit.xml').write_text(junit)
                output = self.root / ('gps-failed' if failed else 'gps-passed')
                result = prepare(self.report, output, RUN)
                self.assertEqual(result['tests']['total'], 3)
                self.assertEqual(result['tests']['failed'], int(failed))
                published = (output / 'report.html').read_text()
                self.assertIn('href="#gps-replay"', published)
                self.assertIn('download href="gps-replay.html"', published)
                self.assertIn(html.escape(replay, quote=True), published)
                if failed:
                    self.assertIn('#991b1b', published)
                with ZipFile(output / result['zip_name']) as archive:
                    self.assertTrue(all('/' not in name for name in archive.namelist()))
                    for name in ('gps-replay.html', 'gps_smoke.json',
                                 'gps_smoke.launch.log', 'gps_smoke.svg'):
                        self.assertEqual(archive.read(name), (self.report / name).read_bytes())
                    offline = archive.read('report.html').decode()
                    self.assertIn(html.escape(replay, quote=True), offline)
                    self.assertIn(base64.b64encode(svg).decode(), offline)
                    self.assertIn('gps_smoke', archive.read('junit.xml').decode())

    def test_combined_jobs_keep_gps_replay_counts_logs_and_flat_zip(self):
        jazzy = self.root / 'jazzy'
        jazzy.mkdir()
        (jazzy / 'jazzy.junit.xml').write_text(
            '<testsuite><testcase name="jazzy-check"/></testsuite>')
        (jazzy / 'jazzy-package.log').write_text('Jazzy package log')
        for failed in (False, True):
            with self.subTest(failed=failed):
                self.fixture()
                replay = '<html><body>GPS replay<script>/* offline player */</script></body></html>'
                (self.report / 'gps-replay.html').write_text(replay)
                (self.report / 'gps_smoke.json').write_text(json.dumps({'passed': not failed}))
                (self.report / 'gps_smoke.launch.log').write_text('GPS startup log')
                svg = b'<svg xmlns="http://www.w3.org/2000/svg"><text>GPS smoke</text></svg>'
                (self.report / 'gps_smoke.svg').write_bytes(svg)
                error = '<failure message="GPS deadline exceeded"/>' if failed else ''
                junit = (self.report / 'junit.xml').read_text().replace(
                    '</testsuite>', f'<testcase name="gps_smoke">{error}</testcase></testsuite>')
                (self.report / 'junit.xml').write_text(junit)
                output = self.root / ('combined-failed' if failed else 'combined-passed')
                result = prepare(self.report, output, RUN, jazzy)
                self.assertEqual(result['tests']['total'], 4)
                self.assertEqual(result['tests']['failed'], int(failed))
                self.assertEqual(result['job_reports']['jazzy_build']['total'], 1)
                self.assertEqual(result['job_reports']['gazebo_simulation']['total'], 3)
                published = (output / 'report.html').read_text(encoding='utf-8')
                self.assertEqual(published.count('id="gps-replay"'), 1)
                self.assertIn(html.escape(replay, quote=True), published)
                self.assertIn('href="#gps-replay"', published)
                self.assertIn('download href="gps-replay.html"', published)
                self.assertIn('jazzy-package.log', published)
                if failed:
                    self.assertIn('#991b1b', published)
                with ZipFile(output / result['zip_name']) as archive:
                    self.assertTrue(all('/' not in name for name in archive.namelist()))
                    for name in ('gps-replay.html', 'gps_smoke.json',
                                 'gps_smoke.launch.log', 'gps_smoke.svg'):
                        self.assertEqual(archive.read(name), (self.report / name).read_bytes())
                    offline = archive.read('report.html').decode()
                    self.assertIn(html.escape(replay, quote=True), offline)
                    self.assertIn(base64.b64encode(svg).decode(), offline)
                    self.assertIn('gps_smoke', archive.read('junit.xml').decode())
                    self.assertIn('jazzy.junit.xml', archive.namelist())
                    self.assertIn('gazebo.junit.xml', archive.namelist())

    def test_artifact_cannot_introduce_a_subdirectory_or_symlink(self):
        (self.report / 'nested').mkdir()
        with self.assertRaisesRegex(ValueError, 'flat directory'):
            prepare(self.report, self.output, RUN)

    def test_jazzy_failure_is_visible_beside_green_gazebo_tests(self):
        self.fixture()
        jazzy = self.root / 'jazzy'
        jazzy.mkdir()
        (jazzy / 'jazzy.junit.xml').write_text(
            '<testsuite><testcase name="voyage"><failure message="cleanup failed">'
            'child still running</failure></testcase>'
            '<testcase name="copyright"><skipped/></testcase></testsuite>')
        (jazzy / 'jazzy-navigation-stdout_stderr.log').write_text('child still running\n')
        result = prepare(self.report, self.output, RUN, jazzy)
        self.assertEqual(result['tests'], {'total': 4, 'passed': 1, 'failed': 1, 'skipped': 2})
        self.assertEqual(result['job_reports']['jazzy_build']['failed'], 1)
        self.assertEqual(result['job_reports']['gazebo_simulation']['failed'], 0)
        document = (self.output / 'report.html').read_text()
        self.assertIn('child still running', document)
        self.assertIn('jazzy_build', document)
        self.assertIn('gazebo_simulation', document)
        self.assertIn('jazzy-navigation-stdout_stderr.log', document)
        self.assertIn('#991b1b', document)
        self.assertEqual(result['embedded_images'], 1)
        with ZipFile(self.output / result['zip_name']) as archive:
            self.assertIn('jazzy.junit.xml', archive.namelist())
            self.assertIn('gazebo.junit.xml', archive.namelist())
            self.assertIn('child still running', archive.read('report.html').decode())
            self.assertTrue(all('/' not in n for n in archive.namelist()))

    def test_missing_jazzy_artifact_cannot_leave_a_green_report(self):
        self.fixture()
        result = prepare(self.report, self.output, RUN, self.root / 'missing-jazzy')
        self.assertEqual(result['report_state'], 'incomplete')
        self.assertEqual(result['tests']['failed'], 1)
        self.assertIn('Missing or invalid jazzy_build results',
                      (self.output / 'report.html').read_text())

    def test_identical_test_names_from_different_jobs_are_not_deduplicated(self):
        self.fixture()
        jazzy = self.root / 'jazzy'
        jazzy.mkdir()
        (jazzy / 'jazzy.junit.xml').write_bytes((self.report / 'junit.xml').read_bytes())
        result = prepare(self.report, self.output, RUN, jazzy)
        self.assertEqual(result['tests']['total'], 4)
        self.assertEqual(result['job_reports']['jazzy_build']['total'], 2)
        self.assertEqual(result['job_reports']['gazebo_simulation']['total'], 2)


if __name__ == '__main__':
    unittest.main()
