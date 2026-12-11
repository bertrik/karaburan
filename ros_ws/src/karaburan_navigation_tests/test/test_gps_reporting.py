"""Check GPS cases and static/interactive evidence in the shared report."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

from karaburan_navigation_tests.gps_geometry import scenario
from karaburan_navigation_tests.gps_report import evaluate, write_reports
from karaburan_navigation_tests.junit_html_report import merge_junit, render_html
import pytest


PACKAGE = Path(__file__).parents[1]
CONFIG = json.loads(
    (PACKAGE.parent / 'karaburan_simulation/config/ravensberg_mvp.json').read_text())


@pytest.mark.parametrize('success', [True, False])
def test_gps_case_replay_static_map_and_logs_join_the_existing_report(tmp_path, success):
    route = scenario('gps_smoke', CONFIG)
    report = evaluate({
        'scenario': 'gps_smoke', 'route': route, 'finite_state': True,
        'action_succeeded': success, 'wall_seconds': 32,
        'samples': [{'x': p[0], 'y': p[1], 'yaw': 0, 'time': index}
                    for index, p in enumerate(route['points'])],
        'plans': [{'time': 0, 'points': route['points']}],
    }, CONFIG)
    (tmp_path / 'gps_smoke.launch.log').write_text(
        '\x1b[31mWARN navigation diagnostic\x1b[0m\n')
    write_reports(tmp_path, [report], CONFIG, PACKAGE / 'web/gps_replay.html')
    (tmp_path / 'maneuver.junit.xml').write_text(
        '<testsuite name="maneuvers"><testcase name="follow_straight"/></testsuite>')
    merge_junit([tmp_path / 'maneuver.junit.xml', tmp_path / 'gps.junit.xml'],
                tmp_path / 'junit.xml')
    render_html(tmp_path / 'junit.xml', tmp_path / 'report.html')
    suite = ET.parse(tmp_path / 'junit.xml').getroot()
    assert suite.get('tests') == '2'
    assert suite.get('failures') == ('0' if success else '1')
    case = suite.find('./testcase[@name="gps_smoke"]')
    diagnostics = json.loads(case.findtext('system-out'))
    assert 'gps_smoke.svg' in diagnostics['artifacts']
    assert 'gps-replay.html' in diagnostics['artifacts']
    assert diagnostics['diagnostics'] == ['WARN navigation diagnostic']
    assert '\x1b' not in (tmp_path / 'gps_smoke.launch.log').read_text()
    document = (tmp_path / 'report.html').read_text(encoding='utf-8')
    assert 'gps_smoke</strong>' in document
    assert 'data:image/svg+xml;base64,' in document
    assert 'id="gps-replay"' in document
    assert '<iframe title="GPS map replay" srcdoc=' in document
    assert 'download href="gps-replay.html"' in document
    svg = ET.parse(tmp_path / 'gps_smoke.svg').getroot()
    islands = svg.findall('.//{http://www.w3.org/2000/svg}polygon[@data-island]')
    assert len(islands) == 2 * len(CONFIG['islands'])
    assert '52.0436549' in (tmp_path / 'gps_smoke.svg').read_text(encoding='utf-8')
