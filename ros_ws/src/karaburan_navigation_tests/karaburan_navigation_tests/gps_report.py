"""Evaluate GPS evidence and write a portable, offline replay and JUnit."""

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from karaburan_navigation_tests.gps_evidence import render_svg
from karaburan_navigation_tests.gps_geometry import forbidden_regions, swept_violations
from karaburan_navigation_tests.maneuver_report import clean_launch_log


def evaluate(report, config):
    """Require actual ordered arrivals, action success and independent hull clearance."""
    samples = report.get('samples', [])
    route = report['route']
    finite = bool(samples) and report.get('finite_state', False) and all(
        all(math.isfinite(sample[k]) for k in ('x', 'y', 'yaw', 'time')) for sample in samples)
    violations = swept_violations(samples, config) if finite and route['ravensberg'] else []
    reached = []
    cursor = 0
    for index, point in enumerate(route['points']):
        for sample_index in range(cursor, len(samples)):
            sample = samples[sample_index]
            if math.hypot(sample['x'] - point[0], sample['y'] - point[1]) <= 0.6:
                reached.append({'waypoint': index, 'time': sample['time'], 'kind': 'reached'})
                cursor = sample_index + 1
                break
        else:
            break
    checks = {
        'action_succeeded_without_missed_waypoints': report.get('action_succeeded', False),
        'finite_geographic_trace': finite and len(samples) >= 2,
        'ordered_waypoint_arrivals_within_0_6m': len(reached) == len(route['points']),
        'swept_hull_clear_of_all_retained_islands_and_shore': not violations,
    }
    plans = report.get('plans', [])

    def near_start(sample, plan):
        return math.dist([sample['x'], sample['y']], plan['points'][0]) <= 0.75

    checks['geographic_plan_matches_recorded_position'] = bool(plans) and all(
        plan['points'] and any(near_start(sample, plan) for sample in samples) for plan in plans)
    if report.get('error'):
        checks['no_runner_error_or_timeout'] = False
    report.update(checks=checks, passed=all(checks.values()), violations=violations,
                  arrivals=reached, island_check_applicable=route['ravensberg'])
    simulated = samples[-1]['time'] - samples[0]['time'] if len(samples) > 1 else 0
    report.update(simulated_seconds=simulated,
                  real_time_factor=simulated / report['wall_seconds']
                  if report.get('wall_seconds', 0) > 0 else 0)
    return report


def write_reports(root, reports, config, template):
    """Write self-contained replay data, JUnit and independently useful traces."""
    suite = ET.Element('testsuite', name='GPS navigation')
    for report in reports:
        case = ET.SubElement(suite, 'testcase', name=report['scenario'],
                             classname='gps', time=f'{report.get("wall_seconds", 0):.3f}')
        if not report['passed']:
            failed = ', '.join(k for k, value in report['checks'].items() if not value)
            ET.SubElement(case, 'failure', message=failed).text = report.get('error', failed)
        artifacts = [f'{report["scenario"]}.{suffix}' for suffix in (
            'svg', 'json', 'launch.log', 'runner.log')] + ['gps-replay.html']
        diagnostics = []
        for suffix in ('launch.log', 'runner.log'):
            diagnostics.extend(clean_launch_log(root / f'{report["scenario"]}.{suffix}'))
        (root / f'{report["scenario"]}.svg').write_text(
            render_svg(report, config), encoding='utf-8')
        ET.SubElement(case, 'system-out').text = json.dumps({
            'artifacts': artifacts, 'diagnostics': diagnostics,
            'wall_seconds': report.get('wall_seconds', 0),
            'checks': report['checks'], 'replay': 'gps-replay.html',
            'simulated_seconds': report['simulated_seconds'],
            'real_time_factor': report['real_time_factor']})
        (root / f'{report["scenario"]}.json').write_text(
            json.dumps(report, allow_nan=False), encoding='utf-8')
    suite.set('tests', str(len(reports)))
    suite.set('failures', str(sum(not r['passed'] for r in reports)))
    ET.ElementTree(suite).write(root / 'gps.junit.xml', encoding='utf-8', xml_declaration=True)
    data = {'reports': reports, 'map': {
        'outline': config['water_outline'], 'islands': config['islands'],
        'regions': forbidden_regions(config)[len(config['islands']):],
        'origin': config['coordinates']['origin'], 'source': config['source']}}
    payload = json.dumps(data, allow_nan=False).replace('<', '\\u003c')
    document = Path(template).read_text(encoding='utf-8').replace('__GPS_DATA__', payload)
    (root / 'gps-replay.html').write_text(document, encoding='utf-8')
