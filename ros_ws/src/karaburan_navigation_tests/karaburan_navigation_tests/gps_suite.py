"""Own simulator processes, wall budgets and evidence for finite GPS tests."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from karaburan_navigation_tests.gps_geometry import scenario
from karaburan_navigation_tests.gps_report import evaluate, write_reports
from karaburan_navigation_tests.junit_html_report import merge_junit, render_html


def stop_group(process):
    """Bound cleanup even when a launch parent leaves a simulator child behind."""
    if process is None:
        return
    for sig, grace in ((signal.SIGTERM, 1.0), (signal.SIGKILL, 0.5)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=grace)
        except subprocess.TimeoutExpired:
            pass
        # Always send KILL to the remaining group, including an orphan child.
    process.wait(timeout=1)


def run_scenario(name, root, config, seconds):
    """Start the runner immediately; its readiness is charged to the same budget."""
    domain_offset = ('gps_smoke', 'gps_shuttle_full', 'gps_ravensberg_full').index(name)
    environment = dict(os.environ,
                       ROS_DOMAIN_ID=str(20 + (os.getpid() + domain_offset) % 80),
                       GZ_PARTITION=f'karaburan_gps_{os.getpid()}_{name}',
                       ROS2CLI_NO_DAEMON='1', FASTDDS_BUILTIN_TRANSPORTS='UDPv4',
                       RCUTILS_COLORIZED_OUTPUT='0', GZ_LOG_COLOR='0')
    started = time.monotonic()
    launch = runner = None
    report = {'scenario': name, 'route': scenario(name, config), 'samples': [],
              'plans': [], 'events': [], 'action_succeeded': False}
    path = root / f'{name}.raw.json'
    # Never accept evidence from an earlier execution in a reused directory.
    path.unlink(missing_ok=True)
    try:
        with (root / f'{name}.launch.log').open('w') as launch_log, (
                root / f'{name}.runner.log').open('w') as runner_log:
            launch = subprocess.Popen(
                ['ros2', 'launch', 'karaburan_navigation_tests', 'gps_test.launch.py',
                 f'scenario:={name}'], env=environment, stdout=launch_log,
                stderr=subprocess.STDOUT, start_new_session=True)
            runner = subprocess.Popen(
                ['ros2', 'run', 'karaburan_navigation_tests', 'gps_test_runner',
                 '--scenario', name, '--output', str(path), '--timeout', str(seconds - 5)],
                env=environment, stdout=runner_log, stderr=subprocess.STDOUT,
                start_new_session=True)
            runner.wait(timeout=seconds)
    except Exception as error:
        report['error'] = str(error)
    finally:
        try:
            stop_group(runner)
        finally:
            stop_group(launch)
    if path.exists():
        try:
            trace = json.loads(path.read_text())
            # Keep any orchestration error even if the child claimed success.
            trace.update({k: report[k] for k in ('error',) if k in report})
            report = trace
        except (ValueError, OSError) as error:
            report['error'] = f'Invalid GPS evidence: {error}'
    else:
        report['error'] = report.get('error', 'GPS runner did not produce evidence')
    report['wall_seconds'] = time.monotonic() - started
    return evaluate(report, config)


def main(args=None):
    """Run the short standard test or explicitly selected complete routes."""
    parser = argparse.ArgumentParser()
    parser.add_argument('--mode', choices=('smoke', 'full'), default='smoke')
    parser.add_argument('--route', choices=('all', 'shuttle', 'ravensberg'), default='all')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--route-timeout', type=float, default=1800,
                        help='Wall seconds per complete route, including startup (default 1800).')
    options = parser.parse_args(args)

    def terminate(_signal, _frame):
        raise RuntimeError('GPS suite terminated by the outer wall-clock limit')

    signal.signal(signal.SIGTERM, terminate)
    if not math.isfinite(options.route_timeout) or options.route_timeout < 10:
        parser.error('--route-timeout must be finite and at least 10 seconds')
    options.output.mkdir(parents=True, exist_ok=True)
    simulation = Path(get_package_share_directory('karaburan_simulation'))
    share = Path(get_package_share_directory('karaburan_navigation_tests'))
    config = json.loads((simulation / 'config/ravensberg_mvp.json').read_text())
    names = (['gps_smoke'] if options.mode == 'smoke' else
             [f'gps_{name}_full' for name in ('shuttle', 'ravensberg')
              if options.route in ('all', name)])
    reports = [run_scenario(name, options.output, config,
                            100 if options.mode == 'smoke' else options.route_timeout)
               for name in names]
    write_reports(options.output, reports, config, share / 'web/gps_replay.html')
    if options.mode == 'full':
        merge_junit([options.output / 'gps.junit.xml'], options.output / 'junit.xml')
        render_html(options.output / 'junit.xml', options.output / 'report.html')
    return 0 if all(report['passed'] for report in reports) else 1
