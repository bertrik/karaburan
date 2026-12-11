"""Exercise the deadline with real stalled child processes and partial evidence."""

import json
import os
from pathlib import Path
import time

from karaburan_navigation_tests.gps_suite import run_scenario


def test_timeout_fails_and_reaps_both_runner_and_orphan_simulator(tmp_path, monkeypatch):
    executable = tmp_path / 'ros2'
    executable.write_text(
        '#!/bin/bash\n'
        'if [[ "$1" == launch ]]; then\n'
        '  bash -c \'trap "" TERM; echo $$ > "$GPS_CHILD_PID"; exec sleep 60\' &\n'
        'fi\n'
        'trap "" TERM\n'
        'sleep 60\n')
    executable.chmod(0o755)
    monkeypatch.setenv('PATH', str(tmp_path) + os.pathsep + os.environ['PATH'])
    child_pid = tmp_path / 'child.pid'
    monkeypatch.setenv('GPS_CHILD_PID', str(child_pid))
    config_path = (Path(__file__).parents[2]
                   / 'karaburan_simulation/config/ravensberg_mvp.json')
    config = json.loads(config_path.read_text())
    started = time.monotonic()
    result = run_scenario('gps_smoke', tmp_path, config, 0.5)
    assert not result['passed']
    assert 'error' in result
    assert time.monotonic() - started < 6
    assert child_pid.exists(), 'The test must actually start the orphan simulator'
    status = Path(f'/proc/{int(child_pid.read_text())}/stat')
    assert not status.exists() or status.read_text().split()[2] == 'Z'
