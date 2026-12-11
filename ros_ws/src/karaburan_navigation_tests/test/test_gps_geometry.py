"""Guard the geographic origin, omitted collisions and between-sample hull sweep."""

from copy import deepcopy
import json
import math
from pathlib import Path

from karaburan_navigation_tests.gps_geometry import (
    enu,
    geographic,
    map_basis,
    scenario,
    swept_violations,
)
from karaburan_navigation_tests.gps_report import evaluate, write_reports
from karaburan_simulation.ravensberg_scenario import is_navigable_water


PACKAGE = Path(__file__).parents[1]
CONFIG = json.loads(
    (PACKAGE.parent / 'karaburan_simulation/config/ravensberg_mvp.json').read_text())


def small_world():
    island = {'id': 'no_physics', 'points': [[-0.1, -1], [0.1, -1], [0.1, 1], [-0.1, 1]],
              'collision': {'type': 'none'}}
    return {'water_outline': [[-10, -10], [10, -10], [10, 10], [-10, 10]], 'islands': [island]}


def pose(x, y=0, yaw=0, time=0):
    return {'x': x, 'y': y, 'yaw': yaw, 'time': time}


def test_origin_and_finite_routes_keep_real_coordinates():
    route = scenario('gps_ravensberg_full', CONFIG)
    assert route['origin']['latitude_deg'] == 52.0436549
    assert route['origin']['longitude_deg'] == 4.7416484
    assert len(route['points']) == 5
    assert route['route'][0] == route['route'][-1]
    assert all(is_navigable_water(CONFIG, point) for point in route['points'])
    assert 400 < route['start'][0] < 410
    legacy = scenario('gps_shuttle_full', CONFIG)
    assert not legacy['ravensberg']
    assert legacy['points'][0] == [0, 0]
    assert len(legacy['points']) == 3


def test_wgs84_projection_round_trips_at_both_scenario_origins():
    for name in ('gps_shuttle_full', 'gps_ravensberg_full'):
        origin = scenario(name, CONFIG)['origin']
        for expected in ((0, 0), (500, -250), (-120, 0)):
            assert math.dist(enu(*geographic(*expected, origin), origin), expected) < 1e-5


def test_plan_calibration_rejects_mixed_startup_responses():
    assert map_basis([[120, 0], [130, 0], [120, 10]]) == ([120, 0], [1, 0], [0, 1])
    assert map_basis([[0, 0], [130, 0], [120, 10]]) is None
    assert map_basis([[0, 0], [0, 0], [0, 0]]) is None
    assert map_basis([[math.nan, 0], [10, 0], [0, 10]]) is None


def test_hull_hits_island_even_when_its_centre_and_physics_are_clear():
    config = small_world()
    # Centre is in water, but the bow overlaps the island.
    assert swept_violations([pose(-0.3)], config)[0]['object'] == 'no_physics'
    assert not swept_violations([pose(-1)], config)


def test_sweep_finds_an_island_between_clear_endpoints():
    config = small_world()
    assert not swept_violations([pose(-2)], config)
    assert not swept_violations([pose(2)], config)
    assert swept_violations([pose(-2), pose(2, time=1)], config)


def test_hull_finds_small_contained_island_and_concave_shore_crossing():
    config = small_world()
    config['islands'][0]['points'] = [[-0.01, -0.01], [0.01, -0.01], [0, 0.01]]
    assert swept_violations([pose(0)], config)
    config['islands'] = []
    config['water_outline'] = [[-10, -10], [10, -10], [10, 10], [0.05, 10],
                               [0.05, 0], [-0.05, 0], [-0.05, 10], [-10, 10]]
    assert swept_violations([pose(0, 0.05)], config)[0]['object'] == 'shoreline'


def test_real_route_chords_cross_land_and_smoke_stays_in_water():
    route = scenario('gps_ravensberg_full', CONFIG)
    samples = [pose(*point) for point in route['points']]
    assert swept_violations(samples, CONFIG)
    smoke = scenario('gps_smoke', CONFIG)
    assert not swept_violations([pose(*smoke['start'][:2])] + [
        pose(*point) for point in smoke['points']], CONFIG)


def test_action_success_cannot_hide_missing_out_of_order_or_nonfinite_evidence():
    route = scenario('gps_smoke', CONFIG)
    report = {'scenario': 'gps_smoke', 'route': route, 'finite_state': True,
              'action_succeeded': True, 'wall_seconds': 3,
              'plans': [{'points': route['points']}],
              'samples': [pose(*point, time=i) for i, point in enumerate(route['points'])]}
    assert evaluate(deepcopy(report), CONFIG)['passed']
    reverse = deepcopy(report)
    reverse['samples'].reverse()
    assert not evaluate(reverse, CONFIG)['passed']
    report['samples'][0]['x'] = math.nan
    assert not evaluate(report, CONFIG)['passed']
    report['samples'] = []
    assert not evaluate(report, CONFIG)['passed']


def test_replay_preserves_partial_failure_and_contains_no_external_assets(tmp_path):
    report = evaluate({'scenario': 'gps_smoke', 'route': scenario('gps_smoke', CONFIG),
                       'samples': [], 'finite_state': True, 'action_succeeded': False,
                       'wall_seconds': 100, 'error': 'Startup timeout'}, CONFIG)
    write_reports(tmp_path, [report], CONFIG, PACKAGE / 'web/gps_replay.html')
    document = (tmp_path / 'gps-replay.html').read_text()
    assert '__GPS_DATA__' not in document
    assert 'Startup timeout' in document
    assert 'type="range"' in document
    assert '<script src=' not in document
    assert 'fetch(' not in document
    assert 'requestAnimationFrame' in document
    assert 'gps_smoke' in (tmp_path / 'gps.junit.xml').read_text()
