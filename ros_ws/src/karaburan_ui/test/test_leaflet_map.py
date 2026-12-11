import json
import math
from pathlib import Path
from types import SimpleNamespace

from karaburan_ui.leaflet_map import map_point_to_wgs84, MapState


PACKAGE_DIR = Path(__file__).parents[1]


def test_leaflet_map_owns_web_asset_and_navigation_topics():
    setup = (PACKAGE_DIR / 'setup.py').read_text()
    map_node = (PACKAGE_DIR / 'karaburan_ui' / 'leaflet_map.py').read_text()
    map_launch = (PACKAGE_DIR / 'launch' / 'leaflet_map.launch.py').read_text()
    map_html = (PACKAGE_DIR / 'web' / 'leaflet_map.html').read_text()

    assert "glob('web/*')" in setup
    assert 'leaflet_map = karaburan_ui.leaflet_map:main' in setup
    assert 'ORIGIN_LATITUDE = 52.018599' in map_launch
    assert 'ORIGIN_LONGITUDE = 4.708720' in map_launch
    assert "package='karaburan_ui'" in map_launch
    assert "get_package_share_directory('karaburan_ui')" in map_node
    assert "NavSatFix, '/fix/valid'" in map_node
    assert "NavPath, '/plan'" in map_node
    assert 'tile.openstreetmap.org' in map_html
    assert 'OpenStreetMap contributors' in map_html


def test_map_point_conversion_preserves_origin_and_moves_east():
    origin = (52.018599, 4.708720)
    assert map_point_to_wgs84(0.0, 0.0, *origin) == [*origin]

    latitude, longitude = map_point_to_wgs84(10.0, 0.0, *origin)
    assert math.isclose(latitude, origin[0])
    assert longitude > origin[1]


def test_plan_projection_uses_navsat_frame_instead_of_world_origin():
    state = MapState(52.0436549, 4.7416484)
    position = SimpleNamespace(x=2.0, y=3.0)
    message = SimpleNamespace(poses=[SimpleNamespace(pose=SimpleNamespace(position=position))])
    state.update_plan(message)
    assert json.loads(state.to_json())['plan'] == []
    state.set_plan_projection([[52, 4], [52, 4.0001], [52.0001, 4]])
    state.update_plan(message)
    point = json.loads(state.to_json())['plan'][0]
    assert math.isclose(point[0], 52.00003)
    assert math.isclose(point[1], 4.00002)
