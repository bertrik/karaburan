from pathlib import Path
import xml.etree.ElementTree as ET


PACKAGE_DIR = Path(__file__).parents[1]


def test_catamaran_has_two_separate_buoyant_hulls_within_navigation_envelope():
    model = ET.parse(PACKAGE_DIR / 'models' / 'karaburan_boat.sdf')
    hull = model.find('./model/link[@name="hull"]')
    collisions = hull.findall('collision')
    assert len(collisions) == 2
    offsets = []
    volume = 0.0
    for collision in collisions:
        length, width, depth = map(float, collision.findtext('geometry/box/size').split())
        _, y, _, _, _, _ = map(float, collision.findtext('pose').split())
        assert abs(y) + width / 2.0 <= 0.125 + 1e-9
        assert abs(y) > width / 2.0
        offsets.append(y)
        volume += length * width * depth
    assert min(offsets) < 0 < max(offsets)
    # Reserve buoyancy must exceed the complete hull + two rotor masses.
    assert volume * 1000.0 > 2.1


def test_complete_vessel_mass_is_trimmed_about_the_buoyancy_centre():
    model = ET.parse(PACKAGE_DIR / 'models' / 'karaburan_boat.sdf')
    longitudinal_moment = 0.0
    for link in model.findall('./model/link'):
        link_pose = [float(value) for value in link.findtext('pose', '0 0 0 0 0 0').split()]
        inertial = link.find('inertial')
        mass = float(inertial.findtext('mass'))
        mass_pose = [float(value) for value in inertial.findtext('pose').split()]
        longitudinal_moment += mass * (link_pose[0] + mass_pose[0])
    assert abs(longitudinal_moment) < 1e-9


def test_simulation_owns_model_world_and_control_node():
    setup = (PACKAGE_DIR / 'setup.py').read_text()
    launch = (PACKAGE_DIR / 'launch' / 'sim.launch.py').read_text()
    model = (PACKAGE_DIR / 'models' / 'karaburan_boat.sdf').read_text()
    world = (PACKAGE_DIR / 'worlds' / 'world.sdf').read_text()

    assert "glob('models/*.sdf')" in setup
    assert "glob('worlds/*.sdf')" in setup
    assert "glob('config/*.json')" in setup
    assert 'generate_ravensberg_scenario' in setup
    assert 'simcontrol_node = karaburan_simulation.simcontrolnode:main' in setup
    assert "get_package_share_directory('karaburan_simulation')" in launch
    assert "'generated', 'ravensberg_mvp.sdf'" in launch
    assert "DeclareLaunchArgument('world_name', default_value='ravensberg')" in launch
    assert "default_value='gz-physics-dartsim-plugin'" in launch
    assert "'--physics-engine ', physics_engine" in launch
    assert "DeclareLaunchArgument('x', default_value='-120.0')" in launch
    assert "'headless'" in launch
    assert "'with_rviz'" in launch
    assert "'with_map'" in launch
    assert '<pose>0 0 0.155 0 0 0</pose>' in model
    assert '<gz_frame_id>lidar_link</gz_frame_id>' in model
    assert '<min_angle>-3.141593</min_angle>' in model
    assert '<max_angle> 3.141593</max_angle>' in model
    assert '<visibility_mask>4294967294</visibility_mask>' in model
    assert '<visibility_flags>1</visibility_flags>' in world
    assert model.count('<xyz>1 0 0</xyz>') == 2
    assert model.count('<thrust_coefficient>0.004422</thrust_coefficient>') == 2
    assert '<pose>0.0125 0 -0.05 0 0 0</pose>' in model
    assert model.count('<pose>-0.25 0.11 -0.04 0 0 0</pose>') == 1
    assert model.count('<pose>-0.25 -0.11 -0.04 0 0 0</pose>') == 1
    assert '<kP>-12.0</kP>' in model
    assert '<latitude_deg>52.018599</latitude_deg>' in world
    assert '<longitude_deg>4.708720</longitude_deg>' in world
    assert '<collision_detector>bullet</collision_detector>' in world


def test_ravensberg_launch_uses_generated_world_and_configured_start():
    launch = (
        PACKAGE_DIR / 'launch' / 'ravensberg.launch.py'
    ).read_text()

    assert "'scenario_config'" in launch
    assert "'output_dir'" in launch
    assert 'generate_scenario(config_path, output_dir)' in launch
    assert "'world_sdf': str(result.world_path)" in launch
    assert "'x': str(start['x'])" in launch


def test_gazebo_server_owns_world_before_optional_gui_connects():
    launch = (PACKAGE_DIR / 'launch' / 'sim.launch.py').read_text()

    assert "'--physics-engine ', physics_engine" in launch
    assert "'gz_args': '-g'" in launch
    assert 'actions=[gazebo_gui]' in launch
    assert 'condition=UnlessCondition(headless)' in launch
    assert "'gz_args': [world_sdf, ' -r']" not in launch
