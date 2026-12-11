from pathlib import Path


PACKAGE_DIR = Path(__file__).parents[1]


def test_bringup_owns_production_orchestration_and_imu_filter():
    setup = (PACKAGE_DIR / 'setup.py').read_text()
    package = (PACKAGE_DIR / 'package.xml').read_text()
    boat = (PACKAGE_DIR / 'launch' / 'boat.launch.py').read_text()
    instruments = (
        PACKAGE_DIR / 'launch' / 'measurement_instruments.launch.py'
    ).read_text()
    storage = (PACKAGE_DIR / 'launch' / 'storage.launch.py').read_text()
    imu = (PACKAGE_DIR / 'config' / 'imu_filter.yaml').read_text()
    imu_launch = (PACKAGE_DIR / 'launch' / 'imu.launch.py').read_text()

    assert "glob('config/*.yaml')" in setup
    assert "glob('launch/*.launch.py')" in setup
    assert "get_package_share_directory('karaburan_bringup')" in imu_launch
    assert "_include('navigation', 'nav2_stack.launch.py'" in boat
    assert '<exec_depend>navigation</exec_depend>' in package
    assert "package='lidar'" in instruments
    assert "package='tempreader'" in instruments
    assert "'navigation': [" in storage
    assert "icm20948_default='true'" in boat
    assert 'mpu9250' not in boat + package
    assert "'imu.launch.py'" in instruments
    assert "get_package_share_directory('icm20948')" in imu_launch
    assert "package='imu_filter_madgwick'" in imu_launch
    assert 'use_mag: false' in imu
    assert 'publish_tf: false' in imu
    assert 'remove_gravity_vector: false' in imu
