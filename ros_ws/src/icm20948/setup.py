from glob import glob

from setuptools import find_packages, setup


setup(
    name='icm20948',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/icm20948']),
        ('share/icm20948', ['package.xml', 'README.md']),
        ('share/icm20948/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pi',
    maintainer_email='mleegwt@users.noreply.github.com',
    description='Karaburan ICM-20948 I2C IMU driver',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['icm20948_node = icm20948.imu_node:main']},
)
