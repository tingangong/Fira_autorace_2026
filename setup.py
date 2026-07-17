from setuptools import setup
from glob import glob

package_name = 'autorace_mission'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/models', glob('models/*.pt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'mission_controller_lane_traffic = autorace_mission.mission_controller_lane_traffic:main',
            'detect_sign_yolo = autorace_mission.detect_sign_yolo:main',
        ],
    },
)
