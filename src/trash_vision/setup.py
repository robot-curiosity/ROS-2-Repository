from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'trash_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'detector = trash_vision.detector_node:main',
            'ultrasonic = trash_vision.ultrasonic_node:main',
            'drive = trash_vision.drive_node:main',
            'pico_bridge = trash_vision.pico_bridge_node:main',
            'arm = trash_vision.arm_node:main',
            'gps_imu = trash_vision.gps_imu_node:main',
            'behavior = trash_vision.behavior_node:main',
            'sim = trash_vision.sim_node:main',
            'hardware_check = trash_vision.hardware_check:main',
            'calibrate_encoders = trash_vision.calibrate:main_encoders',
            'calibrate_drive = trash_vision.calibrate:main_drive',
            'calibrate_pick_zone = trash_vision.calibrate:main_pick_zone',
            'calibrate_camera = trash_vision.calibrate:main_camera',
            'trial_summary = trash_vision.trial_summary:main',
            'sonar_test = trash_vision.calibrate:main_sonar',
            'bench = trash_vision.bench:run',
            'dashboard = trash_vision.dashboard:main',
            'tune_wheels = trash_vision.tune_wheels:run',
            'record_trial = trash_vision.record_trial:run',
            'analyze_run = trash_vision.analyze_run:run',
            'replay_run = trash_vision.replay_run:run',
            'sweep_sim = trash_vision.sweep_sim:run',
            'rig_pick = trash_vision.rig_pick:main',
            'calibrate_handeye = trash_vision.handeye:main_handeye',
            'arm_touch_test = trash_vision.handeye:main_touch',
            'capture_dataset = trash_vision.capture_dataset:run',
            'eval_detector = trash_vision.eval_detector:run',
            'preflight = trash_vision.preflight:main',
            'analyze_trials = trash_vision.analyze_trials:run',
            'grasp_runner = trash_vision.grasp_runner:run',
        ],
    },
)
