from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_behaviours'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='saad',
    maintainer_email='saadrasheed2003@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'obstacle_avoidance = robot_behaviours.obstacle_avoidance:main',
            'wall_following = robot_behaviours.wall_following:main',
            'frontier_detector = robot_behaviours.frontier_detector:main',
            'frontier_planner = robot_behaviours.frontier_planner:main',
        ],
    },
)
