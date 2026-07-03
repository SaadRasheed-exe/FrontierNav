from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'robot_simulation'

data_files = [
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    ('share/' + package_name + '/worlds', glob('worlds/*')),
    ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
]

for root, dirs, files in os.walk('models'):
    if files:
        install_dir = os.path.join('share', package_name, root)
        data_files.append((
            install_dir,
            [os.path.join(root, f) for f in files]
        ))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='saad',
    maintainer_email='saad@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
