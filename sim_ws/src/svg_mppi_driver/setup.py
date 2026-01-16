from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'svg_mppi_driver'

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
        (os.path.join('share', package_name, 'racelines'), glob('racelines/*.csv')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='jin',
    maintainer_email='jin@todo.todo',
    description='SVG MPPI driver for F1TENTH Gym ROS2',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            # MPPI 컨트롤러는 별도 패키지의 노드를 사용하므로 여기서는 launch 파일만 제공
        ],
    },
)
