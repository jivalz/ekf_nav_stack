from glob import glob

from setuptools import find_packages, setup

package_name = 'global_planner'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hiro',
    maintainer_email='jivaldhingra@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'astar_planner = global_planner.astar_planner:main',
            'mpc_controller = global_planner.mpc_controller:main',
            'mpc_casadi = global_planner.mpc_casadi:main',
            'astar_hardware = global_planner.astar_hardware:main',
            'mpc_hardware = global_planner.mpc_hardware:main',
            'nav_metrics_logger = global_planner.nav_metrics_logger:main',
        ],
    },
)
