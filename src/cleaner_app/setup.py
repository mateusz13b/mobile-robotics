from setuptools import find_packages, setup

setup(
    name='cleaner_app',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages',['resource/cleaner_app']),
                ('share/cleaner_app',['package.xml'])],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project contributors',
    maintainer_email='maintainer@example.com',
    description='Python occupancy-grid simulation and safe single-goal navigation',
    license='LicenseRef-Project-Notice',
    tests_require=['pytest'],
    entry_points={'console_scripts':[
        'world_node = cleaner_app.ros.world_node:main',
        'robot_node = cleaner_app.ros.robot_node:main',
        'navigation_node = cleaner_app.ros.navigation_node:main',
        'command_mux = cleaner_app.ros.command_mux:main',
        'teleop = cleaner_app.ros.teleop:main',
        'mission_node = cleaner_app.ros.mission_node:main',
    ]},
)
