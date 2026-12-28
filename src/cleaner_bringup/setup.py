from glob import glob
from setuptools import setup

setup(
    name='cleaner_bringup', version='0.1.0', packages=['cleaner_bringup'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/cleaner_bringup']),
        ('share/cleaner_bringup', ['package.xml']),
        ('share/cleaner_bringup/launch', glob('launch/*')),
        ('share/cleaner_bringup/config', glob('config/*')),
        ('share/cleaner_bringup/maps', glob('maps/*')),
        ('share/cleaner_bringup/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Project contributors', maintainer_email='maintainer@example.com',
    description='Launch configuration and maps for the cleaner demo.', license='LicenseRef-Project-Notice',
)
