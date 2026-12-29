from glob import glob
from setuptools import setup

setup(
    name='cleaner_description', version='0.1.0', packages=['cleaner_description'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/cleaner_description']),
        ('share/cleaner_description', ['package.xml']),
        ('share/cleaner_description/urdf', glob('urdf/*')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='mateusz13b', maintainer_email='110067163+mateusz13b@users.noreply.github.com',
    description='SI-scale URDF vacuum cleaner model.', license='MIT',
)
