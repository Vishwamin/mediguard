from glob import glob

from setuptools import setup

name = 'mediguard_simulation'
setup(
    name=name,
    version='0.2.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.py')),
        ('share/' + name + '/worlds', glob('worlds/*.wbt')),
        ('share/' + name + '/resource', glob('resource/*.xacro') + glob('resource/*.yaml') + glob('resource/*.srdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'suction_supervisor = mediguard_simulation.suction_supervisor:main',
        ],
    },
)
