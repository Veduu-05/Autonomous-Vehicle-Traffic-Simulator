from glob import glob
from setuptools import setup

name = 'city_car'
setup(
    name=name,
    version='1.0.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.py')),
        ('share/' + name + '/worlds', glob('worlds/*.wbt')),
        ('share/' + name + '/resource', glob('resource/*.urdf')),
        ('share/' + name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'perception = city_car.perception_node:main',
        'driver = city_car.driver_node:main',
        'evaluator = city_car.evaluator_node:main',
        'train_rl = city_car.train_rl:main',
        'make_world = city_car.make_world:main',
    ]},
)
