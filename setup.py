import os
from glob import glob
from setuptools import setup

package_name = 'chassis_description'

model_files = [
    f for f in glob('models/cpr_agriculture/*')
    if os.path.isfile(f)
]

model_mesh_files = [
    f for f in glob('models/cpr_agriculture/meshes/*')
    if os.path.isfile(f)
]

setup(
    name=package_name,
    version='2.1.0',
    packages=[package_name],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'urdf'),
            glob('urdf/*.urdf')
        ),
        (
            os.path.join('share', package_name, 'meshes'),
            glob('meshes/*.stl')
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')
        ),
        (
            os.path.join('share', package_name, 'rviz'),
            glob('rviz/*.rviz')
        ),
        (
            os.path.join('share', package_name, 'worlds'),
            [f for f in glob('worlds/*') if os.path.isfile(f)]
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')
        ),
        (
            os.path.join('share', package_name, 'behavior_trees'),
            glob('behavior_trees/*.xml')
        ),
        (
            os.path.join('share', package_name, 'textures', 'college'),
            glob('textures/college/*.png')
        ),
        (
            os.path.join('share', package_name, 'maps'),
            [f for f in glob('maps/*') if os.path.isfile(f)]
        ),
        (
            os.path.join(
                'share', package_name, 'models', 'cpr_agriculture'
            ),
            model_files
        ),
        (
            os.path.join(
                'share', package_name, 'models',
                'cpr_agriculture', 'meshes'
            ),
            model_mesh_files
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=True,

    maintainer='manik',
    maintainer_email='user@example.com',

    description='Four wheel agricultural mobile robot simulation',
    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'odom_sim = chassis_description.odom_sim:main',
            'patrol = chassis_description.patrol:main',
            'save_map = chassis_description.save_map:main',
        ],
    },
)
