from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'manipulation_pipeline'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Shamita Nalamutt',
    maintainer_email='108322515+SVish1@users.noreply.github.com',
    description=('Fault-tolerant pick-and-place pipeline for the Franka Panda '
                 'using MoveIt 2 and TF2.'),
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'scene_broadcaster = manipulation_pipeline.scene_broadcaster:main',
            'pick_place_node = manipulation_pipeline.pick_place_node:main',
            'synthetic_camera = manipulation_pipeline.synthetic_camera:main',
            'object_detector = manipulation_pipeline.object_detector:main',
            'pick_place_skills = manipulation_pipeline.skill_server:main',
            'task_runner = manipulation_pipeline.task_runner:main',
        ],
    },
)
