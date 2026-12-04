import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'warrior_selfdrive_eval'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yihao Cai',
    maintainer_email='yihaocai007@gmail.com',
    description='Referee and drivers for the IGVC 2027 Self Drive test scenarios',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'referee = warrior_selfdrive_eval.referee_node:main',
            'oracle = warrior_selfdrive_eval.oracle_node:main',
            'agent = warrior_selfdrive_eval.agent_node:main',
            'recorder = warrior_selfdrive_eval.recorder_node:main',
            'dry_run = warrior_selfdrive_eval.dry_run:main',
        ],
    },
)
