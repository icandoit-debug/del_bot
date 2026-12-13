from setuptools import find_packages, setup
import os 
from glob import glob
package_name = 'del_ctrl'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),

    data_files=[
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='siyanth',
    maintainer_email='siyanth@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': ['nav_service_node = del_ctrl.nav_service_node:main',
        'cargo_action_node = del_ctrl.cargo_action_node:main',
        'gui_node = del_ctrl.gui_node:main'
        ],
    },
)
