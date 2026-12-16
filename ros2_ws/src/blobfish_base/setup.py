from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'blobfish_base'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zichen',
    maintainer_email='90516103+Zi03080514@users.noreply.github.com',
    description='STM32 UART base driver for Blobfish-Bot',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'base_driver_node = blobfish_base.base_driver_node:main',
            'safety_stop_node = blobfish_base.safety_stop_node:main',
            'oled_display_node = blobfish_base.oled_display_node:main',
            'amcl_helper_node = blobfish_base.amcl_helper_node:main',
            'amcl_roam_node = blobfish_base.amcl_roam_node:main',
        ],
    },
)
