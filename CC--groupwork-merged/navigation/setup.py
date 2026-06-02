from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
	(os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ntu-user',
    maintainer_email='n1209921@ntu.ac.uk',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'basic_mapping_node = navigation.basic_mapping_node:main',
            'goal_detection_node = navigation.goal_detection_node:main',
            'nav2_goal_node = navigation.nav2_goal_node:main',
            'pc_to_depth_image = navigation.pc_to_depth_image:main',
            'pc_to_scan_node = navigation.pc_to_scan_node:main',
            'rgbd_sync_republisher = navigation.rgbd_sync_republisher:main',
            'scan_restamper = navigation.scan_restamper:main',
            'traffic_rules_node = navigation.traffic_rules_node:main',
	    'odom_tf_broadcaster = navigation.odom_tf_broadcaster:main',
	    'MultiModalConverter = my_package.MultiModalConverter:main',
	    'odom_to_tf_node = navigation.odom_to_tf_node:main',
        ],
    },
)
