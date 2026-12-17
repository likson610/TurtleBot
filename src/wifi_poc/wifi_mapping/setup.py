from glob import glob

from setuptools import setup

package_name = 'wifi_mapping'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='User',
    maintainer_email='user@todo.todo',
    description='Skanowanie Wi-Fi i heatmapa RSSI na mapie',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'wifi_scanner = wifi_mapping.wifi_scanner:main',
            'wifi_heatmap = wifi_mapping.wifi_heatmap_node:main',
        ],
    },
)
