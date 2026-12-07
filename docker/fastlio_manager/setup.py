from glob import glob

from setuptools import setup

package_name = 'fastlio_manager'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mustafa',
    maintainer_email='mabatay52@gmail.com',
    description='Starts and stops FAST-LIO through ROS services.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'manager = fastlio_manager.manager:main',
        'bag_to_map = fastlio_manager.bag_to_map:main',
    ]},
)
