from glob import glob

from setuptools import find_packages, setup

package_name = 'promoter_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='promoter',
    maintainer_email='todo@example.com',
    description='AI Promoter differential-drive base',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'serial_bridge = promoter_robot.serial_bridge:main',
            'fake_firmware = promoter_robot.fake_firmware:main',
            'go_to_booths = promoter_robot.go_to_booths:main',
            'save_booth = promoter_robot.save_booth:main',
        ],
    },
)
