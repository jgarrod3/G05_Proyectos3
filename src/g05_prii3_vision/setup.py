from glob import glob

from setuptools import setup

package_name = 'g05_prii3_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='G05',
    maintainer_email='g05@prii3.local',
    description='ArUco de la cámara cenital publicados por topic (PBI 4.1)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'overhead_camera = g05_prii3_vision.overhead_camera:main',
            'ver_camara = g05_prii3_vision.ver_camara:main',
        ],
    },
)
