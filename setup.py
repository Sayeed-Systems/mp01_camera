from glob import glob

from setuptools import find_packages, setup

package_name = 'mp01_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            'share/' + package_name + '/config',
            glob('config/*.yaml') + glob('config/*.xml'),
        ),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='MP-01 stereo camera acquisition subsystem',
    license='TODO: License declaration',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'camera_node = mp01_camera.camera_node:main',
            'camera_viewer_node = mp01_camera.camera_viewer_node:main',
            'stream_server_node = mp01_camera.stream_server_node:main',
        ],
    },
)
