from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'lesson8_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='soham',
    maintainer_email='sohampanji123@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'turtle_tf_broadcaster = lesson8_py.turtle_tf_broadcaster:main',
        'turtle_follower = lesson8_py.turtle_follower:main',
        'object_to_world = lesson8_py.object_to_world:main',
        'turtle_tf_broadcaster_cpp = lesson8_cpp.turtle_tf_broadcaster:main',
        'tf_demo_launch = lesson8_py.launch.tf_demo:main',
    ],
    },
)
