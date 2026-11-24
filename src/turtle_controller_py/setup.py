from setuptools import find_packages, setup

package_name = 'turtle_controller_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='soham',
    maintainer_email='soham@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'go_to_goal = turtle_controller_py.go_to_goal:main',
        'draw_square = turtle_controller_py.draw_square:main',
        'draw_circle = turtle_controller_py.turtle_circle:main',
    ],
},
)
