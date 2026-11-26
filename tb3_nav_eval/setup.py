from glob import glob

from setuptools import setup

package_name = 'tb3_nav_eval'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.config')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kvsh443',
    maintainer_email='15032197+kvsh443@users.noreply.github.com',
    description='Sensor based goal reaching for TurtleBot3 Burger in Gazebo and on the real robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'goal_navigator = tb3_nav_eval.goal_navigator:main',
            'metrics_logger = tb3_nav_eval.metrics_logger:main',
        ],
    },
)
