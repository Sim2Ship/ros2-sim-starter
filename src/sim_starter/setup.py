from glob import glob

from setuptools import find_packages, setup

package_name = 'sim_starter'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/models', glob('models/*.xml')),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    zip_safe=True,
    maintainer='Sim2Ship',
    maintainer_email='maintainer@example.com',
    description='ROS 2 + MuJoCo simulation starter kit',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'sim_node = sim_starter.sim_node:main',
            'go_to_goal = sim_starter.go_to_goal_node:main',
        ],
    },
)
