from setuptools import setup

package_name = 'earthwrite_ur_draw'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/draw.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tathagata Chowdhury',
    maintainer_email='tathagata@example.com',
    description='UR5e word-drawing: ROS 2 control + MuJoCo simulation (EarthWrite)',
    license='BSD-3-Clause',
    entry_points={
        'console_scripts': [
            'sim_node = earthwrite_ur_draw.sim_node:main',
            'draw_trajectory = earthwrite_ur_draw.draw_node:main',
            'verify_joints = earthwrite_ur_draw.verify_node:main',
            'word_gui = earthwrite_ur_draw.word_gui:main',
        ],
    },
)
