from setuptools import find_packages, setup

package_name = 'dsp_ekf_fusion'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/ekf_fusion.launch.py']),
        ('share/' + package_name + '/config', ['config/controller.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Copilot',
    maintainer_email='user@example.com',
    description='Multi-sensor fusion EKF baseline for TurtleBot 4 navigation.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ekf_fusion_node = dsp_ekf_fusion.ekf_fusion_node:main',
            'occupancy_grid_node = dsp_ekf_fusion.occupancy_grid_node:main',
            'astar_planner_node = dsp_ekf_fusion.astar_planner_node:main',
            'dwa_planner_node = dsp_ekf_fusion.dwa_planner_node:main',
            'goal_handler_node = dsp_ekf_fusion.goal_handler_node:main',
        ],
    },
)
