from setuptools import find_packages, setup

package_name = 'undergrad_project_mrs'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/astar_sim', ['astar_sim/map_big.txt']),
        ('share/' + package_name + '/scenarios', ['scenarios/my_world.yaml'])
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            # <name you type after ros2 run> = <package>.<file>:<function>
            'my_mission = undergrad_project_mrs.my_mission:main',
            'astar_tether_mision = undergrad_project_mrs.astar_tether_mission:main',
            'astar_mission = undergrad_project_mrs.astar_mission.py'
        ],
    },
)
