from glob import glob
from setuptools import setup

setup(
    name='limo_estimation', version='0.1.0',
    packages=['limo_estimation'],
    # Non-Python files to install, as (destination under install/, [source files]).
    data_files=[
        # Marker file that lets ROS 2 tools find the package (ament index).
        ('share/ament_index/resource_index/packages', ['resource/limo_estimation']),
        ('share/limo_estimation', ['package.xml']),
        # Launch, config and RViz files, found at run time via get_package_share_directory().
        ('share/limo_estimation/launch', glob('launch/*.launch.py')),
        ('share/limo_estimation/config', glob('config/*.yaml')),
        ('share/limo_estimation/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools', 'numpy'], zip_safe=True,
    maintainer='Corso SSR', maintainer_email='course@example.com',
    description='State estimation on the AgileX LIMO with wheel odometry and 2D LiDAR',
    license='MIT',
    # Executables for `ros2 run limo_estimation <name>`: name = module:function.
    entry_points={'console_scripts': [
        'lidar_wall_odometry = limo_estimation.lidar_wall_odometry:main',
        'paths = limo_estimation.paths:main',
    ]},
)
