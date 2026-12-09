from glob import glob
from setuptools import setup

setup(
    name='turtle_estimation', version='0.1.0',
    packages=['turtle_estimation'],
    # Non-Python files to install, as (destination under install/, [source files]).
    data_files=[
        # Marker file that lets ROS 2 tools find the package (ament index).
        ('share/ament_index/resource_index/packages', ['resource/turtle_estimation']),
        ('share/turtle_estimation', ['package.xml']),
        # Launch and config files, found at run time via get_package_share_directory().
        ('share/turtle_estimation/launch', glob('launch/*.launch.py')),
        ('share/turtle_estimation/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'numpy'], zip_safe=True,
    maintainer='Corso SSR', maintainer_email='course@example.com',
    description='Kalman Filter and EKF with turtlesim (filters from estimation_core)', license='MIT',
    # Executables for `ros2 run turtle_estimation <name>`: name = module:function.
    entry_points={'console_scripts': [
        'sensors = turtle_estimation.sensors:main',
        'tracer = turtle_estimation.tracer:main',
        'figure_eight = turtle_estimation.figure_eight:main',
        'straight_line = turtle_estimation.straight_line:main',
        'plotter = turtle_estimation.plotter:main',
    ]},
)
