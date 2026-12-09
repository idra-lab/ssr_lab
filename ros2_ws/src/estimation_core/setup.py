from setuptools import setup

setup(
    name='estimation_core', version='0.1.0',
    packages=['estimation_core'],
    data_files=[
        # Marker file that lets ROS 2 tools find the package (ament index).
        ('share/ament_index/resource_index/packages', ['resource/estimation_core']),
        ('share/estimation_core', ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy'], zip_safe=True,
    maintainer='Corso SSR', maintainer_email='course@example.com',
    description='Kalman filter and EKF for a planar unicycle robot, with ROS 2 estimator nodes',
    license='MIT',
    # Executables for `ros2 run estimation_core <name>`: name = module:function.
    entry_points={'console_scripts': [
        'kf = estimation_core.estimator:main_kf',
        'ekf = estimation_core.estimator:main_ekf',
    ]},
)
