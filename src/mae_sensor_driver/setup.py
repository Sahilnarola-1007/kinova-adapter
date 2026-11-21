from setuptools import find_packages, setup

package_name = 'mae_sensor_driver'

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
    maintainer='sahil',
    maintainer_email='60265207+Sahilnarola-1007@users.noreply.github.com',
    description=('ROS 2 lifecycle driver for the MAE SensuReal F/T sensor. '
                 'Reads the sensor over UDP and publishes the wrench on '
                 '/wrench_raw (geometry_msgs/WrenchStamped), with a tare '
                 'service. No filtering or gravity compensation.'),
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mae_sensor_node = mae_sensor_driver.mae_sensor_node:main',
        ],
    },
)
