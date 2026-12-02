from setuptools import find_packages, setup

package_name = 'fpv_body_velocity'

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
    maintainer='bogdan',
    maintainer_email='bogdan@todo.todo',
    description='Body-frame (forward/right) velocity for the FPV quad without GPS: IMU covariance prep for the EKF and body-frame velocity from the fused EKF odometry.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'altimeter_ekf_node = fpv_body_velocity.altimeter_ekf_node:main',
            'body_velocity_node = fpv_body_velocity.body_velocity_node:main',
            'imu_ekf_prep_node = fpv_body_velocity.imu_ekf_prep_node:main',
        ],
    },
)
