from setuptools import find_packages, setup

package_name = 'fpv_velocity_control'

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
    description='FPV velocity + position hold controller: MANUAL (RC pass-through) / HOLD (EKF body-frame velocity stabilisation) on /rc_input_corrected.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'velocity_control = fpv_velocity_control.velocity_control_node:main',
        ],
    },
)
