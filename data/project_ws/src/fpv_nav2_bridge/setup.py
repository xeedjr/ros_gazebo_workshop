from setuptools import find_packages, setup

package_name = 'fpv_nav2_bridge'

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
    description='Nav2 -> FPV control channel bridge',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fpv_nav2_bridge = fpv_nav2_bridge.fpv_nav2_bridge:main'
        ],
    },
)
