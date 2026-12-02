from setuptools import find_packages, setup

package_name = 'rc_receiver'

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
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rc_joy_node = rc_receiver.rc_joy_node:main',
            'rc_joy_tx12_node = rc_receiver.rc_joy_tx12_node:main',
            'rc_virtual_joy_node = rc_receiver.rc_virtual_joy_node:main'
        ],
    },
)
