from setuptools import setup

package_name = 'bag_recorder'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ashiqulalamkhan95',
    maintainer_email='md.a.a.khan@ntnu.no',
    description='ROS2 package to record all available topics',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'record_all = bag_recorder.record_all_topics:main',
        ],
    },
)
