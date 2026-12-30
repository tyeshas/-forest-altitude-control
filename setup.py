from setuptools import find_packages, setup

package_name = 'forest_altitude_control'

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
    maintainer='kimi',
    maintainer_email='kimi@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
   entry_points={
    'console_scripts': [
        'altitude_pid = forest_altitude_control.altitude_pid_node:main',
	'autonomous_navigation = forest_altitude_control.autonomous_navigation_node:main',
  	  ],
	},
)
