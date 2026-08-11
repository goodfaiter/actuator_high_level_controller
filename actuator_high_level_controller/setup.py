from setuptools import setup

package_name = 'actuator_high_level_controller'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Valentin Yuryev',
    maintainer_email='valentin.yuryev@gmail.com',
    description='Actuator high level controller package.',
    license='BSD3',
    entry_points={
        'console_scripts': [
                'actuator_high_level_controller = actuator_high_level_controller.actuator_high_level_controller:main',
        ],
    },
)
