from setuptools import setup

package_name = 'scout_rc_decoder'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='Scout RC transmitter state from CAN to sensor_msgs/Joy',
    license='MIT',
    entry_points={'console_scripts': ['rc_decoder = scout_rc_decoder.rc_decoder_node:main']},
)
