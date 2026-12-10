from glob import glob

from setuptools import setup

package_name = 'logicat_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LogiCat',
    maintainer_email='noreply@example.com',
    description='control_master: Pure Pursuit base control (TrackGoal) and arm / gripper control (ArmGoal)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['control_master = logicat_control.control_master:main']},
)
