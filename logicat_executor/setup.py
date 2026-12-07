from setuptools import setup

package_name = 'logicat_executor'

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
    maintainer='LogiCat',
    maintainer_email='noreply@example.com',
    description='IK stand-in for the pick/place executors (/execute_pick, /execute_place)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': ['ik_executor = logicat_executor.ik_executor:main']},
)
