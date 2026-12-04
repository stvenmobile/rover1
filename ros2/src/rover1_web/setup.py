from glob import glob
from setuptools import setup

package_name = 'rover1_web'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/static', glob('static/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Steve',
    maintainer_email='steve@example.com',
    description='Web page for rover1: live camera, drive and camera tilt from a browser',
    license='MIT',
    entry_points={
        'console_scripts': [
            'web_teleop = rover1_web.server:main',
        ],
    },
)
