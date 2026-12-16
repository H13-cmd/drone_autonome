from setuptools import find_packages, setup

package_name = 'mission_guidance'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team',
    maintainer_email='team@drone.local',
    description='mission_guidance package',
    license='X',
    entry_points={
        'console_scripts': [
            'guidance_node = mission_guidance.guidance_node:main',
        ],
    },
)
