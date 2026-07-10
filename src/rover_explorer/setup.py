from setuptools import setup

package_name = 'rover_explorer'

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
    maintainer='nitin',
    maintainer_email='nitin@example.com',
    description='Random autonomous exploration node using Nav2',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'explore_node = rover_explorer.explore_node:main',
        ],
    },
)
