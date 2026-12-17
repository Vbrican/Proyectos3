import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'navegacion_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='adrian',
    maintainer_email='adrian@upv.es',
    description='Deteccion ArUco con camara cenital (PBI 4.1) y navegacion guiada por vision (PBI 4.3)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'overhead_aruco_detector = navegacion_vision.overhead_aruco_detector:main',
            'vision_navigation = navegacion_vision.vision_navigation:main',
        ],
    },
)
