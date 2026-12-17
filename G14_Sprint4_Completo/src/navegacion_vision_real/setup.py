from setuptools import find_packages, setup

package_name = 'navegacion_vision_real'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='oscar',
    maintainer_email='omolsir@upv.edu.es',
    description='Deteccion ArUco con camara cenital USB y navegacion guiada por vision para el JetBot Pro real',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vision_navigation = navegacion_vision_real.vision_navigation:main',
        ],
    },
)
