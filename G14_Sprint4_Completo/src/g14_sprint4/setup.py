from setuptools import setup

setup(
    name='g14_sprint4', version='1.0.0', packages=['g14_sprint4'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/g14_sprint4']),
        ('share/g14_sprint4', ['package.xml']),
        ('share/g14_sprint4/launch', ['launch/sprint4.launch.py']),
    ],
    install_requires=['setuptools'],
    maintainer='PRII3-G14', maintainer_email='g14@example.invalid',
    description='Launch común del Sprint 4 de PRII3-G14',
    license='Apache-2.0',
    entry_points={'console_scripts': ['camara_cenital = g14_sprint4.camara_cenital:main']},
)
