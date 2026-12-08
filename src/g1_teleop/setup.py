from setuptools import setup

setup(
    name='g1_teleop',
    version='0.1.0',
    packages=['g1_teleop'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/g1_teleop']),
        ('share/g1_teleop', ['package.xml', 'LICENSE']),
        ('share/g1_teleop/config', ['config/g1_teleop.yaml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='slopezb',
    maintainer_email='barajas@uji.es',
    description='Joystick feedforward for the G1 task-priority hand controller.',
    license='BSD-3-Clause',
    entry_points={'console_scripts': ['g1_teleop = g1_teleop.node:main']},
)
