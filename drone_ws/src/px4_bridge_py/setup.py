from setuptools import setup

package_name = 'px4_bridge_py'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    py_modules=[],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maintainer',
    maintainer_email='you@example.com',
    description='Python PX4 bridge using MAVSDK',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'px4_bridge_py = px4_bridge_py.px4_bridge_node:main',
            'px4_mission = px4_bridge_py.px4_mission:main'
        ],
    },
)
