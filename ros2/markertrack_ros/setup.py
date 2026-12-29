from setuptools import setup

package = 'markertrack_ros'

setup(
    name=package,
    version='1.0.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml', 'data/sample.jsonl']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='MarkerTrack',
    maintainer_email='you@example.com',
    description='Publishes robot and marker positions streamed by the MarkerTrack iPhone app.',
    license='MIT',
    entry_points={'console_scripts': [
        'bridge = markertrack_ros.bridge:main',
        'replay = markertrack_ros.replay:main',
    ]},
)
