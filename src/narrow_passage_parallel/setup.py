from setuptools import setup

package_name = 'narrow_passage_parallel'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/parallel_narrow_passage.launch.py',
            'launch/narrow_bridge.launch.py',
        ]),
        ('share/' + package_name + '/config', ['config/narrow_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='local experiment',
    maintainer_email='local@example.com',
    description='Parallel handoff for an isolated narrow-passage candidate.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'handoff_manager = narrow_passage_parallel.handoff_manager:main',
        'narrow_controller = narrow_passage_parallel.narrow_controller:main',
        'bridge = narrow_passage_parallel.narrow_passage_bridge:main',
    ]},
)
