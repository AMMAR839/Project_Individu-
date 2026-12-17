from glob import glob
from setuptools import find_packages, setup

setup(
    name='ev_autonomy', version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/ev_autonomy']),
        ('share/ev_autonomy', ['package.xml']),
        ('share/ev_autonomy/launch', glob('launch/*.py')),
        ('share/ev_autonomy/config', glob('config/*')),
        ('share/ev_autonomy/maps/dteti', glob('maps/dteti/*')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Ammar', maintainer_email='ammar@example.com',
    description='DTETI map assets and staged wheelchair navigation integration.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'prepare_dteti_map = ev_autonomy.map_assets:main',
        'prepare_gps_alignment = ev_autonomy.gps_alignment:main',
        'dteti_map_view = ev_autonomy.map_view:main',
        'navigation_cloud = ev_autonomy.navigation_cloud:main',
        'navigation_pose = ev_autonomy.navigation_pose:main',
        'gps_navigation = ev_autonomy.gps_navigation:main',
        'navigation_goal = ev_autonomy.navigation_goal:main',
        'sglc_goal_dialog = ev_autonomy.sglc_goal_dialog:main',
        'sglc_test_path = ev_autonomy.sglc_test_path:main',
    ]},
)
