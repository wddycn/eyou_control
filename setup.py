from setuptools import find_packages, setup
from glob import glob

package_name = 'eyou_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # 让 launch 文件安装到正确位置
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ycn',
    maintainer_email='2422581995@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'set_online_angles_node = eyou_control.set_online_angles_node:main',
            'gravity_comp_node = eyou_control.gravity_comp_node:main',
            'get_angles_node = eyou_control.get_angles:main',   
            'eyou_states_publisher = eyou_control.eyou_states_publisher:main', 
            'eyou_position_subscription = eyou_control.eyou_position_subscription:main',
            'eyou_position_mode = eyou_control.eyou_position_mode:main',
            'eyou_torque_mode = eyou_control.eyou_torque_mode:main',
            'eyou_impedance_node = eyou_control.eyou_impedance_node:main',
            'eyou_torque_mode_test = eyou_control.eyou_torque_mode_test:main',
            'eyou_impedance_node_test = eyou_control.eyou_impedance_node_test:main',
            'save_rgbd_on_enter = eyou_control.save_rgbd_on_enter:main',
            'eyou_moveit_bringup = eyou_control.eyou_moveit_bringup:main',
        ],
    },
)
