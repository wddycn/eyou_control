from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    get_angles_node = Node(
        package='eyou_control',
        executable='get_angles_node',  #这里是可执行文件的名字，即 setup.py 中定义的名字
        name='get_angles_node'         #节点名称，好像可以随便起
    )

    print_angles_node = Node(
        package='eyou_control',
        executable='set_online_angles_node',
        name='set_online_angles_node'
    )

    return LaunchDescription([
        get_angles_node,
        print_angles_node
    ])
