# 编写驱动心得
```bash
# 激活can接口
# ip link set：Linux 系统中配置网络接口的命令
# can0：目标 CAN 接口名称
# up：将接口从 “关闭（DOWN）” 状态切换为 “激活（UP）” 态；
# type can：指定接口为 CAN 总线（区别于以太网、WiFi 等）；
# bitrate 1000000：设置 CAN 总线波特率为 1000Kbit/s（1Mbps），需与电机 / 硬件匹配。
$ sudo ip link set can0 up type can bitrate 1000000

# 监听can0接口的所有CAN帧
$ candump can0  

# 发送ID=006，数据=0110000000010000的帧
$ cansend can0 006#0110000000010000  
```

# 控制电机
- 首先需要24V电源供电，并将can通信接在pc上
- 在终端激活can接口`sudo ip link set can0 up type can bitrate 1000000`
- 一共需要两个脚本`eyou_parameter.py`以及`test.py`
- 示例代码需要在`test.py`当中运行，其中封装好了一些功能函数，需要跑哪个就可以取消哪个的注释
- 若需要自己新写代码，则需要仿照`test.py`的方式进行驱动函数的引用

# 封装ros2接口
## 创建功能包
```bash
$ ros2 pkg create --build-type ament_cmake eyou_hardware_interface --dependencies rclcpp hardware_interface controller_manager pluginlib
```
## 下载ros2_control相关
```bash
$ sudo apt install -y build-essential cmake python3-dev python3-pip   libpython3-dev pybind11-dev
$ sudo apt install -y ros-humble-rclcpp ros-humble-hardware-interface   ros-humble-controller-manager ros-humble-ros2-control ros-humble-ros2-controllers   ros-humble-pluginlib
```

# 重力补偿实现
## 下载动力学库
```
pip install pin
```
## 一定要准备“上好的”urdf文件
- 手动测量每个电机的质量（电机最好用实心的，可以自己大致建模）。
- 手动测量每个link的质量，如果都用的铝合金的话其实可以只测某一个质量，算出质量密度之后自定义材质，应用到全部link上。
## 测试pinocchio计算的准确度
- 首先要确定你电机的力矩模式输出力矩是正确的，这里可以先给某个电机设置一定的力矩，然后用小电子秤测出机械臂某处受到的力是多少，最后根据 M = F · S 算出实际力矩，比较看看电机的力矩模式是否正确。
- 然后就可以先给机械臂摆一个固定的姿势，然后读取`eyou.get_current_angles([])`当前的各个关节角度，转换成弧度制后带入`compute_gravity.py`当中，计算出当前的理论补偿力矩值，最后尝试输出这个力矩`eyou.set_torques(motor_ids=[], torques=[])`,观察是否能保持住当前位姿。
- 如果测试成功，那就可以直接运行`gravity_while.py`启动重力补偿模式。

# moveit2
## 下载依赖
```bash
sudo apt update
sudo apt install ros-humble-moveit
sudo apt install ros-humble-moveit-resources-panda-moveit-config
```
## 配置
```bash
ros2 launch moveit_setup_assistant setup_assistant.launch.py
```
## 一些常见问题
- 一般配置出来的joint_limit里面的参数是int类型，得改成float类型
- moveit_controllers.yaml里面如果没有action_ns参数的话得自己添加
```yaml
# MoveIt uses this configuration for controller management

moveit_controller_manager: moveit_simple_controller_manager/MoveItSimpleControllerManager

moveit_simple_controller_manager:
  controller_names:
    - eyou_arm_controller

  eyou_arm_controller:
    type: FollowJointTrajectory
    action_ns: follow_joint_trajectory  # 得自己添加
    joints:
      - joint_1
      - joint_2
      - joint_3
      - joint_4
      - joint_5
      - joint_6
```


# 如何在电脑中制作本地python包
- 第一步：给目录加 `__init__.py`,让结构变成
```
/home/ycn/eyou_ws/src/scripts/
    ├── __init__.py
    └── eyou_parameter.py
```
- 第二步：把这个目录加入 PYTHONPATH
```bash
echo 'export PYTHONPATH=$PYTHONPATH:/home/ycn/eyou_ws/src/scripts' >> ~/.bashrc
source ~/.bashrc
```
- 第三步：验证
```
python3 -c "import eyou_parameter"
```
没报错就是成功了
不然你每次import函数库的时候都得`import eyou_control.eyou_parameter as eyou`

# 如何给自己的驱动封装成ros2话题
- 首先需要明确，好像只有c++功能包可以自定义消息类型，而py功能包不能自定义消息类型，因此我们可以创建两个功能包，一个用来创建话题的消息类型，一个用来写订阅话题的节点
- 以`eyou.set_online_angles(motor_ids=[2,3,4,5,6], speeds=[5,5,5,5,5], currents=[2000,2000,2000,2000,2000],
                           angles=[0,0,0,0,0], accs=[10,10,10,10,10], decs=[10,10,10,10,10])`为例

## 创建c++功能包
```bash
ros2 pkg create eyou_interfaces --build-type ament_cmake
```
```bash
cd eyou_interfaces
mkdir msg
```
```bash
gedit msg/SetOnlineAngles.msg
```
内容写
```
int32[] motor_ids       # 电机ID列表
float64[] speeds        # 运动速度
int32[] currents      # 目标电流列表
float64[] angles        # 目标角度列表
int32[] accs          # 加速度列表
int32[] decs          # 减速度列表
```
编辑 package.xml
加入消息依赖：
```xml
<buildtool_depend>ament_cmake</buildtool_depend>

<build_depend>rosidl_default_generators</build_depend>
<exec_depend>rosidl_default_runtime</exec_depend>

<member_of_group>rosidl_interface_packages</member_of_group>
```
编辑 CMakeLists.txt
加入：
```txt
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SetOnlineAngles.msg"
)

ament_export_dependencies(rosidl_default_runtime)
```
保存。

构建接口包：
```bash
colcon build --packages-select eyou_interfaces
source install/setup.bash
```
完成后你可以检查：
```bash
ros2 interface show eyou_interfaces/msg/SetOnlineAngles
```
能看到内容即成功。

## 创建python功能包
创建：
```bash
ros2 pkg create eyou_control --build-type ament_python --dependencies rclpy eyou_interfaces
```
结构如下：
```
eyou_control/
- eyou_control/
- - __init__.py
- - set_online_angles_node.py
- - 把你的python接口脚本也放在这里
- package.xml
- setup.py
```
写 Python 节点

编辑：`eyou_control/eyou_control/set_online_angles_node.py`
```py
import rclpy
from rclpy.node import Node

# 你的消息类型
from eyou_interfaces.msg import SetOnlineAngles

# 你的机械臂控制函数（示例）
import eyou_control.eyou_parameter as eyou    # 这里即使放在同一目录下，还是得从根目录下开始引用好像，这好像是ros2的一个潜规则吧


class SetOnlineAnglesNode(Node):
    def __init__(self):
        super().__init__('set_online_angles_node')

        self.subscription = self.create_subscription(
            SetOnlineAngles,
            'set_online_angles',
            self.callback,
            10
        )

        self.get_logger().info("Set Online Angles Node started.")

    def callback(self, msg: SetOnlineAngles):
        self.get_logger().info("Received SetOnlineAngles msg")

        # 调用你实际的 Python 控制函数
        # 示例：
        your_robot_driver.set_angles(
            motor_ids=msg.motor_ids,
            angles=msg.angles,
            speeds=msg.speeds,
            currents=msg.currents,
            accs=msg.accs,
            decs=msg.decs
        )


def main(args=None):
    rclpy.init(args=args)
    node = SetOnlineAnglesNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
```
修改 setup.py，让节点可执行
```py
entry_points={
    'console_scripts': [
        'set_online_angles_node = eyou_control.set_online_angles_node:main',
    ],
},
```
Python 包编译：
```bash
colcon build --packages-select eyou_control
source install/setup.bash
```
# ros2如何写launch文件
- 需要先新建一个launch文件夹
- 在文件夹里面写好.launch.py文件之后
- 确保setup.py里面有
```py
from glob import glob
      ...
      ...
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # 让 launch 文件安装到正确位置
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
      ...
      ...
```
- 确保package.xml文件里面有
```xml
  <exec_depend>launch</exec_depend>
  <exec_depend>launch_ros</exec_depend>
```

# 封装节点
## 位置驱动模式节点
ros2 run eyou_control eyou_position_mode
```
Eyou机械臂驱动节点
位置模式：
功能：同时实现
     位置控制订阅eyou/joint_position_commands
     状态发布eyou/joint_states
     使用单一CAN连接避免冲突
```
用以下命令控制
```bash
ros2 topic pub /eyou/joint_position_commands sensor_msgs/msg/JointState "{
  header: {
    stamp: {sec: 0, nanosec: 0},
    frame_id: ''
  },
  name: ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6'],
  position: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
  velocity: [],
  effort: []
}" -1
```

## 力矩驱动模式节点
ros2 run eyou_control eyou_torque_mode
```
Eyou机械臂驱动节点
力矩模式：
功能：同时实现
     力矩控制订阅eyou/joint_torque_commands
     状态发布eyou/joint_states
     使用单一CAN连接避免冲突
```

## 重力补偿节点
得先启动ros2 run eyou_control eyou_torque_mode
再启动ros2 run eyou_control gravity_comp_node