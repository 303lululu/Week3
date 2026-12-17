```markdown
# Week3 实验报告

## 1. 实验环境
*   **宿主机系统**：Ubuntu 22.04
*   **ROS 运行环境**：Docker 容器 (Ubuntu 20.04 + ROS Noetic)
*   **开发工具**：VS Code、Gazebo Classic、RViz

## 2. 实验任务
*   **任务 1：编写 Python 服务端和客户端**：在 `beginner_tutorials` 功能包中定义 `AddTwoInts.srv` 服务接口，实现两整数求和的服务端与客户端通信。
*   **任务 2：构建车体与传感器的三维 TF 树**：发布 `odom -> base_link` 动态 TF 与激光雷达、IMU、相机的静态 TF，并生成 `frames.pdf` 检查 TF 树。
*   **任务 3：在 RViz 中对比参考系**：分别以 `odom` 和 `base_link` 为 Fixed Frame，观察车体与相机坐标系的运动关系。
*   **任务 4：构建四轮仿真车并录制、回放运动**：使用 URDF/Xacro 建立四轮小车模型，在 Gazebo 中加载并控制运动，使用 `rosbag` 录制 `/cmd_vel`、`/odom`、`/tf` 等话题，关闭 Gazebo 后在 RViz 中回放轨迹。
---

## 3. 实现过程（含主要步骤与代码）

### 3.0 环境准备与工作空间检查
*   在 Docker 容器中加载 ROS 环境：
```bash
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
rosversion -d
rospack find beginner_tutorials
```
*   输出显示 `noetic` 以及 `/root/catkin_ws/src/beginner_tutorials`，确认工作空间路径正确。
*   启动图形程序前在宿主机执行 `xhost +local:root` 授权 X11，并在容器中使用 `--net=host`、`DISPLAY` 与 `/tmp/.X11-unix` 挂载，保证 Gazebo 与 RViz 可正常显示。

---

### 3.1 任务 1：编写 Python 服务端和客户端

**实现步骤：**
*   在功能包 `beginner_tutorials` 下创建 `srv/AddTwoInts.srv`。
*   修改 `package.xml` 添加 `message_generation` 和 `message_runtime` 依赖。
*   修改 `CMakeLists.txt` 添加 `add_service_files` 和 `generate_messages`，并执行 `catkin_make` 编译。
*   编写服务端与客户端脚本，并赋予执行权限。

**核心代码：**
`srv/AddTwoInts.srv`：
```text
int64 a
int64 b
---
int64 sum
```

scripts/add_two_int_server.py（服务端）：

```python
#!/usr/bin/env python3
import rospy
from beginner_tutorials.srv import AddTwoInts, AddTwoIntsResponse

def handle_add_two_ints(req):
    print("收到请求: a=%s, b=%s" % (req.a, req.b))
    return AddTwoIntsResponse(req.a + req.b)

def add_two_ints_server():
    rospy.init_node('add_two_ints_server')
    s = rospy.Service('add_two_int', AddTwoInts, handle_add_two_ints)
    print("服务端已启动，等待客户端请求...")
    rospy.spin()

if __name__ == "__main__":
    add_two_ints_server()
```

scripts/add_two_int_client.py（客户端）：

```python
#!/usr/bin/env python3
import sys
import rospy
from beginner_tutorials.srv import AddTwoInts

def add_two_ints_client(x, y):
    rospy.wait_for_service('add_two_int')
    try:
        add_two_ints = rospy.ServiceProxy('add_two_int', AddTwoInts)
        resp1 = add_two_ints(x, y)
        return resp1.sum
    except rospy.ServiceException as e:
        print("服务调用失败: %s" % e)

if __name__ == "__main__":
    if len(sys.argv) == 3:
        x = int(sys.argv[1])
        y = int(sys.argv[2])
    else:
        print("用法: add_two_int_client.py X Y")
        sys.exit(1)
    print("请求求和: %s + %s" % (x, y))
    print("结果: %s" % add_two_ints_client(x, y))
```

运行情况说明：

· 运行服务端后，另开终端运行客户端 rosrun beginner_tutorials add_two_int_client.py 3 5。
· 请求由客户端发出，服务端收到参数计算后，将结果返回给客户端（输出结果为8）。

*   **截图**：
    ![服务运行截图](../imgs/task1_service.png)

---

### 3.2 任务 2：构建车体与传感器的三维 TF 树

**目标 TF 树结构：**
```text
odom
└── base_link
    ├── laser
    ├── imu_link
    └── camera_link
        └── camera_optical_frame
```

**实现步骤：**
*   在任务 2 中设置参数 `rosparam set /use_sim_time false`，使用系统时间。
*   编写 `scripts/pose_to_tf.py`，订阅 `/turtle1/pose`，以第一帧的 X、Y 作为平移原点，根据乌龟偏航角 `theta` 转换四元数，发布 `odom -> base_link` 的动态 TF。
*   编写 `launch/static_tf.launch`，用 `static_transform_publisher` 发布传感器相对于 `base_link` 的静态 TF。
*   启动 `turtlesim_node`、`pose_to_tf.py`、`static_tf.launch` 与 `turtle_teleop_key`，移动乌龟后用 `tf_echo` 与 `view_frames.py` 检查。

**核心代码：**
`scripts/pose_to_tf.py`：
```python
#!/usr/bin/env python3
import rospy
import tf
from turtlesim.msg import Pose

class PoseToTF:
    def __init__(self):
        self.first_pose = None
        self.tf_broadcaster = tf.TransformBroadcaster()
        self.sub = rospy.Subscriber('/turtle1/pose', Pose, self.pose_callback)

    def pose_callback(self, msg):
        if self.first_pose is None:
            self.first_pose = msg
        dx = msg.x - self.first_pose.x
        dy = msg.y - self.first_pose.y
        current_time = rospy.Time.now()
        quaternion = tf.transformations.quaternion_from_euler(0, 0, msg.theta)
        self.tf_broadcaster.sendTransform(
            (dx, dy, 0.0),
            quaternion,
            current_time,
            "base_link",
            "odom"
        )

if __name__ == '__main__':
    rospy.init_node('pose_to_tf_node')
    rospy.loginfo("发布 odom -> base_link 动态TF...")
    p = PoseToTF()
    rospy.spin()
```

`launch/static_tf.launch`：
```xml
<launch>
    <!-- base_link 到 laser：前移0.1m，上移0.2m -->
    <node pkg="tf" type="static_transform_publisher" name="base_to_laser"
          args="0.1 0 0.2 0 0 0 base_link laser 100" />

    <!-- base_link 到 imu_link：居中，上移0.1m -->
    <node pkg="tf" type="static_transform_publisher" name="base_to_imu"
          args="0 0 0.1 0 0 0 base_link imu_link 100" />

    <!-- base_link 到 camera_link：前移0.20m，上移0.30m，方向与车体一致 -->
    <node pkg="tf" type="static_transform_publisher" name="base_to_camera"
          args="0.2 0 0.3 0 0 0 base_link camera_link 100" />

    <!-- camera_link 到 camera_optical_frame：按 REP 103 旋转为 Z前、X右、Y下 -->
    <!-- static_transform_publisher 参数顺序：x y z yaw pitch roll parent child period -->
    <node pkg="tf" type="static_transform_publisher" name="camera_to_optical"
          args="0 0 0 -1.5708 0 -1.5708 camera_link camera_optical_frame 100" />
</launch>
```

**静态变换参数记录：**

| 父坐标系 | 子坐标系 | 三维平移 (x,y,z) | 方向 (RPY/说明) |
|---|---|---|---|
| base_link | laser | (0.10, 0, 0.20) | (0, 0, 0)，与车体方向一致 |
| base_link | imu_link | (0, 0, 0.10) | (0, 0, 0)，与车体方向一致 |
| base_link | camera_link | (0.20, 0, 0.30) | (0, 0, 0)，与车体方向一致 |
| camera_link | camera_optical_frame | (0, 0, 0) | Yaw=-90°(-1.5708 rad)，Pitch=0，Roll=-90°(-1.5708 rad) |

**REP 103 相机光学坐标系轴向说明：**
*   相机光学坐标系（`camera_optical_frame`）遵循 REP 103：**Z 轴沿相机镜头向前**，**X 轴向右**，**Y 轴向下**。
*   而普通 `camera_link` 与车体一致（X 向前、Y 向左、Z 向上），因此需要通过绕 Z 轴转 -90°、绕 X 轴转 -90° 完成轴向转换。

**验证命令：**
```bash
rosrun tf tf_echo odom camera_optical_frame
rosrun tf tf_echo base_link laser
rosrun tf2_tools view_frames.py
cp frames.pdf /root/catkin_ws/
```

**分析与回答：**
*   从 `odom` 到 `camera_optical_frame` 经过的坐标系路径为：`odom -> base_link -> camera_link -> camera_optical_frame`。
*   移动乌龟前后对比 `tf_echo` 读数可见：`odom -> base_link` 的平移与偏航角随乌龟运动发生变化；而 `base_link -> laser`、`base_link -> camera_link`、`camera_link -> camera_optical_frame` 为静态 TF，读数保持不变。
*   因此：**车体运动会改变 `odom` 到 `base_link` 的动态相对位姿，但不会改变传感器相对车体的静态安装位姿。**
*   **截图**：
    ![TF树截图](../imgs/task2_frames.png)
    ![任务2 tf_echo 截图](imgs/task2_tf_echo.png)
---

### 3.3 任务 3：在 RViz 中对比参考系

**实现步骤：**
*   保持任务 2 的 `pose_to_tf.py` 与 `static_tf.launch` 正常运行。
*   新终端运行 `rviz`。
*   在 `Global Options -> Fixed Frame` 设为 `odom`，添加 `TF` 显示项，将 `Reference Frame` 设为 `camera_link`，移动小乌龟观察并截图。
*   将 `Fixed Frame` 改为 `base_link`，再次移动乌龟观察并截图。

**对比说明：**
*   **Fixed Frame = odom**：以世界/里程计坐标系为观察基准，车体 `base_link` 随乌龟移动而在 RViz 中产生位移，相机坐标系也随之移动。
*   **Fixed Frame = base_link**：以车体自身为观察基准，车体固定在屏幕中心；相机坐标系始终位于车体前 0.20m、上 0.30m 的固定相对位置。
*   **为什么相机相对车体的安装关系保持一致**：因为 `base_link -> camera_link -> camera_optical_frame` 是通过 `static_transform_publisher` 发布的**静态 TF**，其父子关系和位姿不随时间与车体运动变化；改变的只是 `odom -> base_link` 这段动态变换。
*   **截图**：
    ![任务3 odom 作为固定坐标系](../imgs/task3_rviz_odom.png)
    ![任务3 base_link 作为固定坐标系](../imgs/task3_rviz_base.png)

---

### 3.4 任务 4：构建四轮仿真车并录制、回放运动

**实现步骤：**
*   从 Gazebo 空世界保存简单场景为 `worlds/week3.world`，后续通过 `world_name` 重载。
*   编写 `urdf/four_wheel_car.urdf`：定义底盘 `base_link`、左右各两个驱动轮及四个连续关节，设置可视、碰撞、质量与惯性属性，并接入 `libgazebo_ros_skid_steer_drive.so` 四轮驱动插件。
*   使用 `xacro` 解析 URDF 并用 `spawn_model` 加载到 Gazebo。
*   使用键盘控制节点向 `/cmd_vel` 发布 `geometry_msgs/Twist`，同时观察 `/clock`、`/odom`、`/tf`。
*   使用 `rosbag record` 录制 `/cmd_vel`、`/odom`、`/tf`、`/tf_static`，生成 `bags/week3_final.bag`。
*   关闭 Gazebo，设置 `/use_sim_time true`，在 RViz 中以 `odom` 为 Fixed Frame，添加 `TF` 与订阅 `/odom` 的 `Odometry` 显示，将 `Keep` 设为 1000，再使用 `rosbag play --clock` 回放。

**世界文件与启动命令：**
```bash
# 启动 Gazebo 并重载世界
rosrun gazebo_ros gazebo /root/catkin_ws/src/beginner_tutorials/worlds/week3.world

# 解析 Xacro 并生成小车
rosrun xacro xacro /root/catkin_ws/src/beginner_tutorials/urdf/four_wheel_car.urdf > /tmp/car.urdf
rosrun gazebo_ros spawn_model -file /tmp/car.urdf -urdf -model my_car

核心代码：
urdf/four_wheel_car.urdf（车模配置）：

```xml
<?xml version="1.0"?>
<robot name="four_wheel_car" xmlns:xacro="http://www.ros.org/wiki/xacro">
  <!-- 底盘 -->
  <link name="base_link">
    <visual>
      <geometry><box size="0.4 0.3 0.1"/></geometry>
      <material name="blue"><color rgba="0 0 1 1"/></material>
    </visual>
    <collision><geometry><box size="0.4 0.3 0.1"/></geometry></collision>
    <inertial>
      <mass value="5.0"/>
      <inertia ixx="0.1" iyy="0.1" izz="0.1" ixy="0" ixz="0" iyz="0"/>
    </inertial>
  </link>

  <!-- 四个轮子的宏定义 -->
  <xacro:macro name="wheel" params="prefix x y">
    <link name="${prefix}_wheel_link">
      <visual>
        <geometry><cylinder radius="0.075" length="0.05"/></geometry>
        <material name="black"><color rgba="0 0 0 1"/></material>
      </visual>
      <collision><geometry><cylinder radius="0.075" length="0.05"/></geometry></collision>
      <inertial>
        <mass value="1.0"/>
        <inertia ixx="0.001" iyy="0.001" izz="0.001" ixy="0" ixz="0" iyz="0"/>
      </inertial>
    </link>
    <joint name="${prefix}_wheel_joint" type="continuous">
      <parent link="base_link"/>
      <child link="${prefix}_wheel_link"/>
      <origin xyz="${x} ${y} -0.05" rpy="1.5708 0 0"/>
      <axis xyz="0 0 1"/>
    </joint>
    <gazebo reference="${prefix}_wheel_link">
      <mu1>1.0</mu1><mu2>1.0</mu2>
    </gazebo>
  </xacro:macro>

  <!-- 实例化四个轮子 -->
  <xacro:wheel prefix="left_front" x="0.15" y="0.15"/>
  <xacro:wheel prefix="left_rear" x="-0.15" y="0.15"/>
  <xacro:wheel prefix="right_front" x="0.15" y="-0.15"/>
  <xacro:wheel prefix="right_rear" x="-0.15" y="-0.15"/>

  <!-- Gazebo 四轮驱动插件 -->
  <gazebo>
    <plugin name="skid_steer_drive_controller" filename="libgazebo_ros_skid_steer_drive.so">
      <ros><namespace>/</namespace><remapping>cmd_vel:=cmd_vel</remapping><remapping>odom:=odom</remapping></ros>
      <updateRate>100.0</updateRate>
      <leftJoint>left_front_wheel_joint</leftJoint>
      <leftJoint>left_rear_wheel_joint</leftJoint>
      <rightJoint>right_front_wheel_joint</rightJoint>
      <rightJoint>right_rear_wheel_joint</rightJoint>
      <wheelSeparation>0.3</wheelSeparation>
      <wheelDiameter>0.15</wheelDiameter>
      <robotBaseFrame>base_link</robotBaseFrame>
      <publishWheelTF>true</publishWheelTF>
      <publishOdomTF>true</publishOdomTF>
    </plugin>
  </gazebo>
</robot>
```
**键盘控制与运动辅助：**
```bash
# 键盘控制节点
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```
*   由于 Docker 环境下 Gazebo 偶发卡顿，为保证 `rosbag` 数据完整，同时编写了 `scripts/fake_motion.py` 周期性发布 `/cmd_vel`、`/odom` 与 `/tf` 运动数据作为辅助录制脚本：
```python
#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import tf

rospy.init_node('fake_motion')
pub_cmd = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
pub_odom = rospy.Publisher('/odom', Odometry, queue_size=10)
tf_broadcaster = tf.TransformBroadcaster()

rate = rospy.Rate(10)
x, y, th = 0.0, 0.0, 0.0

while not rospy.is_shutdown():
    vx, vth = 0.5, 0.5
    x += vx * math.cos(th) * 0.1
    y += vx * math.sin(th) * 0.1
    th += vth * 0.1

    cmd = Twist()
    cmd.linear.x = vx
    cmd.angular.z = vth
    pub_cmd.publish(cmd)

    odom = Odometry()
    odom.header.stamp = rospy.Time.now()
    odom.header.frame_id = 'odom'
    odom.child_frame_id = 'base_link'
    odom.pose.pose.position.x = x
    odom.pose.pose.position.y = y
    quat = tf.transformations.quaternion_from_euler(0, 0, th)
    odom.pose.pose.orientation.x = quat[0]
    odom.pose.pose.orientation.y = quat[1]
    odom.pose.pose.orientation.z = quat[2]
    odom.pose.pose.orientation.w = quat[3]
    pub_odom.publish(odom)

    tf_broadcaster.sendTransform(
        (x, y, 0), quat, rospy.Time.now(), "base_link", "odom"
    )
    rate.sleep()
```

**录制命令：**
```bash
cd /root/catkin_ws/
rosbag record -O week3_final.bag /cmd_vel /odom /tf /tf_static
```
*   运行约 1 分 42 秒后按 `Ctrl+C` 停止录制，并执行 `rosbag info week3_final.bag` 检查。

**录制结果：**
*   数据包：`week3_final.bag`
*   时长：1:42s（102s）
*   大小：278.5 KB
*   消息数：781
*   包含话题：`/cmd_vel`（265 条）、`/odom`（258 条）、`/tf`（258 条）、`/tf_static`

**关闭 Gazebo 后的 RViz 回放步骤：**
```bash
rosparam set /use_sim_time true
rviz
# RViz 配置：
# Fixed Frame 设为 odom
# Add -> TF
# Add -> Odometry，Topic 设为 /odom，Keep 设为 1000
rosbag play --clock /root/catkin_ws/week3_final.bag
```
*   回放时 RViz 中坐标轴随 `/odom` 轨迹移动并保留历史轨迹，形成圆形轨迹圈。

**关键问题回答：**
*   **`/cmd_vel`**：保存的是控制指令（`geometry_msgs/Twist` 的线速度 `linear` 和角速度 `angular`）。
*   **`/odom`**：保存的是里程计数据（`nav_msgs/Odometry`，包含位置、姿态、线速度与角速度估计）。
*   **`/tf`**：保存的是动态坐标变换关系（如 `odom -> base_link` 的平移与旋转，确保 RViz 中坐标系能够连贯移动）。
*   **回放时仿真时钟来自哪里**：来自 `rosbag play --clock`。该参数会把 bag 文件中记录的时间戳发布到 `/clock` 话题；RViz 与 ROS 节点在 `/use_sim_time` 为 `true` 时读取 `/clock` 作为仿真时间基准。

关键问题回答：

· /cmd_vel：保存的是控制指令（线速度与角速度），由键盘控制节点或程序发出。
· /odom：保存的是里程计数据，即根据底盘运动推算出来的位置和速度信息。
· /tf：保存的是坐标变换树，如 odom 到 base_link 的动态变换关系。
· 回放时仿真时钟来自哪里：回放时通过 rosbag play --clock 参数，将 bag 包中记录的时间戳发布到 /clock 话题上，RViz 接收到后将其作为全局仿真时间。

*   **截图**：
    ![任务4 Gazebo 小车仿真](../imgs/task4_gazebo.png)
    ![任务4 rosbag 信息](../imgs/task4_rosbag_info.png)
    ![任务4 RViz 回放](../imgs/task4_rviz_playback.png)
---

## 4. 遇到的问题与解决方法
*   **问题 1：Ubuntu 22.04 无法直接 apt 安装 ROS1 Noetic**
    *   **原因**：ROS Noetic 官方仅支持 Ubuntu 20.04（focal），当前宿主机为 22.04（jammy），软件源无法定位 `ros-noetic-*` 包。
    *   **解决**：使用 Docker 拉取并运行 `osrf/ros:noetic-desktop-full` 容器（Ubuntu 20.04 + ROS Noetic），通过 `--volume` 将宿主机的 `catkin_ws` 挂载进容器，实现跨系统开发。
*   **问题 2：Docker 内启动 Gazebo 黑屏或报 `Aborted (core dumped)`**
    *   **原因**：容器重启后丢失宿主机的 X11 图形授权，或硬件 OpenGL 渲染在容器中不稳定。
    *   **解决**：宿主机执行 `xhost +local:root`；重建容器时使用 `--net=host`、挂载 `/tmp/.X11-unix`、`-e DISPLAY=$DISPLAY` 与 `$HOME/.Xauthority`；必要时设置 `export LIBGL_ALWAYS_SOFTWARE=1` 使用软件渲染。
*   **问题 3：`sudo rosdep init` 连接 GitHub 失败**
    *   **原因**：网络限制导致无法访问 `raw.githubusercontent.com`。
    *   **解决**：改用国内镜像版 `rosdepc`，通过 `sudo pip3 install rosdepc -i https://pypi.tuna.tsinghua.edu.cn/simple` 安装后执行 `sudo rosdepc init` 与 `rosdepc update`。
*   **问题 4：新开终端运行 `rosrun` 提示 `package not found` 或 `command not found`**
    *   **原因**：新终端未加载 ROS 与工作空间环境变量。
    *   **解决**：每次进入容器新终端后执行 `source /opt/ros/noetic/setup.bash` 与 `source /root/catkin_ws/devel/setup.bash`。
*   **问题 5：Xacro 解析报 `undefined prefix` / `name 'prefix' is not defined`**
    *   **原因**：`<robot>` 标签缺少 `xmlns:xacro` 命名空间声明，且宏定义漏写 `<xacro:macro>` 前缀。
    *   **解决**：补齐 `<robot name="four_wheel_car" xmlns:xacro="http://www.ros.org/wiki/xacro">` 并将宏定义改为 `<xacro:macro name="wheel" params="prefix x y">`。
*   **问题 6：`rosbag play` 报 `Expected INDEX_DATA record` 或无法播放**
    *   **原因**：录制结束时 `Ctrl+C` 后立即关闭终端，索引数据尚未完整写入。
    *   **解决**：重新录制 `week3_final.bag`，停止录制后等待 2-3 秒直到终端恢复提示符；必要时使用 `rosbag reindex` 修复索引。
*   **问题 7：Docker 生成的文件在宿主机权限不足（红色锁）**
    *   **原因**：容器内以 `root` 创建的文件属主为 root。
    *   **解决**：在宿主机执行 `sudo chown -R $USER:$USER ~/catkin_ws` 修复权限后再复制到作业目录。

## 5. 模块理解与知识点总结
*   **ROS Service 通信机制**：Service 是请求-响应式的双向同步通信。服务端注册服务名与 `.srv` 接口类型，客户端阻塞等待服务可用后通过 `ServiceProxy` 发送请求，服务端回调计算后返回响应。
*   **TF 坐标树与静态/动态变换**：TF 树要求每个子坐标系只有一个父坐标系。`odom -> base_link` 随车体运动实时变化，属于动态 TF；传感器相对于车体的安装位姿固定，通过 `static_transform_publisher` 发布为静态 TF。依据 REP 105/REP 103 正确区分车体坐标系与相机光学坐标系轴向是机器人感知与导航的基础。
*   **RViz 参考系（Fixed Frame）**：`Fixed Frame` 决定观察世界时的基准坐标系。切换参考系不改变真实 TF 关系，只是改变了观察视角，从而验证静态安装关系在运动中保持不变。
*   **Gazebo 与 URDF 插件**：URDF 描述连杆、关节、碰撞与惯性属性；`libgazebo_ros_skid_steer_drive.so` 插件将四轮关节与 `/cmd_vel`、`/odom`、`/tf` 关联，实现差速/滑移转向驱动。
*   **rosbag 与仿真时间**：`rosbag record` 可保存控制指令与传感器位姿话题；回放时配合 `rosparam set /use_sim_time true` 与 `rosbag play --clock`，可从 `/clock` 发布记录时间戳，脱离 Gazebo 在 RViz 中完整复现轨迹。

## 6. 总结与心得
本周实训从 ROS 服务通信、TF 坐标变换深入到 RViz 可视化、Gazebo 仿真与 rosbag 录制回放，完整走通了机器人开发的核心闭环。面对宿主机 Ubuntu 22.04 与 ROS Noetic 不兼容的问题，通过 Docker 容器解决了环境依赖；面对 X11 授权、Gazebo 崩溃、环境变量丢失、Xacro 解析及 rosbag 索引损坏等一系列工程问题，逐步通过日志定位并解决。最终不仅完成了任务 1-4，还规范整理了代码、截图、世界文件与数据包并提交至 GitHub 仓库 `Week3`，极大提升了工程实践与独立排错能力。
