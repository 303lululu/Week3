```markdown
# Week3 实验报告

## 1. 实验环境
*   **宿主机系统**：Ubuntu 22.04
*   **ROS 运行环境**：Docker 容器 (Ubuntu 20.04 + ROS Noetic)
*   **开发工具**：VS Code、Gazebo Classic、RViz

## 2. 实验任务
*   **编写 Python 服务端和客户端**：定义自定义服务接口，实现两整数求和。
*   **构建车体与传感器的三维 TF 树**：理解动态与静态坐标变换，生成 `frames.pdf`。
*   **在 RViz 中对比参考系**：验证 `Fixed Frame` 切换时，车体与相机安装关系的相对不变性。
*   **构建四轮仿真车并录制、回放运动**：使用 URDF 建立车模，在 Gazebo 中控制运动，录制 `rosbag` 并在 RViz 中纯回放轨迹。

---

## 3. 实现过程（含主要步骤与代码）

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

3.2 任务 2：构建车体与传感器的三维 TF 树

实现步骤：

· 编写 scripts/pose_to_tf.py 订阅 /turtle1/pose，以第一帧为原点发布 odom -> base_link 的动态 TF。
· 编写 launch/static_tf.launch 发布激光雷达、IMU 和相机的静态 TF，并按 REP 103 规范设置相机光学坐标系。
· 运行节点并移动小乌龟，使用 tf_echo 和 view_frames.py 检查。

核心代码：
scripts/pose_to_tf.py（动态 TF）：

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
        self.tf_broadcaster.sendTransform((dx, dy, 0.0), quaternion, current_time, "base_link", "odom")

if __name__ == '__main__':
    rospy.init_node('pose_to_tf_node')
    p = PoseToTF()
    rospy.spin()
```

launch/static_tf.launch（静态 TF）：

```xml
<launch>
    <!-- base_link 到 laser (前移0.1m，上移0.2m) -->
    <node pkg="tf" type="static_transform_publisher" name="base_to_laser" args="0.1 0 0.2 0 0 0 base_link laser 100" />
    
    <!-- base_link 到 imu_link (居中，上移0.1m) -->
    <node pkg="tf" type="static_transform_publisher" name="base_to_imu" args="0 0 0.1 0 0 0 base_link imu_link 100" />
    
    <!-- base_link 到 camera_link (前移0.20m，上移0.30m) -->
    <node pkg="tf" type="static_transform_publisher" name="base_to_camera" args="0.2 0 0.3 0 0 0 base_link camera_link 100" />
    
    <!-- camera_link 到 camera_optical_frame (按 REP 103 旋转轴) -->
    <node pkg="tf" type="static_transform_publisher" name="camera_to_optical" args="0 0 0 -1.5708 0 -1.5708 camera_link camera_optical_frame 100" />
</launch>
```

分析与说明：

· 根据 tf_echo 读数，从 odom 到 camera_optical_frame 经过了 odom -> base_link -> camera_link -> camera_optical_frame。
· 车体的运动（平移/旋转）会改变 odom 到 base_link 的动态位姿，但由于传感器与车体之间是静态发布的，车体运动不会改变传感器与车体的相对位姿（如相机安装的高度和朝向始终保持不变）。

*   **截图**：
    ![TF树截图](../imgs/task2_frames.png)
    ![任务2 tf_echo 截图](imgs/task2_tf_echo.png)
---

3.3 任务 3：在 RViz 中对比参考系

实现步骤：

· 保持任务2的TF节点运行，新终端打开 RViz。
· 添加 TF 显示项，将 Reference Frame 设置为 camera_link。
· 将 Fixed Frame 设为 odom，移动小乌龟，观察并截图。
· 将 Fixed Frame 改为 base_link，再次移动，观察并截图。

对比说明：

· Fixed Frame 设为 odom：以世界绝对坐标系为基准，能明显看到小乌龟（车体）和相机坐标系在屏幕上发生位移。
· Fixed Frame 设为 base_link：以车体本身为参考系，车体固定在屏幕中心不动，相机相对车体的位置（前0.2m，上0.3m）也相对静止。
· 结论：无论观察基准怎么换，因为 base_link 到 camera_link 的 TF 是静态发布的，相机相对于车体的安装关系始终保持一致，不随车体运动而改变。

*   **截图**：
    ![任务3 odom 作为固定坐标系](../imgs/task3_rviz_odom.png)
    ![任务3 base_link 作为固定坐标系](../imgs/task3_rviz_base.png)

---

3.4 任务 4：构建四轮仿真车并录制、回放运动

实现步骤：

· 编写 URDF 文件，定义底盘与四个驱动轮，配置 libgazebo_ros_skid_steer_drive.so 插件。
· 将车模加载到 Gazebo 中，开启仿真时间。
· 使用 rosbag record 录制 /cmd_vel、/odom、/tf 等话题。
· 关闭 Gazebo，设置 /use_sim_time 为 true，在 RViz 中回放数据包。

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

1. 遇到的问题与解决方法

· Docker 环境下启动 Gazebo 报错黑屏或 core dumped：
  · 原因：Docker 容器重启后丢失了宿主机的 X11 图形显示授权。
  · 解决：在宿主机执行 xhost +local:root 重新授权，并在启动容器时加上 --net=host 和 -e DISPLAY=$DISPLAY 等图形参数。
· 录制数据包后回放提示 Expected INDEX_DATA record：
  · 原因：结束 rosbag record 时，没有给程序留出写入索引文件的时间。
  · 解决：按下 Ctrl+C 停止录制后，静待 2-3 秒直到终端完全恢复提示符再关闭。如文件已损坏，使用 rosbag reindex week3.bag 修复。
· Gazebo 中小车不动：
  · 原因：Gazebo 底部的物理引擎处于暂停状态，导致仿真时间停滞。
  · 解决：点击 Gazebo 界面底部的 Play（播放）按钮，使仿真时间开始走动。

5. 总结与心得

本周实训深入探究了 ROS 的三维空间与仿真环境。通过服务通信理解了请求与响应的机制；通过构建 TF 树，深刻体会了动态变换（车体位姿）与静态变换（传感器安装）的区别；在 Gazebo 与 rosbag 的实战中，完整体验了“建模-仿真-录制-回放”的闭环流程。尽管在 Docker 环境下遇到了图形显示与进程卡死等棘手问题，但通过不断排查最终成功跑通，极大地提升了工程实践与排错能力。

```