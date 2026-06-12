# [OpenArm-Inv3]
Teleoperation of OpenArm with Inverse3 & VerseGrip Stylus

## Overview
[Inverse3](https://docs.haply.co/docs/quick-start/)를 통해 [OpenArm](https://docs.openarm.dev/)의 teleoperation을 수행하는 패키지

## Dependencies
- ROS 2 Humble
- [Pinocchio](https://github.com/stack-of-tasks/pinocchio)
- MuJoCo

## Installation
### 1. 초기 빌드
```bash
mkdir -p ~/ros2_ws
cd ~/ros2_ws
git clone https://github.com/daumpark/OpenArm-Inv3.git
mv OpenArm-Inv3/ src/
colcon build --symlink-install
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```
### 2. Inverse3 & VerseGrip Stylus 시리얼 포트 설정
```bash
sudo gedit /etc/udev/rules.d/99-inverse3-haptic.rules
```
- 아래 내용 작성
```
SUBSYSTEM=="tty", ATTRS{idVendor}=="16c0", ATTRS{idProduct}=="0483", ATTRS{serial}=="16894910", MODE="0666", SYMLINK+="inverse3_right"

SUBSYSTEM=="tty", ATTRS{idVendor}=="2fe3", ATTRS{idProduct}=="0100", ATTRS{serial}=="548F7FD33638E628", MODE="0666", SYMLINK+="versegrip_right"

SUBSYSTEM=="tty", ATTRS{idVendor}=="16c0", ATTRS{idProduct}=="0483", ATTRS{serial}=="16895170", MODE="0666", SYMLINK+="inverse3_left"

SUBSYSTEM=="tty", ATTRS{idVendor}=="2fe3", ATTRS{idProduct}=="0100", ATTRS{serial}=="7B42902DBE133AE4", MODE="0666", SYMLINK+="versegrip_left"
```
- 저장하고 터미널에 아래 내용 입력
```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

## Usage
새 터미널에서 아래 환경을 먼저 설정한다.
```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
```

`/home/home/Project/Openarm_ws` 등 다른 워크스페이스에도 `rci_openarm_controller`가 있으면
패키지 이름이 충돌할 수 있다. 실행 전에 아래 명령으로 이 워크스페이스의 패키지가 선택되는지 확인한다.
```bash
ros2 pkg prefix rci_openarm_controller
ros2 pkg executables rci_openarm_controller
```
정상 출력에는 현재 워크스페이스의 `install/rci_openarm_controller` 경로와
`rci_openarm_controller real` 실행 파일이 포함되어야 한다.

### 1. MuJoCo
```bash
cd ~/ros2_ws/src
python3 /home/home/Project/Inverse3_ws/src/OpenArm-Inv3/mujoco_launch.py
```
### 2. OpenArm controller Sim
```bash
ros2 run rci_openarm_controller main
```

### 3. OpenArm real hardware bringup
# 1. motor up
openarm-can-configure-socketcan can0 -fd -b 1000000 -d 5000000
ip link set can0 down
sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can0 up
openarm-can-configure-socketcan can1 -fd -b 1000000 -d 5000000
ip link set can1 down
sudo ip link set can1 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can1 up

# check
ip -details link show can0
ip -details link show can1

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py \
  use_fake_hardware:=false \
  right_can_interface:=can0 \
  left_can_interface:=can1 \
  arm_type:=v10
```
### 4. OpenArm controller Real
`rci_openarm_controller/src/real/real.cpp`는 `real` 실행 파일로 빌드/설치된다.
```bash
ros2 run rci_openarm_controller real --ros-args \
  -p arm_side:=right \
  -p command_output:=forward_position \
  --params-file /home/home/Project/Inverse3_ws/install/rci_openarm_controller/share/rci_openarm_controller/config/real_gripper.yaml
```

`No executable found`가 나오면 다른 워크스페이스의 같은 이름 패키지가 먼저 잡힌 것이다.
새 터미널에서 Openarm_ws를 source하지 않은 상태로 이 워크스페이스의 `install/local_setup.bash`를 다시 source하고,
`ros2 pkg prefix rci_openarm_controller`가 현재 워크스페이스를 가리키는지 확인한다.

### 5. Inverse3 ROS2 bridge node
```bash
ros2 run inverse3 inverse3_ros_bridge
```

- 버튼이 화면을 향하게하고 볼 커넥터가 바닥을 향하도록 calibration

### 6. Teleop clutch
```bash
ros2 topic pub --once /rci_teleop/enable std_msgs/msg/Bool "{data: true}"
```

## Real.cpp Test
```bash
colcon build --packages-up-to rci_openarm_controller --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select rci_openarm_controller --event-handlers console_direct+ --ctest-args -R 'test_safety_filter|test_openarm_real_node|test_openarm_real_integration'
```

## License
This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## Contact
Maintainer: Daum Park (doumpork@khu.ac.kr)  
Lab: [RCI Lab @ Kyung Hee University](https://rcilab.khu.ac.kr)
