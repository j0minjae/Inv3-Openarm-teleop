# Inverse3 1kHz Bridge Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add configurable 1000 Hz publishing and timing diagnostics to the Inverse3 ROS 2 bridge without changing default behavior.

**Architecture:** Put publish-rate conversion in a small header-only helper so it can be unit tested without opening serial devices. Use that helper in `Inverse3Bridge` to create a microsecond wall timer. Add optional throttled timing logs around the blocking Inverse3 and VerseGrip calls.

**Tech Stack:** ROS 2 Humble, rclcpp, ament_cmake, ament_cmake_gtest, C++14.

---

### Task 1: Timing Conversion Test

**Files:**
- Create: `inverse3/include/inverse3/ros2_inverse_bridge/timing.hpp`
- Create: `inverse3/test/test_bridge_timing.cpp`
- Modify: `inverse3/CMakeLists.txt`
- Modify: `inverse3/package.xml`

- [ ] **Step 1: Write the failing test**

Add `test/test_bridge_timing.cpp` with checks that 100 Hz maps to 10000 us, 1000 Hz maps to 1000 us, fractional rates round to the nearest microsecond, and invalid rates fall back to the default 100 Hz period.

- [ ] **Step 2: Run test to verify it fails**

Run:

```bash
source /opt/ros/humble/setup.bash
cd /home/home/Project/Inverse3_ws
colcon build --packages-select inverse3 --cmake-args -DBUILD_TESTING=ON
```

Expected: build fails because `inverse3/ros2_inverse_bridge/timing.hpp` does not exist.

- [ ] **Step 3: Implement helper and test wiring**

Add `timing.hpp`, add `ament_cmake_gtest`, and register `test_bridge_timing`.

- [ ] **Step 4: Verify test passes**

Run:

```bash
source /opt/ros/humble/setup.bash
cd /home/home/Project/Inverse3_ws
colcon test --packages-select inverse3 --event-handlers console_direct+ --ctest-args -R test_bridge_timing --output-on-failure
```

Expected: `test_bridge_timing` passes.

### Task 2: Bridge Parameter and Diagnostics

**Files:**
- Modify: `inverse3/include/inverse3/ros2_inverse_bridge/ros2_inverse_bridge.hpp`
- Modify: `inverse3/src/ros2_bridge/ros2_inverse_bridge.cpp`

- [ ] **Step 1: Add parameters**

Declare `publish_rate_hz`, `debug.log_timing`, `debug.timing_log_period_ms`, and `debug.overrun_log_period_ms`.

- [ ] **Step 2: Use microsecond timer**

Use `period_from_publish_rate_hz()` to create the bridge timer. Log the requested rate and resolved period at startup.

- [ ] **Step 3: Add timing instrumentation**

Measure timer interval, Inverse3 call duration, VerseGrip call duration, total per-arm publish duration, and whole timer callback duration. Throttle normal timing logs and overrun warnings separately.

- [ ] **Step 4: Verify build**

Run:

```bash
source /opt/ros/humble/setup.bash
cd /home/home/Project/Inverse3_ws
colcon build --packages-select inverse3 --cmake-args -DBUILD_TESTING=ON
```

Expected: build exits 0.

### Task 3: Runtime Check Commands

**Files:**
- No source files.

- [ ] **Step 1: Launch bridge at 1 kHz**

Run:

```bash
ros2 run inverse3 inverse3_ros_bridge --ros-args \
  -p publish_rate_hz:=1000.0 \
  -p debug.log_timing:=true
```

- [ ] **Step 2: Launch real node at 1 kHz command generation**

Run:

```bash
ros2 run rci_openarm_controller real --ros-args \
  -p arm_side:=right \
  -p command_output:=forward_position \
  -p control_period_ms:=1
```

- [ ] **Step 3: Verify topic rates**

Run:

```bash
ros2 topic hz /rci_inverse3/right/tip_pose
ros2 topic hz /right_forward_position_controller/commands
ros2 topic hz /joint_states
```

Expected: bridge and command topics approach 1000 Hz if device calls fit inside 1 ms; `/joint_states` remains bounded by controller_manager `update_rate`.
