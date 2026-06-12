# Inverse3 1kHz Bridge Timing Design

## Goal

Make the Inverse3 ROS 2 bridge configurable for a 1000 Hz experiment while keeping the current 100 Hz behavior as the default.

## Scope

The change applies to `inverse3_ros_bridge` only. The real OpenArm controller node already exposes `control_period_ms`, so the 1 kHz experiment will run it with `-p control_period_ms:=1` rather than changing its source code.

## Design

Add a `publish_rate_hz` parameter to `Inverse3Bridge`. The default is `100.0`, which preserves the current 10 ms timer. For a 1 kHz experiment, launch the bridge with `-p publish_rate_hz:=1000.0`, which maps to a 1000 us wall timer period.

Add timing diagnostics behind parameters so real hardware tests can prove whether the requested rate is actually maintained. Diagnostics report the measured timer interval, total per-arm publish time, Inverse3 call time, VerseGrip call time, and overruns where one publish cycle exceeds the configured period.

## Safety

This change only changes the bridge sampling/publish loop. It does not command the OpenArm motors directly. Hardware motion still passes through `rci_openarm_controller real`, teleop enable, safety filtering, and ros2_control.

## Verification

Build `inverse3` and run the new timing conversion test. On hardware, verify with:

```bash
ros2 topic hz /rci_inverse3/right/tip_pose
ros2 topic hz /right_forward_position_controller/commands
ros2 topic hz /joint_states
```

Expected 1 kHz experiment result is that the bridge and command topics approach 1000 Hz. If timing diagnostics report frequent overruns, the next design step is to split Inverse3 position sampling from VerseGrip orientation/status sampling.
