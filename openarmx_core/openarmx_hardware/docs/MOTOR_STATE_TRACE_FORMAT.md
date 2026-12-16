# Motor state trace

The hardware interface publishes `~/motor_state_trace` as
`std_msgs/msg/Float64MultiArray` at 50 Hz. It is a diagnostic snapshot of the
latest state frame decoded by each arm motor; it does not change the control
path and is not an acknowledgement for a command frame.

The array layout is schema version 2:

```text
[schema, snapshot_sequence, ros_sec, ros_nsec,
  record_1, ..., record_7]
```

Each record has 17 values:

```text
[joint_id,
 rx_steady_sec, rx_steady_nsec, state_sequence,
 position_rad, velocity_rad_s, torque_Nm, temperature_C,
 can_id, raw0, raw1, raw2, raw3, raw4, raw5, raw6, raw7]
```

`rx_steady_sec/rx_steady_nsec` is captured immediately after a valid CAN
state frame is decoded, using the process monotonic clock. It is split into
two fields because a complete nanosecond timestamp cannot be represented
exactly by a ROS `Float64MultiArray`. Reconstruct it as
`rx_steady_sec * 1e9 + rx_steady_nsec` only in integer arithmetic.

`state_sequence` increments for every valid state frame received by that
motor. A repeated value in successive snapshots means no newer frame was
received. `raw0..raw7` are the original state payload bytes (zero padded when
the received payload is shorter than eight bytes). `can_id` is the received
extended CAN identifier before protocol decoding.

The ROS snapshot timestamp (`ros_sec/ros_nsec`) is the publication time and
uses the ROS clock. It is useful for transport-delay measurements, while the
per-motor monotonic receive timestamp is the reference for state freshness and
cross-motor alignment.

The existing `~/write_trace` topic remains a timing trace for the hardware
write cycle. It currently records logical write stages, not the raw encoded
TX payload. Therefore it can measure scheduling and CAN send duration, but a
future TX-payload audit must add a separate raw-frame capture at the CAN
socket boundary.
