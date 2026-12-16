# Hardware write trace

Each hardware parameter node publishes `~/write_trace` as a
`std_msgs/msg/Float64MultiArray` on a 20 ms non real time timer. `write()`
copies a fixed record to a ring buffer and does not print or allocate for the
trace. The topic is relative to the hardware parameter node, for example
`/openarmx_left_hardware_params/write_trace`.

Message layout:

```text
[schema_version, dropped_total, record_count, record_0 (11 values), ...]
```

Record fields, all monotonic `steady_clock` nanoseconds except where noted:

1. write sequence
2. result (`0` normal, `1` safety fault latched)
3. write entry
4. CAN mutex acquired
5-6. arm transmit begin/end
7-8. gripper transmit begin/end (zero when no gripper frame was sent)
9-10. `recv_all` begin/end
11. write exit

`dropped_total` is cumulative ring overflow and should remain zero. The
duration from arm transmit end to `recv_all` end includes the device feedback
wait; it is not an acknowledgement for a particular MIT frame.

## Paired hardware read/write trace

`~/control_cycle_trace` is a separate SensorDataQoS topic published on a 20 ms
non-control-thread timer. The existing write trace schema is unchanged.
Schema v1 is:

```text
[schema, dropped_total, record_count, record_1, ..., record_n]
record = [write_sequence, read_sequence, result,
          read_begin_steady_ns, read_end_steady_ns,
          write_begin_steady_ns, write_end_steady_ns, controller_period_ns]
```

Timestamps are monotonic nanoseconds, represented as doubles like write_trace;
individual nanosecond precision is lost after 2^53 ns of monotonic uptime.
Pair records by write_sequence with write_trace to inspect CAN stages.
The observed callback span is write_end - read_begin. The gap after read,
write_begin - read_end, includes controller-manager scheduling, other hardware
components, and controller update(); it is not an isolated update() duration.
Both hardware callbacks must run in the same synchronous controller-manager
loop. A repeated read sequence indicates an unpaired write and must not be
counted as a valid new control cycle. A zero read timestamp is also unpaired.
The fixed-capacity ring increments dropped_total on overflow instead of
blocking the control thread. This telemetry is not a hard RT guarantee.
