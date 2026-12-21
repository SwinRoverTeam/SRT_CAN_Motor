TO Test:

Check trapazodal moves correctly set with the set_trapezoidal_position_limits since there is no velocity register just B2 which is for position mode.

# Read requests

[ ] req_status(): mode is 0 at power-on, and voltage, temperature and fault byte look right
[ ] req_position(): degrees correct, multi-turn signed, rotate by hand through zero in both directions
[ ] req_velocity(): sign and 0.01 rpm scaling correct
[ ] req_current(): zero at rest, signed under load
[ ] req_telemetry(): fields match the individual requests
[ ] req_torque_constant(): plausible value, and set_torq behaves sensibly if called before it

# Parameter setters (no motion)

[ ] set_max_position_velocity
[ ] set_max_q_current
[ ] set_velocity_accel
[ ] set_trapezoidal_position_limits
[ ] Each setter: echoed reply matches, read-back matches, mode stays 0
[ ] Invalid inputs (negative, NaN, infinity, zero, huge) return input_out_of_range and send nothing
[ ] Power cycle reverts values to defaults, so startup code sets them

# Motion

[ ] set_torq: current matches torque / Kt, sign correct, mode 2
[ ] set_velocity: reaches target, mode 3, ramp follows 0xB5
[ ] set_absolute_pos: lands on target, mode 4, speed follows 0xB2, current limit affects it
[ ] set_relative_pos: moves by exactly the delta
[ ] Second set_relative_pos mid-move: records whether it adds or replaces
[ ] set_trapezoidal_position: cruise speed matches 0xB2, ramps match 0xD0/0xD1, short moves are triangular
[ ] Switching between current, velocity and position modes without disabling in between

# Stop and faults

[ ] disable_output: motor goes free, mode 0, reply parses as 0xAE, next move command re-enables
[ ] rapid_stop: actively holds zero speed against a hand push
[ ] Latch: is_stop_latched() true after stop, all motion functions refuse while latched
[ ] Latch survives a failed send and a dropped reply
[ ] reset_stop_latch() restores motion
[ ] Latch behavior after an MCU reset or CAN drop noted
[ ] stop() returns unsupported and sends nothing
[ ] clear_errors: provoke a fault (e.g. low supply), confirm periodic 0xAE frames start and then stop after clearing
[ ] Move command accepted or rejected while a fault is still active noted

# Robustness

[ ] Dead bus or wrong address returns an error, not success
[ ] Bus-off recovery and cable pulled mid-move
[ ] Back-to-back requests: same-format replies (0xA2 vs 0xC1) not mixed up
[ ] Maximum sustainable request rate measured

# Optional

[ ] Add and test a 0xCD wrapper (comms timeout) as a drive-side fail-safe