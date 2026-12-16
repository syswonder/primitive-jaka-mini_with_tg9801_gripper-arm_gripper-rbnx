# Measured gripper state, one message per acquisition round.
# Local copy: the deployed Robonix catalog does not ship the gripper IDL, and
# the provider must stay buildable from this checkout.
builtin_interfaces/Time stamp
bool opening_width_valid
float64 opening_width_m
uint8 grasp_state
uint8 motion_state
