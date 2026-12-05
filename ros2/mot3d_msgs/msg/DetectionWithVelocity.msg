# One detector box plus the detector's own velocity estimate.
# vision_msgs/Detection3D has no velocity field, and the tracker uses it.

vision_msgs/Detection3D detection

# Ground-plane velocity in m/s, same frame as the box. Only x and y are used.
geometry_msgs/Vector3 velocity

# False when the detector gave no usable velocity (NaN in the source file).
bool velocity_valid
