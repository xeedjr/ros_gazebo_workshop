# A time-parameterized 3-D trajectory in the SLAM map frame, produced by the
# 3-D planner (Phase B) or a synthetic publisher (Phase A test utility) and
# consumed by the mavlink_cmd_node LOCAL_NED position executor.
#
# Convention (TRUE_3D_NAVIGATION_PLAN.md section 4.6):
#   - header.frame_id is "map"; header.stamp is the plan time (t = 0).
#   - x/y/z are map-frame positions in metres (z up; AGL semantics resolved
#     by the planner/nav_goal against the octree floor).
#   - time_sec[i] is the monotonic time offset (s) from header.stamp at which
#     sample i is reached. The executor interpolates at (now - header.stamp).
#   - vx/vy/vz are optional map-frame feed-forward velocities (empty in v1;
#     position-only setpoints). Kept for the Phase A feed-forward experiment.

std_msgs/Header header        # frame_id: map; stamp = plan time (t = 0)
float64[] time_sec            # monotonic, relative to header.stamp
float64[] x                   # map frame, metres
float64[] y                   # map frame, metres
float64[] z                   # map frame, metres (altitude convention: plan 4.6)
float64[] vx                  # optional feed-forward (empty in v1)
float64[] vy
float64[] vz
float64 max_vel               # profile velocity limit used (informational)
string planner                # e.g. "synthetic" / "ompl-informed-rrtstar"
