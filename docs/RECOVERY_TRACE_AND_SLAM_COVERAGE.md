# Recovery trace and synthetic visual coverage

The headless strict flight run 50039337713 now confirms an outbound leg and
accepted arming, but the supervisor selected EMERGENCY_LAND, not direct RTL.
The combined headless run 50037731425 also selected emergency landing and
reported insufficient RGB-D features (13-17 versus the existing 20-feature
registration threshold), almost zero odometry displacement and no cloud.

The supervisor now returns the exact assessed destinations and scored
candidates for inspection, without additional Monte Carlo draws or policy
changes. ROS logs action transitions with SoC, distance, wind source, each
destination's estimated probability and lower bound, and scored feasibility.
The recorder retains the selected decision's energy and reserve fields.
This makes it possible to distinguish model infeasibility from score/reserve
gating; neither has yet been confirmed as the root cause of emergency landing.

The visual-only ground pattern originally extended to roughly 169 m north.
The revised synthetic scene adds intermediate-scale features near takeoff and
a continuation to 504 m north for the 450 m scenario. The original patterns
and camera parameters remain unchanged. No collision geometry, threshold,
arming rule or flight command is altered. The visual intervention is a
controlled synthetic experiment and may increase rendering cost. It does
not establish camera tracking, map accuracy, or SLAM-guided recovery.
