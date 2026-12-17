# Isolating flight and perception failures

The strict GUI run 50032228290 timed out with telemetry available and OFFBOARD,
but no outbound leg, direct-return decision, RTL or home disarm. The combined
flight/SLAM run 50032730289 also failed. These outputs do not establish which
startup prerequisite blocked flight.

The PR workflow now exercises strict native RTL without graphical capture.
The concurrent flight/SLAM workflow first exercises the same existing flight
and perception gates without desktop recording or RViz. Explicit workflow
dispatch retains the graphical capture after headless verification. Evidence
from the headless and graphical experiments is stored separately.

CI surfaces bounded excerpts of PX4, GCS, ROS and perception logs and battery
validity transitions; original artifacts remain available. No freshness,
preflight, arming, return-radius, airborne or SLAM thresholds have been
relaxed. Headless execution is a diagnostic intervention, not an established
fix. Successful concurrent SLAM observation would still not demonstrate
SLAM-guided recovery or synchronized pose accuracy.
