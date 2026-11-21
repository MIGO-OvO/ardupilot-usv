# USV waypoint sampling

Set `FRAME_CLASS=2` for a boat. Place `MAV_CMD_NAV_SCRIPT_TIME` with `param1=1` after the sampling waypoint. AUTO approaches that waypoint as a stopping destination and can hand off to LOITER as it enters `LOIT_RADIUS`. The LOITER target is the waypoint. The companion start sequence begins after 3 continuous seconds within that radius at no more than 0.15 m/s and 0.08 rad/s yaw rate. The FCU heartbeat reports AUTO throughout an active sampling leg.

`param3=1..2048` sets the total deadline in whole seconds. `param3=0` uses the legacy `param2` deadline, defaulting to 255 seconds when both fields are zero. Other Lua command types keep their existing semantics.

`V2_EXTENSION 31021` carries the same-system exchange between autopilot component 1 and companion component 191. READY identifies the link on which the FCU can transmit START once. Each sample carries a 64-bit token, a sample ID and both waypoint indices. A matching DONE or explicit SKIP advances the mission. A confirmed failure may keep LOITER on the waypoint. Navigation loss, a missing companion or owner renewal, an unconfirmed start and a deadline expiry enter HOLD and cancel the corresponding attempt. Leaving AUTO cancels the attempt and keeps the selected mode. Terminal delivery is bounded.

Run `python3 -B tests/test_usv_sampling_safety.py` on Linux or WSL with g++. Then build Rover for SITL and Pixhawk6C. Run `python3 -B tests/check_usv_sitl_sampling.py --binary build/sitl/bin/ardurover` to exercise the sampling exchange on loopback, including completion, skip, deadlines, link loss and operator takeover.

Before water testing, update ArduRover together with the ROS bridge, trigger and pump nodes. On the bench verify a single detector start, cancellation, and confirmed stop for the corresponding attempt. On the water compare the logged hull position and outputs to the target. `LOIT_RADIUS`, `LOIT_SPEED_GAIN` and `LOIT_TYPE` govern the position correction. Confirm the settings with the vessel and expected current.
