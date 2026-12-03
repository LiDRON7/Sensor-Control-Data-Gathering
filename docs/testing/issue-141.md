# QGroundControl Plan View destination — #141

Use stock QGroundControl with PX4 SITL, the #139 bridge and the matching
Autonomous-Systems `SetGpsDestination` interface. Rebuild `interfaces`, navigation
and the bridge together. QGC custom controls are provided by #140.

1. Connect QGC and run the ROS 2 autonomy stack and command bridge. Wait for
   a fresh idle mission state and PX4 global reference.
2. Open **Plan**, add at least two **Waypoint** items and place the final one
   at destination A. Include any takeoff item required by PX4. Click **Upload**
   and wait for completion. A saved file alone does not update PX4.
3. Before starting, move the final waypoint to destination B, change its altitude
   and upload again. Wait for completion; do not upload while Start is pending.
4. In a ROS 2 trace/debugger, observe `/autonomy/set_gps_destination` requests.
   Press the bridge **Start** control (USER_2, 31011, target component 192).
   Confirm the request contains B's latitude/longitude and
   `use_cruise_altitude=true`, followed by authorization, preflight and Start.
   Confirm the flight uses configured `cruise_altitude_m`, regardless of the plan
   altitude. Record the trace, QGC messages and actual destination/flight height.
5. After landing/disarming, change and upload the final waypoint again. Start
   must request this new destination, even if the number of items is unchanged.
6. Clear/upload an empty plan, then try Start. Confirm a `LIDRON_START:` reason
   and denied ACK, with no authorization/preflight/Start call. Repeat with a plan
   containing no Waypoint. Restore/upload a valid plan and retry.
7. Interrupt the MAVLink link during download. Confirm retries end with a clear
   rejection and no Start. Restore the link and retry. Also send Abort during a
   download and confirm late items cannot continue the interrupted Start.

Do not use **Fly View Go to location**: it ends the autonomous mission. Do not
use QGC's **Start Mission** slider: it starts PX4 Mission mode without autonomous
obstacle avoidance. Plan lines show the uploaded plan, not the avoidance route.
Only the final Waypoint is used; other mission actions are not executed by autonomy.
For a rejected plan, read QGC's message history, correct the plan/link/service,
finish the upload and retry Start. For an unconfirmed Start outcome, check actual
mission state and use Abort as described in the #139 contract.

## Recorded validation — December 1, 2026

Environment: stock QGC 5.0.8 on macOS, PX4 v1.15.0/Gazebo Harmonic,
ROS 2 Jazzy in Docker, Huntsman simulation with camera and LiDAR enabled.
Code: bridge `7dd3d95`, autonomy `9dab394`; all five ROS packages built together.
Regression results with real ROS modules: 130 bridge/protocol tests passed;
191 navigation tests passed, one skipped.

- QGC uploaded a plan, then changed and re-uploaded its final waypoint. Start
  downloaded the updated destination `(18.2114951, -67.1402837)`, not the earlier
  waypoint. The real destination service accepted it. A MAVLink test client sent
  this first Start: ACK 0, PREFLIGHT -> TAKEOFF, then Abort ACK 0.
- After landing/disarming, QGC edited the final waypoint to
  `(18.2110730, -67.1409007)` and altitude 90 m, preserving the three-item count.
  QGC's LiDRON Start downloaded that new position and received destination
  acceptance. A failing PX4 preflight returned ACK 2; QGC displayed both command
  denial and `LIDRON_START:PX4 preflight checks have not passed`. State stayed ABORT.
- After restarting the disarmed PX4 SITL process, preflight passed without
  changing safety checks. QGC's LiDRON Start again read the new destination,
  received ACK 0 and transitioned ABORT -> PREFLIGHT -> TAKEOFF. QGC Abort
  received ACK 0 and returned autonomy to ABORT.
- Both destination requests used `use_cruise_altitude=true`. Vertical setpoints
  were 5 m above the recorded takeoff position, ignoring plan altitudes of 75 m
  and 90 m. Flights were intentionally aborted; full route completion is #144.

Logging-only wrappers recorded actual MAVLink plan items, destination service
requests/responses and trajectory setpoints. No mission responses were mocked.
Docker required a UDP-only DDS profile for cross-container telemetry. Additional
negative transfer cases in steps 6–7 were covered by automated tests, not a live
fault-injection run. Physical hardware validation remains outside this SITL run.

References: [QGC Plan View](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/plan_view/plan_view.html),
[MAVLink mission download](https://mavlink.io/en/services/mission.html#download_mission).
