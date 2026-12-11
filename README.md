# Sensor-Control-Data-Gathering

These containers run on the drone's Raspberry Pi 5. They connect the Pixhawk, the OAK-D Pro camera and the Velodyne Puck LITE LiDAR to ROS 2, so the [Autonomous-Systems](https://github.com/LiDRON7/Autonomous-Systems) code can read them and fly the drone.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/architecture/connections-dark.png">
  <img alt="Power, data and radio connections on both drones and the ground station" src="docs/architecture/connections-light.png">
</picture>

## Start it

On the Pi, with Autonomous-Systems cloned next to this repo:

```bash
docker compose up -d --build px4-agent oak-d mavlink-router qgc-command-bridge   # Huntsman: add velodyne
```

Every container restarts by itself when the Pi boots, so you only run this after a code change. To check that PX4 and the camera are publishing:

```bash
docker exec oak-d bash -lc "source /opt/ros/jazzy/setup.bash && ros2 topic list | grep -E 'fmu|oakd'"
```

You should see `/fmu/out/vehicle_status` and `/oakd/depth/points`, among others.

## What each container does

| Container | What it does |
| --- | --- |
| `px4-agent` | Connects PX4 (Pixhawk TELEM2) to ROS 2: `/fmu/out/*` and `/fmu/in/*` |
| `oak-d` | OAK-D Pro over USB: `/oakd/depth/image`, `/oakd/depth/points` and the video for QGC |
| `mavlink-router` | Shares the Pixhawk's USB MAVLink with QGC on the Pi's Wi-Fi and with the bridge |
| `qgc-command-bridge` | Turns QGC's Actions (Start, Pause, Abort) into autonomy commands and sends the replies back |
| `velodyne` | Puck LITE over Ethernet: `/velodyne_points` (Huntsman only) |
| `airborne-bridge` | Old radio bridge, off unless you start it with `--profile radio-bridge` |

The SiK radio plugs into Pixhawk TELEM1, so QGroundControl still reaches PX4 if the Pi is down.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/architecture/data-flow-dark.png">
  <img alt="Who talks to whom: sensors, the containers on the Pi, PX4, QGroundControl and the RTK base" src="docs/architecture/data-flow-light.png">
</picture>

## The camera is mounted upside down

Both drones carry the OAK-D upside down so the cable clears the frame. The `oak-d` container turns the depth and the video 180 degrees before publishing.

<img src="docs/img/oak-upside-down-before.png" width="400" alt="Depth image before the fix: upside down"> <img src="docs/img/oak-upside-down-after.png" width="400" alt="Depth image after the fix: right side up">

On the drone, put a hand on the camera's left and check it shows up on the left of `/oakd/depth/image`.

## Power

The Pi runs off a Yahboom YB-MPP01 board (6 to 24 V in, 5 V / 5 A out over USB-C PD), so the OAK-D runs straight off the Pi's USB. Widow feeds the board from its 3S. Huntsman's 6S goes over the board's 24 V limit, so on Huntsman it hangs off the 12 V step-down.

## Tests

```bash
docker compose config --quiet
docker run --rm --entrypoint bash sensor-control-data-gathering-oak-d:latest -lc "source /opt/ros/jazzy/setup.bash && source /opt/oak-venv/bin/activate && source /opt/oak_ws/install/setup.bash && python -m pytest -p no:cacheprovider /opt/oak_ws/src/oak_d_ros2/test -q"
```

## More

- [docs/pi-setup.md](docs/pi-setup.md): set up a new Pi, wire it and check everything works
- [docs/connect-to-pi.md](docs/connect-to-pi.md): SSH into the drone's Pi, at the university or in the field
- [docs/pi-known-issues.md](docs/pi-known-issues.md): every problem we hit on the Pi and the fix
- [docs/topics.md](docs/topics.md): every topic, who sends it and who uses it
- [CONTAINERS-WALKTHROUGH.md](CONTAINERS-WALKTHROUGH.md): building, running and debugging each container
- [Telemetry-Communication](https://github.com/LiDRON7/Telemetry-Communication#set-up-the-ground-station): the ground station and the RTK base
