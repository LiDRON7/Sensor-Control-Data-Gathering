# Ground station

The ground laptop runs QGroundControl and has two things on USB: the ground SiK radio and the Tersus PRECIS RTK base. The drone's SiK radio is on Pixhawk TELEM1, so QGroundControl talks to PX4 straight over the radio and the link keeps working even if the Pi crashes. Video and the Wi-Fi link are in the [QGC operator guide](https://github.com/LiDRON7/Autonomous-Systems/blob/main/docs/qgc-operator-guide.md).

## Set it up

1. Plug the 500 mW SiK radio into the laptop and open QGroundControl. It finds the drone on its own at 57600 baud.
2. Set up the Tersus base on its tripod with a clear view of the sky. Connect the antenna before you turn it on (the note in the case says so too).
3. Plug the base into the laptop. In QGroundControl go to Application Settings, RTK, and pick the base's serial port. QGroundControl sends the RTCM corrections up the SiK link, and PX4 passes them to the H-RTK F9P on the drone.
4. Wait for "RTK fixed" in the GPS status before an autonomous flight.

We haven't tested RTK with the Tersus yet. QGroundControl's RTK list names u-blox, Trimble and Septentrio bases, so if the Tersus doesn't show up, run an NTRIP caster on the laptop and point QGroundControl at that.

## Security

Telemetry has no authentication. Anyone with a SiK radio on our net ID could send commands to the drone. The fix is MAVLink 2 signing in PX4 and QGroundControl, which nobody has set up yet.
