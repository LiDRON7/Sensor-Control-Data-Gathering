import os

# pymavlink picks its dialect on first import; the bridge and PX4 speak MAVLink 2, so set it before any test loads it
os.environ["MAVLINK20"] = "1"
