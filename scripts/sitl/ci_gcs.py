"""Read-only local MAVLink ground-station heartbeat for isolated GitHub SITL.

No arm, flight mode, parameter writes or manual-control messages are sent.
The real PX4 commander still decides whether preflight checks pass.
"""

import os
import time


def run(connection, dialect):
    next_heartbeat = 0.0
    while True:
        now = time.monotonic()
        if now >= next_heartbeat:
            connection.mav.heartbeat_send(
                dialect.MAV_TYPE_GCS,
                dialect.MAV_AUTOPILOT_INVALID,
                0,
                0,
                dialect.MAV_STATE_ACTIVE,
            )
            next_heartbeat = now + 1.0
        message = connection.recv_match(blocking=True, timeout=0.2)
        if message is not None and message.get_type() in ("STATUSTEXT", "COMMAND_ACK"):
            print(message.to_dict(), flush=True)


def main():
    if os.environ.get("GITHUB_ACTIONS") != "true":
        raise RuntimeError("The heartbeat helper is for the isolated CI simulator only")
    from pymavlink import mavutil

    connection = mavutil.mavlink_connection(
        "udpin:127.0.0.1:14550", source_system=255, source_component=190
    )
    print("Waiting for PX4 on the local GCS UDP endpoint", flush=True)
    # Learn the actual UDP peer from its heartbeat before responding.
    vehicle = connection.wait_heartbeat(timeout=90)
    if vehicle is None or vehicle.get_srcSystem() != 1:
        raise RuntimeError("No expected local PX4 heartbeat")
    print("PX4 heartbeat received; maintaining local GCS link", flush=True)
    run(connection, mavutil.mavlink)


if __name__ == "__main__":
    main()
