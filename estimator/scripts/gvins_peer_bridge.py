#!/usr/bin/env python3

import math
import threading
from collections import deque

import rospy

from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import Vector3Stamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from gnss_comm.msg import GnssPVTSolnMsg

rospy.init_node("gvins_peer_bridge")

lock = threading.Lock()
accuracy = deque(maxlen=200)

stats = {
    "published": 0,
    "no_accuracy": 0,
    "invalid": 0
}

peer_pub = rospy.Publisher(
    "/ublox_driver_secondary/receiver_pvt",
    GnssPVTSolnMsg,
    queue_size=100
)

path_pub = {
    "n": rospy.Publisher(
        "/dual_visualization/agent_n",
        Path, queue_size=2, latch=True
    ),
    "m": rospy.Publisher(
        "/dual_visualization/agent_m",
        Path, queue_size=2, latch=True
    )
}

paths = {"n": Path(), "m": Path()}

origin = None
rotation = None

# PEER_STARTUP_GUARD_V1

startup_ready = False
startup_previous = None
startup_stable_since = None

STARTUP_STABLE_TIME = 1.0
STARTUP_MAX_SPEED = 15.0
STARTUP_MAX_DT = 0.5

stats["startup_held"] = 0
stats["startup_resets"] = 0



def lla_to_ecef(lat, lon, alt):

    lat = math.radians(lat)
    lon = math.radians(lon)

    a = 6378137.0
    e2 = 0.00669437999014

    radius = a / math.sqrt(
        1 - e2 * math.sin(lat)**2
    )

    return (
        (radius + alt) * math.cos(lat) * math.cos(lon),
        (radius + alt) * math.cos(lat) * math.sin(lon),
        (radius * (1-e2) + alt) * math.sin(lat)
    )

def valid_lla(msg):

    return (
        all(math.isfinite(v) for v in [
            msg.latitude,
            msg.longitude,
            msg.altitude
        ])
        and abs(msg.latitude) <= 90
        and abs(msg.longitude) <= 180
    )

def publish_path(msg, agent):

    global origin, rotation

    if not valid_lla(msg):
        return

    xyz = lla_to_ecef(
        msg.latitude,
        msg.longitude,
        msg.altitude
    )

    if origin is None:

        origin = xyz

        lat = math.radians(msg.latitude)
        lon = math.radians(msg.longitude)

        rotation = [
            [-math.sin(lon), math.cos(lon), 0],
            [-math.sin(lat)*math.cos(lon),
             -math.sin(lat)*math.sin(lon),
              math.cos(lat)],
            [math.cos(lat)*math.cos(lon),
             math.cos(lat)*math.sin(lon),
             math.sin(lat)]
        ]

        rospy.loginfo("COMMON_ENU_ORIGIN_CREATED")

    delta = [xyz[i] - origin[i] for i in range(3)]

    enu = [
        sum(rotation[i][j] * delta[j] for j in range(3))
        for i in range(3)
    ]

    pose = PoseStamped()
    pose.header.frame_id = "exp3_enu"
    pose.header.stamp = rospy.Time.now()

    pose.pose.position.x = enu[0]
    pose.pose.position.y = enu[1]
    pose.pose.position.z = enu[2]
    pose.pose.orientation.w = 1.0

    path = paths[agent]
    path.header = pose.header
    path.poses.append(pose)

    path_pub[agent].publish(path)


def startup_guard(msg):

    global startup_ready
    global startup_previous
    global startup_stable_since

    # Only check initial convergence.
    # Do not filter normal subsequent positions.
    if startup_ready:
        return True

    t = msg.header.stamp.to_sec()

    xyz = lla_to_ecef(
        msg.latitude,
        msg.longitude,
        msg.altitude
    )

    if startup_previous is None:

        startup_previous = (t, xyz)
        startup_stable_since = t

        return False

    old_t, old_xyz = startup_previous

    dt = t - old_t

    step = math.sqrt(
        sum(
            (xyz[i] - old_xyz[i])**2
            for i in range(3)
        )
    )

    startup_previous = (t, xyz)

    speed = step / dt if dt > 0 else float("inf")

    if (
        dt <= 0
        or dt > STARTUP_MAX_DT
        or speed > STARTUP_MAX_SPEED
    ):

        startup_stable_since = t

        stats["startup_resets"] += 1

        rospy.logwarn(
            "PEER_STARTUP_UNSTABLE "
            "dt=%.3fs step=%.3fm speed=%.3fm/s",
            dt, step, speed
        )

        return False

    stable_time = t - startup_stable_since

    if stable_time < STARTUP_STABLE_TIME:
        return False

    startup_ready = True

    rospy.loginfo(
        "PEER_STARTUP_STABLE "
        "stable_time=%.3fs gnss_time=%.3f",
        stable_time, t
    )

    return True


def accuracy_callback(msg):

    with lock:

        accuracy.append((
            msg.header.stamp.to_sec(),
            msg.vector.x,
            msg.vector.y
        ))

def agent_n_callback(msg):

    with lock:

        if not valid_lla(msg):
            stats["invalid"] += 1
            return


        if not startup_guard(msg):

            stats["startup_held"] += 1

            return

        publish_path(msg, "n")

        # Already GNSS time. Do not add 18 seconds again.
        gnss_time = msg.header.stamp.to_sec()

        candidates = [
            item for item in accuracy
            if 0 <= gnss_time - item[0] <= 1.0
        ]

        if not candidates:
            stats["no_accuracy"] += 1
            return

        _, h, v = max(candidates, key=lambda item: item[0])

        gps_seconds = gnss_time - 315964800

        week = int(gps_seconds // 604800)
        tow = gps_seconds - week * 604800

        # Compatibility container for the existing DD callback.
        # Its position comes exclusively from standalone GVINS.
        pvt = GnssPVTSolnMsg()

        pvt.time.week = week
        pvt.time.tow = tow

        pvt.latitude = msg.latitude
        pvt.longitude = msg.longitude
        pvt.altitude = msg.altitude

        pvt.h_acc = h
        pvt.v_acc = v

        # Compatibility validity flags, not receiver RTK status.
        pvt.valid_fix = True
        pvt.fix_type = 3

        peer_pub.publish(pvt)

        stats["published"] += 1

        rospy.loginfo_throttle(
            5.0,
            "PEER_SOURCE=STANDALONE_GVINS "
            "published=%d no_accuracy=%d "
            "gnss_time=%.3f hAcc=%.3f vAcc=%.3f",
            stats["published"],
            stats["no_accuracy"],
            gnss_time, h, v
        )

def agent_m_callback(msg):

    with lock:
        publish_path(msg, "m")

def shutdown():

    rospy.loginfo("BRIDGE_FINAL_STATS: %s", stats)

rospy.Subscriber(
    "/agent_n/receiver_accuracy",
    Vector3Stamped,
    accuracy_callback,
    queue_size=200
)

rospy.Subscriber(
    "/agent_n/gvins/gnss_fused_lla",
    NavSatFix,
    agent_n_callback,
    queue_size=100
)

rospy.Subscriber(
    "/gvins/gnss_fused_lla",
    NavSatFix,
    agent_m_callback,
    queue_size=100
)

rospy.on_shutdown(shutdown)

rospy.loginfo("GVINS_PEER_BRIDGE_READY")
rospy.spin()
