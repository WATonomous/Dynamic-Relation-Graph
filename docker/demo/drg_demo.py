#!/usr/bin/env python
"""Headless DRG demo driver.

Plays the role of localisation, perception and the mission planner around the
running env_model node, and checks that online observations change the
Dynamic Relation Graph (the local reference line env_model publishes on
/path_planning/ref_line):

 1. baseline   : route to (190, -1.75) on the right lane; ref line ends ~60 m ahead
 2. pedestrian : a tracked pedestrian crossing at x=30 becomes a PedRegElem on the
                 lanelets it conflicts with; ref line must stop ~10 m before it
 3. ped gone   : track stops, PedRegElem is pruned (dead after 5 s); ref line restored
 4. blockage   : occupancy grid fully blocks the next right-lane lanelet; lanelet gets
                 blocked_by_occupancy, routing graph is rebuilt, route changes lane
 5. stop sign  : a detected stop sign becomes a StopSignRegElem; ref line stops at
                 the end of the current lanelet (x = 49)

Results are written as JSON to $DEMO_OUT (or a temporary directory).
"""
from __future__ import print_function

import json
import os
import sys
import tempfile
import threading

import rospy
import tf2_ros
from common_msgs.msg import (Obstacle, TrackedObstacle, TrackedObstacleList,
                             TrackedObstacleState, TrafficSign, TrafficSignList)
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from path_planning_msgs.msg import DestinationList, ReferenceLine

EGO_X, EGO_Y = 5.0, -1.75
DEST = "190,-1.75"


class Demo(object):
    def __init__(self):
        self.lock = threading.Lock()
        self.ref = None
        self.ref_count = 0
        self.results = []
        self.odom_pub = rospy.Publisher("/navsat/odom", Odometry, queue_size=1)
        self.dest_pub = rospy.Publisher("/path_planning/destination_list", DestinationList,
                                        queue_size=1, latch=True)
        self.obs_pub = rospy.Publisher("/tracked_obstacles", TrackedObstacleList, queue_size=1)
        self.occ_pub = rospy.Publisher("/occupancy_map", OccupancyGrid, queue_size=1)
        self.sign_pub = rospy.Publisher("/tracked_signs", TrafficSignList, queue_size=1)
        rospy.Subscriber("/path_planning/ref_line", ReferenceLine, self.on_ref)
        self.tf_bc = tf2_ros.StaticTransformBroadcaster()
        t = TransformStamped()
        t.header.stamp = rospy.Time.now()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = EGO_X
        t.transform.translation.y = EGO_Y
        t.transform.rotation.w = 1.0
        self.tf_bc.sendTransform(t)
        rospy.Timer(rospy.Duration(0.1), self.pub_odom)

    def on_ref(self, msg):
        with self.lock:
            self.ref = msg
            self.ref_count += 1

    def pub_odom(self, _evt):
        o = Odometry()
        o.header.stamp = rospy.Time.now()
        o.header.frame_id = "odom"
        o.child_frame_id = "base_link"
        o.pose.pose.position.x = EGO_X
        o.pose.pose.position.y = EGO_Y
        o.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(o)

    def summary(self):
        with self.lock:
            ref = self.ref
        if ref is None or not ref.ref_line:
            return None
        pts = ref.ref_line
        ahead = [p for p in pts if p.x >= EGO_X]
        return {
            "n_points": len(pts),
            "start_x": round(pts[0].x, 2),
            "end_x": round(pts[-1].x, 2),
            "end_y": round(pts[-1].y, 2),
            "ahead_frac_left_lane": round(sum(1 for p in ahead if p.y > 0) / float(max(len(ahead), 1)), 3),
            "max_left_dev": round(ref.max_left_dev, 2),
            "max_right_dev": round(ref.max_right_dev, 2),
        }

    def wait_for(self, name, cond, timeout, tick=None):
        """Wait until cond(summary) holds; tick() is called every 0.2 s."""
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        s = None
        ok = False
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            if tick is not None:
                tick()
            s = self.summary()
            if s is not None and cond(s):
                ok = True
                break
            rospy.sleep(0.2)
        print("[demo] %-11s %s  ref=%s" % (name, "OK  " if ok else "FAIL", json.dumps(s)))
        sys.stdout.flush()
        self.results.append({"phase": name, "ok": ok, "ref_line": s})
        return ok

    # ---- simulated observations ----
    def send_dest(self):
        self.dest_pub.publish(DestinationList(destination_list=[DEST]))

    def ped_msg(self):
        now = rospy.Time.now()
        tob = TrackedObstacle()
        tob.header.stamp = now
        tob.header.frame_id = "odom"
        tob.obstacle.label = Obstacle.OBS_TP_PED
        tob.obstacle.object_id = 7
        tob.obstacle.pose.pose.position.x = 30.0
        tob.obstacle.pose.pose.position.y = -5.0
        for dt, y in ((-1.5, -6.5), (0.0, -5.0)):
            st = TrackedObstacleState()
            st.header.stamp = now + rospy.Duration(dt)
            st.pose.position.x = 30.0
            st.pose.position.y = y
            tob.observation_history.append(st)
        for k in range(8):  # walking +y across both lanes
            st = TrackedObstacleState()
            st.header.stamp = now + rospy.Duration(0.5 * k)
            st.pose.position.x = 30.0
            st.pose.position.y = -5.0 + 1.5 * k
            st.velocity.linear.y = 3.0
            tob.predicted_states.append(st)
        return TrackedObstacleList(tracked_obstacles=[tob])

    def occ_msg(self):
        g = OccupancyGrid()
        g.header.stamp = rospy.Time.now()
        g.header.frame_id = "odom"
        g.info.resolution = 0.5
        g.info.width = 10
        g.info.height = 10
        g.info.origin.position.x = 60.0
        g.info.origin.position.y = -4.5
        g.info.origin.orientation.w = 1.0
        g.data = [100] * 100
        return g

    def sign_msg(self):
        s = TrafficSign()
        s.header.stamp = rospy.Time.now()
        s.header.frame_id = "odom"
        s.traffic_sign_type = TrafficSign.TS_TP_STOP
        s.pose.position.x = 40.0
        s.pose.position.y = -5.5
        s.pose.orientation.w = 1.0
        s.id = 11
        return TrafficSignList(traffic_signs=[s])

    def run(self):
        rospy.loginfo("waiting for /lanelet_destination_service")
        rospy.wait_for_service("/lanelet_destination_service", timeout=120)
        rospy.sleep(2.0)
        ok = self.wait_for("baseline", lambda s: s["end_x"] > 60 and s["ahead_frac_left_lane"] == 0,
                           60, tick=self.send_dest)
        base_end = (self.summary() or {}).get("end_x", 65.0)
        ped = self.ped_msg

        ok &= self.wait_for("pedestrian", lambda s: s["end_x"] < 25,
                            15, tick=lambda: self.obs_pub.publish(ped()))
        ok &= self.wait_for("ped_gone", lambda s: abs(s["end_x"] - base_end) < 1.0, 20)
        ok &= self.wait_for("blockage", lambda s: s["ahead_frac_left_lane"] == 1.0 and s["end_x"] > 60,
                            20, tick=lambda: self.occ_pub.publish(self.occ_msg()))
        ok &= self.wait_for("stop_sign", lambda s: 45 < s["end_x"] <= 50,
                            20, tick=lambda: self.sign_pub.publish(self.sign_msg()))
        return ok


def main():
    rospy.init_node("drg_demo", disable_signals=True)
    out = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="drg_demo_")
    demo = Demo()
    ok = demo.run()
    path = os.path.join(out, "drg_demo_results.json")
    with open(path, "w") as f:
        json.dump({"pass": bool(ok), "ref_line_msgs": demo.ref_count, "phases": demo.results}, f, indent=2)
    print("[demo] results written to %s" % path)
    print("[demo] RESULT: %s (%d/%d phases OK)" % ("PASS" if ok else "FAIL",
                                                   sum(r["ok"] for r in demo.results), len(demo.results)))
    sys.stdout.flush()
    rospy.signal_shutdown("done")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
