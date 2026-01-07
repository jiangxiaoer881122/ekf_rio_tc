#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from sensor_msgs.msg import PointCloud, PointCloud2, PointField
import sensor_msgs.point_cloud2 as pc2

def get_channel_map(msg: PointCloud):
    """Return dict: channel_name -> list(values)."""
    ch = {}
    for c in msg.channels:
        ch[c.name] = c.values
    return ch

class PC1toPC2:
    def __init__(self):
        self.in_topic  = rospy.get_param("~in_topic",  "/radar_enhanced_pcl")
        self.out_topic = rospy.get_param("~out_topic", "/ekf_radar")
        self.force_frame_id = rospy.get_param("~force_frame_id", "")  # "" means keep original

        self.pub = rospy.Publisher(self.out_topic, PointCloud2, queue_size=5)
        self.sub = rospy.Subscriber(self.in_topic, PointCloud, self.cb, queue_size=5)

        rospy.loginfo(f"[pc1_to_pc2] Subscribe: {self.in_topic}")
        rospy.loginfo(f"[pc1_to_pc2] Publish:   {self.out_topic}")
        if self.force_frame_id:
            rospy.loginfo(f"[pc1_to_pc2] Force frame_id: {self.force_frame_id}")

        self.fields = [
            PointField(name="x",         offset=0,  datatype=PointField.FLOAT32, count=1),
            PointField(name="y",         offset=4,  datatype=PointField.FLOAT32, count=1),
            PointField(name="z",         offset=8,  datatype=PointField.FLOAT32, count=1),
            PointField(name="doppler",   offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=16, datatype=PointField.FLOAT32, count=1),
            PointField(name="range",     offset=20, datatype=PointField.FLOAT32, count=1),
        ]

    def cb(self, msg: PointCloud):
        n = len(msg.points)
        if n == 0:
            return

        ch = get_channel_map(msg)

        # These are the channel names you confirmed:
        # ['Doppler', 'Range', 'Power', 'Alpha', 'Beta']
        dop = ch.get("Doppler", None)
        ran = ch.get("Range", None)
        pwr = ch.get("Power", None)

        # Safety: if missing or length mismatch, fill zeros
        def safe_get(arr, i):
            if arr is None:
                return 0.0
            if i >= len(arr):
                return 0.0
            return float(arr[i])

        points_out = []
        for i, pt in enumerate(msg.points):
            x = float(pt.x)
            y = float(pt.y)
            z = float(pt.z)
            doppler   = safe_get(dop, i)
            intensity = safe_get(pwr, i)   # intensity <- Power
            r = safe_get(ran, i)           # range <- Range
            points_out.append((x, y, z, doppler, intensity, r))

        header = msg.header
        if self.force_frame_id:
            header.frame_id = self.force_frame_id

        cloud2 = pc2.create_cloud(header, self.fields, points_out)
        self.pub.publish(cloud2)

def main():
    rospy.init_node("pc1_to_pc2_xyzdir", anonymous=True)
    PC1toPC2()
    rospy.spin()

if __name__ == "__main__":
    main()
