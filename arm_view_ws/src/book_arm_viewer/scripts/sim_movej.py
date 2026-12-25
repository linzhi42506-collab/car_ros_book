#!/usr/bin/env python3
"""第二课：用 movej 操作 RViz 模型。此文件没有串口和硬件命令接口。"""

import math
import time
import xml.etree.ElementTree as ET

import rospy
from sensor_msgs.msg import JointState


class SimArm:
    # movej 的五个参数依次对应这五个手臂关节，夹爪另行学习。
    ARM_NAMES = [
        "joint_base_second",
        "joint_second_third",
        "joint_third_fourth",
        "joint_fourth_fifth",
        "joint_fifth_sixth",
    ]

    def __init__(self):
        root = ET.fromstring(rospy.get_param("/robot_description"))
        self.positions = {}
        self.limits = {}
        # 发布完整模型的可动关节，保持车轮、相机、夹爪等部件的 TF 完整。
        for joint in root.findall("joint"):
            if joint.get("type") == "fixed":
                continue
            name = joint.get("name")
            limit = joint.find("limit")
            bounds = (-math.inf, math.inf)
            if joint.get("type") != "continuous" and limit is not None:
                bounds = (float(limit.get("lower")), float(limit.get("upper")))
            self.limits[name] = bounds
            self.positions[name] = min(max(0.0, bounds[0]), bounds[1])
        for name in self.ARM_NAMES:
            if name not in self.positions:
                raise ValueError("模型缺少关节: " + name)
        self.publisher = rospy.Publisher("/joint_states", JointState, queue_size=1)
        self.rate = rospy.Rate(20)

    def publish(self):
        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        msg.name = list(self.positions)
        msg.position = [self.positions[name] for name in msg.name]
        self.publisher.publish(msg)

    def hold(self, seconds=None):
        start = time.monotonic()
        while not rospy.is_shutdown():
            if seconds is not None and time.monotonic() - start >= seconds:
                return
            self.publish()
            self.rate.sleep()

    def movej(self, degrees, duration=4.0):
        """模型专用：五个关节的目标角度（度），在 duration 秒内做线性插值。"""
        if len(degrees) != 5:
            raise ValueError("需要按顺序给出五个手臂关节的角度")
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("运动时间必须是正数")
        targets = [math.radians(value) for value in degrees]
        for name, value in zip(self.ARM_NAMES, targets):
            low, high = self.limits[name]
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError("目标超出模型限位: " + name)
        starts = [self.positions[name] for name in self.ARM_NAMES]
        start_time = time.monotonic()
        rospy.loginfo("仅模型 movej: %s 度，运动时间 %.1f 秒", degrees, duration)
        while not rospy.is_shutdown():
            fraction = min((time.monotonic() - start_time) / duration, 1.0)
            for name, begin, end in zip(self.ARM_NAMES, starts, targets):
                self.positions[name] = begin + fraction * (end - begin)
            self.publish()
            if fraction >= 1.0:
                return
            self.rate.sleep()


def main():
    rospy.init_node("book_sim_movej")
    arm = SimArm()
    rospy.loginfo("模型模式：3 秒后演示。只发布 /joint_states，不控制实物。")
    arm.hold(3.0)
    arm.movej([20, 0, 0, 0, 0], duration=4.0)
    arm.hold(2.0)
    arm.movej([0, 0, 0, 0, 0], duration=4.0)
    rospy.loginfo("演示结束，保持模型姿态。Ctrl+C 退出。")
    arm.hold()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
