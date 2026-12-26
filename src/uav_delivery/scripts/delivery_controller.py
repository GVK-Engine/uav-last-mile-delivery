#!/usr/bin/env python
import rospy
from gazebo_msgs.srv import SetModelState
from gazebo_msgs.msg import ModelState
from tf.transformations import quaternion_from_euler
import time

def move_model(name, x, y, z):
    rospy.wait_for_service('/gazebo/set_model_state')
    try:
        set_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        state = ModelState()
        state.model_name = name
        state.pose.position.x = x
        state.pose.position.y = y
        state.pose.position.z = z
        q = quaternion_from_euler(0, 0, 0)
        state.pose.orientation.x = q[0]
        state.pose.orientation.y = q[1]
        state.pose.orientation.z = q[2]
        state.pose.orientation.w = q[3]
        state.twist.linear.x = 0
        state.twist.linear.y = 0
        state.twist.linear.z = 0
        state.twist.angular.x = 0
        state.twist.angular.y = 0
        state.twist.angular.z = 0
        set_state(state)
    except rospy.ServiceException as e:
        rospy.logerr("Failed to move {}: {}".format(name, e))

def fake_attach_and_deliver(box_name, pickup, drop):
    steps = 50
    z_pick = 0.5
    z_fly = 1.5
    z_offset = 0.55  # closer gap: almost touching

    for i in range(steps + 1):
        ratio = float(i) / steps
        x = pickup[0] + ratio * (drop[0] - pickup[0])
        y = pickup[1] + ratio * (drop[1] - pickup[1])
        z = z_fly
        move_model('uav', x, y, z)
        move_model(box_name, x, y, z - z_offset)
        rospy.sleep(0.05)

    move_model(box_name, drop[0], drop[1], z_pick)
    rospy.sleep(1)

if __name__ == '__main__':
    rospy.init_node('delivery')

    boxes = [
        ("box1", (0.8, 0.35, 1), (12, 6, 0)),
        ("box2", (0.8, 0.0 , 1), (30, -4, 0)),
        ("box3", (0.8, -0.35, 1), (44, 5, 0))
    ]

    move_model("uav", 2.4, 0, 5)
    for box_name, pickup, drop in boxes:
        fake_attach_and_deliver(box_name, pickup, drop)

    rospy.loginfo("delivery completed.")

    move_model("uav", 2.4, 0, 5)
