#!/usr/bin/env python
import rospy
from gazebo_msgs.srv import SetModelState
from gazebo_msgs.msg import ModelState
from tf.transformations import quaternion_from_euler

def move_model(model_name, x, y, z):
    rospy.wait_for_service('/gazebo/set_model_state')
    try:
        set_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        state = ModelState()
        state.model_name = model_name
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
        rospy.logerr("Failed to move {}: {}".format(model_name, e))

def drive_truck_with_uav_attached():
    rospy.init_node('truck_with_uav_attached')

    truck_start = (2, 0)
    truck_end = (60, 0)
    truck_z = 0.01
    uav_offset_z = 2.0  # UAV is mounted 1.5 m above the truck
    steps = 150

    for i in range(steps + 1):
        ratio = float(i) / steps
        x = truck_start[0] + ratio * (truck_end[0] - truck_start[0])
        y = truck_start[1] + ratio * (truck_end[1] - truck_start[1])

        move_model('pickup', x, y, truck_z)
        move_model('uav', x, y, truck_z + uav_offset_z)

        rospy.sleep(0.02)

if __name__ == '__main__':
    drive_truck_with_uav_attached()
