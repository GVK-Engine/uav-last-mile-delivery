#!/usr/bin/env python
import os
import rospkg
import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose

def spawn_box(name, x, y, z):
    model_path = os.path.join(rospkg.RosPack().get_path('uav_delivery'), 'models', name, 'model.sdf')
    with open(model_path, 'r') as f:
        model_xml = f.read()
    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.position.z = z
    rospy.wait_for_service('/gazebo/spawn_sdf_model')
    try:
        spawn_model = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
        spawn_model(name, model_xml, "", pose, "world")
    except rospy.ServiceException as e:
        rospy.logerr("Spawn service call failed: {}".format(e))

if __name__ == '__main__':
    rospy.init_node('spawn_boxes')
    spawn_box("box1", -31.2, 0.35, 1)
    spawn_box("box2", -31.2, 0.0 , 1)
    spawn_box("box3", -31.2, -0.35, 1)


