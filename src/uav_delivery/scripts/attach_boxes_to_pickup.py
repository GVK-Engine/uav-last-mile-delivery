#!/usr/bin/env python
import rospy
from gazebo_ros_link_attacher.srv import Attach, AttachRequest

def attach_box_to_truck(truck_model, truck_link, box_model, box_link):
    rospy.wait_for_service('/link_attacher_node/attach')
    try:
        attach_srv = rospy.ServiceProxy('/link_attacher_node/attach', Attach)
        req = AttachRequest()
        req.model_name_1 = truck_model
        req.link_name_1 = truck_link
        req.model_name_2 = box_model
        req.link_name_2 = box_link
        attach_srv.call(req)
        rospy.loginfo("✅ Attached {} to {}".format(box_model, truck_model))
    except rospy.ServiceException as e:
        rospy.logerr("Attach failed: {}".format(e))

if __name__ == '__main__':
    rospy.init_node('attach_boxes_to_truck')

    truck_model = "pickup"
    truck_link = "link"

    box_models = ["box1", "box2", "box3"]
    box_link = "link"

    rospy.sleep(2)  # Let all models spawn first

    for box_model in box_models:
        attach_box_to_truck(truck_model, truck_link, box_model, box_link)


