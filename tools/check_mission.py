import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "fakes"))
sys.path.insert(0, os.path.join(HERE, "..", "src", "uav_delivery", "scripts"))

CAM_MARGIN = 0.9
CAM_MIN_Z = 0.6
DRONE_MARGIN = 0.4

shots = []


class RecordedPopen:
    def __init__(self, args, **kwargs):
        shots.append(args[2])


subprocess.Popen = RecordedPopen

import rospy
import mission

mode = {"kind": None, "offset": None, "fixed": None}
violations = []
original_issue = mission.issue
original_put = mission.put


def issue(follow, target, az, el, dist):
    cam, _ = mission.look_pose(target, az, el, dist)
    if follow == "uav":
        mode["kind"] = "follow"
        mode["offset"] = tuple(cam[i] - target[i] for i in range(3))
    else:
        mode["kind"] = "fixed"
        mode["fixed"] = cam
    original_issue(follow, target, az, el, dist)


def put(name, x, y, z):
    original_put(name, x, y, z)
    if name != "uav" or mode["kind"] is None:
        return
    drone = (x, y, z)
    if mode["kind"] == "follow":
        cam = tuple(drone[i] + mode["offset"][i] for i in range(3))
    else:
        cam = mode["fixed"]
    if mission.inside(cam, CAM_MARGIN) or cam[2] < CAM_MIN_Z:
        violations.append(("camera inside obstacle", cam))
    if not mission.clear_view(cam, drone):
        violations.append(("line of sight blocked", cam, drone))
    if mission.inside(drone, DRONE_MARGIN):
        violations.append(("drone inside obstacle", drone))


mission.issue = issue
mission.put = put
mission.main()

final = {}
for name, x, y, z in rospy.LOG:
    final[name] = (round(x, 2), round(y, 2), round(z, 2))

print("camera cuts: %d" % len(shots))
print("violations: %d" % len(violations))
for v in violations[:10]:
    print("  %s" % (v,))
for name in ("box1", "box2", "box3", "pickup"):
    print("final %-6s %s" % (name, final[name]))
sys.exit(1 if violations else 0)
