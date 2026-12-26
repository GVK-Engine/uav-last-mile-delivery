#!/usr/bin/env python
import math
import subprocess
import rospy
from geometry_msgs.msg import Pose
from gazebo_msgs.srv import SpawnModel
from gazebo_msgs.msg import ModelState

TRUCK_START = -30.0
TRUCK_STOP = 2.0
BOX_REST_Z = 0.7195
CARRY_GAP = 0.38
DT = 0.025
SPEED = 2.4
ROOF = (0.02, 0.0, 1.80)
SLOTS = {"box1": (-1.5, 0.35), "box2": (-1.5, 0.0), "box3": (-1.5, -0.35)}
JOBS = [("box1", (9.0, 4.0), -55), ("box2", (31.5, -4.0), 125), ("box3", (40.7, 4.0), -55)]
FLY_Z = 3.4
BOX_GROUND_Z = -0.1
GROUND_DRONE_Z = BOX_GROUND_Z + CARRY_GAP
APPROACH = 5.0
RIG = "camrig"
TOPIC = "/gazebo/outdoor/user_camera/joy_pose"
RIG_SDF = ("<sdf version='1.6'><model name='camrig'><static>true</static>"
           "<link name='l'><visual name='v'><geometry><box><size>0.02 0.02 0.02"
           "</size></box></geometry><transparency>1</transparency></visual>"
           "</link></model></sdf>")
OBST = [
    (3.36, 19.85, 4.9, 17.8, 7.7),
    (24.85, 37.56, -15.4, -4.9, 7.2),
    (36.92, 50.10, 4.9, 11.34, 9.2),
    (52.82, 82.81, 4.71, 25.29, 9.0),
    (87.92, 101.10, 4.9, 11.34, 9.2),
]
ARC = [0, 20, -20, 40, -40, 60, -60, 80, -80, 100, -100, 120, -120, 140, -140, 160, -160, 180]

PROPS = [("prop0", 0.295, -0.290), ("prop1", -0.295, 0.290), ("prop2", 0.295, 0.290), ("prop3", -0.295, -0.290)]
PROP_Z = 0.370
SPIN_STEP = 55.0
spin = [0.0]
spinning = [False]

where = {}

rospy.init_node("mission")
rospy.wait_for_service("/gazebo/set_model_state")
rospy.wait_for_service("/gazebo/spawn_sdf_model")
spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
pub = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=100)
rospy.sleep(1.0)


def put(name, x, y, z):
    s = ModelState()
    s.model_name = name
    s.pose.position.x = x
    s.pose.position.y = y
    s.pose.position.z = z
    s.pose.orientation.w = 1.0
    pub.publish(s)
    where[name] = (x, y, z)
    if name == "uav":
        move_props(x, y, z)


def prop_sdf(dy):
    kind = "ccw" if dy < 0 else "cw"
    off = -0.291 if kind == "ccw" else 0.291
    return ("<sdf version='1.6'><model name='prop'><static>true</static><link name='l'>"
            "<visual name='v'><pose>-0.295 %.3f -0.104 0 0 0</pose><geometry><mesh>"
            "<uri>model://solo/meshes/solo_prop_%s.stl</uri><scale>2 2 2</scale></mesh></geometry>"
            "<material><ambient>0.08 0.08 0.08 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>"
            "</visual></link></model></sdf>") % (off, kind)


def move_props(x, y, z):
    if spinning[0]:
        spin[0] = (spin[0] + SPIN_STEP) % 360.0
    for i, (n, dx, dy) in enumerate(PROPS):
        a = math.radians(spin[0] if i < 2 else -spin[0])
        s = ModelState()
        s.model_name = n
        s.pose.position.x = x + dx
        s.pose.position.y = y + dy
        s.pose.position.z = z + PROP_Z
        s.pose.orientation.z = math.sin(a / 2)
        s.pose.orientation.w = math.cos(a / 2)
        pub.publish(s)


def hold(sec):
    for _ in range(int(sec / DT)):
        x, y, z = where["uav"]
        put("uav", x, y, z)
        rospy.sleep(DT)


def make_rig():
    p = Pose()
    p.position.z = 1.0
    p.orientation.w = 1.0
    try:
        spawn(RIG, RIG_SDF, "", p, "world")
    except rospy.ServiceException:
        pass
    put(RIG, 0.0, 0.0, 1.0)
    for n, dx, dy in PROPS:
        try:
            spawn(n, prop_sdf(dy).replace("name='prop'", "name='%s'" % n), "", p, "world")
        except rospy.ServiceException:
            pass


def inside(p, m):
    for x0, x1, y0, y1, zt in OBST:
        if x0 - m <= p[0] <= x1 + m and y0 - m <= p[1] <= y1 + m and p[2] <= zt + m:
            return True
    return False


def clear_view(c, t):
    for i in range(1, 31):
        r = i / 31.0
        if inside([c[k] + (t[k] - c[k]) * r for k in range(3)], 0.0):
            return False
    return True


def look_pose(target, az, el, dist):
    a, e = math.radians(az), math.radians(el)
    cx = target[0] + dist * math.cos(e) * math.cos(a)
    cy = target[1] + dist * math.cos(e) * math.sin(a)
    cz = target[2] + dist * math.sin(e)
    dx, dy, dz = target[0] - cx, target[1] - cy, target[2] - cz
    yaw = math.atan2(dy, dx)
    pitch = math.asin(-dz / math.sqrt(dx * dx + dy * dy + dz * dz))
    sy, cyw = math.sin(yaw / 2), math.cos(yaw / 2)
    sp, cp = math.sin(pitch / 2), math.cos(pitch / 2)
    q = (-sy * sp, cyw * sp, sy * cp, cyw * cp)
    return (cx, cy, cz), q


def route(points, gap=1.2):
    out = [points[0]]
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.dist(a, b) / gap))
        for i in range(1, n + 1):
            r = i / float(n)
            out.append(tuple(a[k] + (b[k] - a[k]) * r for k in range(3)))
    return out


def choose(az, el, dist, watch, moving):
    for scale in (1.0, 0.8, 0.65, 0.5):
        for lift in (0, 10, 20):
            for da in ARC:
                a, e, d = az + da, min(el + lift, 80), dist * scale
                ok = True
                for w in (watch if moving else [watch[0]]):
                    c, _ = look_pose(w, a, e, d)
                    if c[2] < 0.7 or inside(c, 1.0):
                        ok = False
                        break
                    targets = [w] if moving else watch
                    if not all(clear_view(c, t) for t in targets):
                        ok = False
                        break
                if ok:
                    return a, e, d
    return az, 80, dist


def issue(follow, target, az, el, dist):
    c, q = look_pose(target, az, el, dist)
    msg = "position {x: %.3f y: %.3f z: %.3f} orientation {x: %.5f y: %.5f z: %.5f w: %.5f}" % (c + q)
    cmd = ("gz camera -c gzclient_camera -f '' ; gz topic -p %s -m '%s' ; "
           "sleep 0.15 ; gz camera -c gzclient_camera -f %s") % (TOPIC, msg, follow)
    try:
        subprocess.Popen(["sh", "-c", cmd], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError:
        pass


def follow_shot(az, el, dist, path):
    watch = route(path)
    a, e, d = choose(az, el, dist, watch, True)
    issue("uav", where["uav"], a, e, d)


def fixed_shot(point, az, el, dist, watch=None):
    a, e, d = choose(az, el, dist, [point] + (watch or []), False)
    put(RIG, point[0], point[1], point[2])
    issue(RIG, point, a, e, d)


def truck_shot(point, az, el, dist):
    put(RIG, point[0], point[1], point[2])
    issue(RIG, point, az, el, dist)


def smooth(r):
    return r * r * (3 - 2 * r)


def dense(pts, speed):
    seg = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
    total = sum(seg)
    n = max(10, int((total / speed + 0.8) / DT))
    out = []
    for i in range(n + 1):
        s = total * smooth(i / float(n))
        k = 0
        while k < len(seg) - 1 and s > seg[k]:
            s -= seg[k]
            k += 1
        r = 0.0 if seg[k] == 0 else min(1.0, s / seg[k])
        out.append(tuple(pts[k][j] + (pts[k + 1][j] - pts[k][j]) * r for j in range(3)))
    w = 10
    sm = []
    for i in range(len(out)):
        lo, hi = max(0, i - w), min(len(out) - 1, i + w)
        half = min(i - lo, hi - i)
        a, b = i - half, i + half
        sm.append(tuple(sum(out[k][j] for k in range(a, b + 1)) / (b - a + 1) for j in range(3)))
    sm[-1] = out[-1]
    return sm


def chaikin(pts, n=4):
    pts = list(pts)
    for _ in range(n):
        if len(pts) < 3:
            break
        out = [pts[0]]
        for a, b in zip(pts, pts[1:]):
            out.append(tuple(0.75 * a[k] + 0.25 * b[k] for k in range(3)))
            out.append(tuple(0.25 * a[k] + 0.75 * b[k] for k in range(3)))
        out.append(pts[-1])
        pts = out
    return pts


def fly_path(pts, box=None, speed=SPEED):
    for p in dense(chaikin(pts), speed):
        put("uav", p[0], p[1], p[2])
        if box:
            put(box, p[0], p[1], p[2] - CARRY_GAP)
        rospy.sleep(DT)
    return tuple(pts[-1])


def heading(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))


def drive():
    steps = 420
    put("pickup", TRUCK_START, 0.0, 0.01)
    issue("pickup", where["pickup"], -60, 38, 20)
    for i in range(steps + 1):
        r = i / float(steps)
        x = TRUCK_START + (TRUCK_STOP - TRUCK_START) * (1 - (1 - r) ** 2)
        put("uav", x + ROOF[0], ROOF[1], ROOF[2])
        put("pickup", x, 0.0, 0.01)
        for name, (dx, dy) in SLOTS.items():
            put(name, x + dx, dy, BOX_REST_Z)
        rospy.sleep(DT)


def deliver(box, drop, door_az, pos):
    bx = TRUCK_STOP + SLOTS[box][0]
    by = SLOTS[box][1]
    top = (bx, by, 2.8)
    pick = (bx, by, BOX_REST_Z + CARRY_GAP)
    follow_shot(-90, 65, 6.0, [top, pick])
    pos = fly_path([pos, top, pick], None, 1.0)
    hold(1.0)
    sign = 1 if drop[0] > bx else -1
    lane_x = drop[0] - sign * APPROACH
    if sign * (lane_x - bx) < 2.0:
        lane_x = bx + sign * 2.0
    lane = (lane_x, 0.0, FLY_Z)
    leg = [pick, (bx, by, 2.8), lane]
    follow_shot(heading(leg[1], lane) + 180, 20, 8, leg)
    pos = fly_path(leg, box)
    spot = (drop[0], drop[1], 1.5)
    arrive = [lane, (drop[0], 0.0, FLY_Z), (drop[0], drop[1], FLY_Z)]
    watch = route(arrive + [(drop[0], drop[1], GROUND_DRONE_Z)])
    fixed_shot(spot, door_az, 12, 10, watch)
    pos = fly_path(arrive, box)
    pos = fly_path([pos, (drop[0], drop[1], GROUND_DRONE_Z)], box, 0.9)
    hold(1.5)
    return fly_path([pos, (drop[0], drop[1], FLY_Z)], None, 0.9)


def giveback(pos, goal):
    lane = (pos[0], 0.0, FLY_Z)
    leg = [pos, lane, (goal[0], 0.0, FLY_Z), goal]
    follow_shot(heading(pos, goal) + 150, 16, 7, leg)
    return fly_path(leg)


def main():
    make_rig()
    drive()
    rospy.sleep(1.0)
    truck_shot((TRUCK_STOP + ROOF[0], ROOF[1], ROOF[2] + 0.1), -50, 15, 3.4)
    rospy.sleep(2.4)
    pos = (TRUCK_STOP + ROOF[0], ROOF[1], ROOF[2])
    first = (TRUCK_STOP + SLOTS["box1"][0], SLOTS["box1"][1], 2.8)
    leg = [pos, (pos[0], 0.0, 3.0), first]
    spinning[0] = True
    follow_shot(-50, 24, 5.0, leg)
    pos = fly_path(leg)
    for k, (box, drop, door_az) in enumerate(JOBS):
        pos = deliver(box, drop, door_az, pos)
        if k + 1 < len(JOBS):
            nb = JOBS[k + 1][0]
            goal = (TRUCK_STOP + SLOTS[nb][0], SLOTS[nb][1], 2.8)
        else:
            goal = (TRUCK_STOP + ROOF[0], ROOF[1], 3.0)
        pos = giveback(pos, goal)
    pos = fly_path([pos, (TRUCK_STOP + ROOF[0], ROOF[1], ROOF[2])], None, 0.8)
    spinning[0] = False
    hold(3.0)
    rospy.loginfo("mission complete.")


if __name__ == "__main__":
    main()
