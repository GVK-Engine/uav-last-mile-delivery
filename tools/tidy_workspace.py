import os
import re
import shutil
import sys

root = sys.argv[1]
pkg = os.path.join(root, "uav_delivery")

spawner = os.path.join(pkg, "scripts", "box_spawner.py")
if os.path.exists(spawner):
    s = open(spawner).read()
    s2 = re.sub(r"    model_path = .*\n",
                "    model_path = os.path.join(rospkg.RosPack().get_path('uav_delivery'), 'models', name, 'model.sdf')\n", s)
    if s2 != s:
        s2 = s2.replace("import rospy\n", "import os\nimport rospkg\nimport rospy\n", 1)
        open(spawner, "w").write(s2)
        print("box_spawner.py: model path now resolved through rospkg")
    else:
        print("box_spawner.py: nothing to change")

manifest = os.path.join(pkg, "package.xml")
if os.path.exists(manifest):
    m = open(manifest).read()
    m = m.replace("<description>The uav_delivery package</description>",
                  "<description>Scripted multi-drop UAV parcel delivery from a moving pickup truck in Gazebo</description>")
    m = re.sub(r'(?<!<!-- )<maintainer email="[^"]*">[^<]*</maintainer>',
               '<maintainer email="GVK-Engine@users.noreply.github.com">Vamshi Krishna Gadde</maintainer>', m)
    m = m.replace("<license>TODO</license>", "<license>MIT</license>")
    open(manifest, "w").write(m)
    print("package.xml: description, maintainer and license set")

for base, dirs, files in os.walk(root):
    for d in list(dirs):
        if d in ("__pycache__", ".git"):
            shutil.rmtree(os.path.join(base, d))
            dirs.remove(d)
            print("removed", os.path.join(base, d))
    for f in files:
        if f.endswith(".pyc"):
            os.remove(os.path.join(base, f))

scripts = os.path.join(pkg, "scripts")
if os.path.isdir(scripts):
    for f in os.listdir(scripts):
        if f.endswith(".py"):
            os.chmod(os.path.join(scripts, f), 0o755)
print("tidy done")
