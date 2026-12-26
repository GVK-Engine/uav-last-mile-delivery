class _Vec(object):
    pass


class _Pose(object):
    def __init__(self):
        self.position = _Vec()
        self.orientation = _Vec()


class ModelState(object):
    def __init__(self):
        self.pose = _Pose()
        self.model_name = ""
