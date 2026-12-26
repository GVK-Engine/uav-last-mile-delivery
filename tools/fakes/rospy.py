LOG = []


class ServiceException(Exception):
    pass


class ServiceProxy:
    def __init__(self, name, srv_type):
        self.name = name

    def __call__(self, *args):
        return None


class Publisher:
    def __init__(self, *args, **kwargs):
        pass

    def publish(self, state):
        p = state.pose.position
        LOG.append((state.model_name, p.x, p.y, p.z))


def init_node(name):
    pass


def wait_for_service(name):
    pass


def sleep(seconds):
    pass


def loginfo(message):
    print(message)
