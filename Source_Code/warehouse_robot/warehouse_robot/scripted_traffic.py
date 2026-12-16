import math

from gz.transport13 import Node
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean


class ScriptedTraffic:

    def __init__(self):

        self.node = Node()

    def set_pose(self, name, x, y, yaw=0.0):

        request = Pose()

        request.name = name

        request.position.x = float(x)
        request.position.y = float(y)
        request.position.z = 0.0

        request.orientation.z = math.sin(yaw / 2)
        request.orientation.w = math.cos(yaw / 2)

        success, response = self.node.request(
            '/world/warehouse/set_pose',
            request,
            Pose,
            Boolean,
            3000
        )

        if not success or not response.data:

            raise RuntimeError(
                f'Unable to move {name}'
            )

        return True
