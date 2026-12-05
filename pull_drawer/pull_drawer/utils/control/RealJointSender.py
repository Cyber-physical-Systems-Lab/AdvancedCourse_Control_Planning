
import math

import numpy as np

from pull_drawer.utils.approach import ApproachNode
from dobot_msgs_v3.srv import ServoJ
from pull_drawer.utils.constants import DEGREE_180, PI, TIMER_GAP

class RealJointSender():
    def __init__(self,node:ApproachNode):
        self.node = node
        self.future = None
        self.client = self.node.create_client(ServoJ, '/dobot_bringup_v3/srv/ServoJ')
        if not self.client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('ServoJ service not available')
    def send(self, q):
        if self.future is not None and not self.future.done():
            print('ServoJ busy, didnt get reply of last command')
            return
        request = ServoJ.Request()
        deg = np.degrees(q)
        request.j1 = deg[0]
        request.j2 = deg[1]
        request.j3 = deg[2]
        request.j4 = deg[3]
        request.j5 = deg[4]
        request.j6 = deg[5]
        request.t = float(TIMER_GAP)
        self.future = self.client.call_async(request)
        self.future.add_done_callback(self.__on_done)
    def __on_done(self, future):
        res = future.result().res
        if future.result().res != 0:
            print(f'ServoJ command failed, res = {res}')