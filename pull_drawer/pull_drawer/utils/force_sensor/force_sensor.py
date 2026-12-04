import numpy as np
import statistics
from geometry_msgs.msg import WrenchStamped
from rclpy.node   import Node
from collections import deque
import rclpy
from pull_drawer.utils.constants import CONTACT_CONSECUTIVE_SAMPLES, CONTACT_STD_MULTIPLIER, DQEQE_LENGTH, DQEQU_BASELINE_LENGTH, NUM_DORCE_DATA_SAVE, NUM_FORCE_DATA_DROP, STOP_CONSECUTIVE_SAMPLES, THRESHOLD_PERCENTAGE

class ForceDataNode():
    def __init__(self,node):
        self.switch = False
        self.monitor = False
        self.contact = False
        self.active = False
        self.need_stop = False
        self.stop_time = None
        # self.start_calc_avg = False
        self.threshold = 0
        self.count_low_than_threshold = 0
        self.buf_force_contact = deque(maxlen=DQEQE_LENGTH)
        self.buf_force_contact_avg = deque(maxlen=DQEQU_BASELINE_LENGTH)
        # super().__init__('Subscriber_Force_Subscribetion_Node')
        self.node = node
        self.sub = self.node.create_subscription(WrenchStamped,'/wrist_ft/wrench',self.__callback_force,10)
        self.force_datas = []
    def __callback_force(self,data:WrenchStamped):
        if(self.switch):
            local_data = [data.wrench.force.x, data.wrench.force.y, data.wrench.force.z, data.wrench.torque.x, data.wrench.torque.y, data.wrench.torque.z]
            self.force_datas.append(local_data)
            # print(f'ForceDataNode:{data}')
        elif(not self.active): 
            return
        elif(self.monitor):
            print('********************MONITOR*************************')
            tare_fx = data.wrench.force.x - self.zero_point_fx
            print(f'tare_fx = {tare_fx}')
            if(tare_fx > CONTACT_STD_MULTIPLIER * self.std_fx):
                self.number_over_std = self.number_over_std + 1
                if(self.number_over_std >= CONTACT_CONSECUTIVE_SAMPLES):
                    self.monitor = False
                    self.contact = True
                    print('********************touched the box*************************')
                    print(f'{data.header.stamp.sec + data.header.stamp.nanosec * 1e-9}')
                    print(f'{tare_fx}')
            else:
                self.number_over_std = 0
        elif(self.contact):
            stamp = data.header.stamp.sec + data.header.stamp.nanosec * 1e-9
            tare_fx = data.wrench.force.x - self.zero_point_fx
            self.buf_force_contact.append(tare_fx)
            if(len(self.buf_force_contact) == DQEQE_LENGTH):
                if(len(self.buf_force_contact_avg) < DQEQU_BASELINE_LENGTH):
                    self.buf_force_contact_avg.append(statistics.mean(self.buf_force_contact))
                    if(len(self.buf_force_contact_avg) == DQEQU_BASELINE_LENGTH):
                        median = statistics.median(self.buf_force_contact_avg)
                        self.threshold = median * THRESHOLD_PERCENTAGE
                        print(f'median = {median},threshold = {self.threshold}')
                else:
                    if(self.need_stop):
                        return
                    local_mean = statistics.mean(self.buf_force_contact)
                    if(local_mean < self.threshold):
                        self.count_low_than_threshold = self.count_low_than_threshold + 1
                        if(self.count_low_than_threshold == STOP_CONSECUTIVE_SAMPLES):
                            self.need_stop = True
                            self.stop_time = stamp
                            print(f'need to release the arm: t = {stamp:.3f}, mean = {local_mean:.2f} N')
                    else:
                        self.count_low_than_threshold = 0
    def stop_monitoring(self):
        self.active = False
        # self.need_stop = False
        # self.stop_time = 0

    def get_zero_points_std(self):
        self.force_datas.clear()
        self.switch = True
        while len(self.force_datas) < (NUM_FORCE_DATA_DROP + NUM_DORCE_DATA_SAVE):
            rclpy.spin_once(self.node)
        self.switch = False
        # print(self.force_datas[NUM_FORCE_DATA_DROP:])
        np_force_data = np.array(self.force_datas[NUM_FORCE_DATA_DROP:])
        mean,std = np_force_data.mean(axis=0),np_force_data.std(axis=0)
        print(f'mean,std:{mean,std}')
        return mean,std
    def start_monitoring(self,mean_fx,std_fx):
        self.zero_point_fx = mean_fx
        self.std_fx = std_fx
        self.monitor = True
        self.contact = False
        self.active = True
        self.need_stop = False
        self.stop_time = None
        self.number_over_std = 0
        self.threshold = 0
        self.count_low_than_threshold = 0
        self.buf_force_contact.clear()
        self.buf_force_contact_avg.clear()
        print(f'MONITOR zero_point_fx = {self.zero_point_fx},std_fx = {self.std_fx}, CONTACT_STD_MULTIPLIER * std_fx = {CONTACT_STD_MULTIPLIER * std_fx}')
        
    
    