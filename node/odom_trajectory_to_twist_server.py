#!/usr/bin/env python3

import math
import numpy as np
import rclpy
import scipy.interpolate
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


def interpolate1d(tt, yy):
    vv = [0.0]
    for idx in range(1, len(tt)-1):
        v_prev = (yy[idx] - yy[idx-1])/(tt[idx] - tt[idx-1])
        v_next = (yy[idx+1] - yy[idx])/(tt[idx+1] - tt[idx])
        if v_prev * v_next <= 0.0:
            v = 0.0
        else:
            v = (v_prev + v_next) * 0.5
        vv.append(v)
    vv.append(0.0)
    #
    ff = []
    for st, ed, y_st, y_ed, v_st, v_ed in zip(tt[0:-1], tt[1:], yy[0:-1], yy[1:], vv[0:-1], vv[1:]):
        t_ = np.array([st, ed])
        y_ = np.array([y_st, y_ed])
        bc_type=[ [(1, v_st), (2, 0.0)], [(1, v_ed), (2, 0.0)] ]
        ff.append( scipy.interpolate.make_interp_spline(t_, y_, k = 5, bc_type=bc_type) )
        #bc_type=[ [(1, v_st) ], [(1, v_ed) ] ]
        #ff.append( scipy.interpolate.make_interp_spline(t_, y_, k = 3, bc_type=bc_type) )
    return ff

def interpolate(tt, xx, yy, th, rate):
    ffx = interpolate1d(tt, xx)
    ffy = interpolate1d(tt, yy)
    ffth = interpolate1d(tt, th)
    #
    npt = [ np.linspace(st, ed, num=(math.floor( (ed - st)*rate ) + 1))[:-1] for st, ed in zip(tt[0:-1], tt[1:]) ]
    #
    tnew = []
    xnew = []
    ynew = []
    thnew = []
    for nn, fx_, fy_, fz_ in zip(npt, ffx, ffy, ffth):
        tnew  += nn.tolist()
        xnew  += fx_(nn).tolist()
        ynew  += fy_(nn).tolist()
        thnew += fz_(nn).tolist()
    #
    return tnew, xnew, ynew, thnew

#### test
#import matplotlib.pyplot as plt
#import random
#random.seed()
#tt = [0, 0.5, 1.0, 1.5, 2, 4, 8, 10]
##yy = [0, 1.0, 1.0, 1.0, 0]
#yy = [0.0]
#for t in tt[1:]:
#    yy.append(4*random.random() - 2)
#new, xnew = func(tt, yy)
#plt.plot(np.array(tt), np.array(yy), 'o', np.array(tnew), np.array(xnew), '-'); plt.show()

class OdomTrajectoryAction(Node):
    def __init__(self):
        super().__init__('omni_base_controller')
        self.declare_parameter('rate', 100.0)
        self._rate = self.get_parameter('rate').value
        self._callback_group = ReentrantCallbackGroup()
        self._twist_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._odom_sub = self.create_subscription(
            Odometry, 'odom', self.odom_cb, 10, callback_group=self._callback_group
        )
        self._action_server = ActionServer(
            self,
            FollowJointTrajectory,
            'omni_base_controller/follow_joint_trajectory',
            execute_callback=self.execute_cb,
            goal_callback=self.goal_cb,
            cancel_callback=self.cancel_cb,
            callback_group=self._callback_group,
        )
        self._current_odom = None

    def odom_cb(self, msg):
        self._current_odom = msg

    def goal_cb(self, goal):
        required_joints = {'odom_x', 'odom_y', 'odom_t'}
        if not required_joints.issubset(goal.trajectory.joint_names):
            self.get_logger().warning(
                'Rejecting trajectory without odom_x, odom_y, and odom_t joints.'
            )
            return GoalResponse.REJECT
        if not goal.trajectory.points:
            self.get_logger().warning('Rejecting an empty trajectory.')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_cb(self, _goal_handle):
        return CancelResponse.ACCEPT

    def execute_cb(self, goal_handle):
        goal = goal_handle.request
        result = FollowJointTrajectory.Result()
        absolute_ = True
        if self._current_odom is None:
            absolute_ = False
            self.get_logger().warning('No odometry received; treating trajectory as relative.')
        else:
            odom_ = self._current_odom
            odom_x = odom_.pose.pose.position.x
            odom_y = odom_.pose.pose.position.y
            orientation = odom_.pose.pose.orientation
            odom_t = math.atan2(
                2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                1.0 - 2.0 * (orientation.y ** 2 + orientation.z ** 2),
            )

        jnames_ = goal.trajectory.joint_names
        points_ = goal.trajectory.points

        if not 'odom_x' in jnames_ or not 'odom_y' in jnames_ or not 'odom_t' in jnames_:
            result.error_code = FollowJointTrajectory.Result.INVALID_JOINTS
            result.error_string = 'invalid joint_names / {}'.format(jnames_)
            goal_handle.abort()
            return result

        x_index = jnames_.index('odom_x')
        y_index = jnames_.index('odom_y')
        t_index = jnames_.index('odom_t')

        if absolute_:
            tt = [0.0]
            xx = [odom_x]
            yy = [odom_y]
            zz = [odom_t]
        else:
            tt = [0.0]
            xx = [0.0]
            yy = [0.0]
            zz = [0.0]
        for p in points_:
            from_start = p.time_from_start.sec + p.time_from_start.nanosec / 1e9
            tt.append(from_start)
            xx.append(p.positions[x_index])
            yy.append(p.positions[y_index])
            zz.append(p.positions[t_index])

        newtt, newxx, newyy, newzz = interpolate(tt, xx, yy, zz, self._rate)

        rate = self.create_rate(self._rate)
        dt = 1.0/self._rate
        success = True
        prev_xx = xx[0]
        prev_yy = yy[0]
        prev_zz = zz[0]
        cntr = 0
        while len(newxx) > 0:
            if goal_handle.is_cancel_requested:
                self.get_logger().info('Trajectory goal canceled.')
                goal_handle.canceled()
                success = False
                self._twist_pub.publish(Twist())
                break
            #
            xx_ = newxx.pop(0)
            yy_ = newyy.pop(0)
            zz_ = newzz.pop(0)
            wvx = (xx_ - prev_xx)*self._rate ## world
            wvy = (yy_ - prev_yy)*self._rate ## world
            sz = math.sin(prev_zz)
            cz = math.cos(prev_zz)
            vx =   wvx * cz + wvy  * sz
            vy = - wvx * sz + wvy  * cz
            vz = (zz_ - prev_zz)*self._rate
            #
            msg = Twist()
            msg.linear.x = vx
            msg.linear.y = vy
            msg.angular.z = vz
            self._twist_pub.publish(msg)
            #
            feedback = FollowJointTrajectory.Feedback()
            feedback.header.stamp = self.get_clock().now().to_msg()
            feedback.joint_names = jnames_
            feedback.desired.positions = [xx_, yy_, zz_]
            feedback.desired.velocities = [vx, vy, vz]
            seconds = cntr * dt
            feedback.desired.time_from_start.sec = int(seconds)
            feedback.desired.time_from_start.nanosec = int((seconds % 1.0) * 1e9)
            goal_handle.publish_feedback(feedback)
            #
            prev_xx = xx_
            prev_yy = yy_
            prev_zz = zz_
            cntr += 1
            rate.sleep()
        ##
        self._twist_pub.publish(Twist())
        if success:
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
            result.error_string = ''
            self.get_logger().info('Trajectory goal succeeded.')
            goal_handle.succeed()
        return result

if __name__ == '__main__':
    rclpy.init()
    server = OdomTrajectoryAction()
    executor = MultiThreadedExecutor()
    executor.add_node(server)
    try:
        executor.spin()
    finally:
        server.destroy_node()
        rclpy.shutdown()

### GOAL
#trajectory_msgs/JointTrajectory trajectory
#  std_msgs/Header header
#    uint32 seq
#    time stamp
#    string frame_id
#  string[] joint_names
#  trajectory_msgs/JointTrajectoryPoint[] points
#    float64[] positions
#    float64[] velocities
#    float64[] accelerations
#    float64[] effort
#    duration time_from_start
#control_msgs/JointTolerance[] path_tolerance
#  string name
#  float64 position
#  float64 velocity
#  float64 acceleration
#control_msgs/JointTolerance[] goal_tolerance
#  string name
#  float64 position
#  float64 velocity
#  float64 acceleration
#duration goal_time_tolerance

### Feedback
#std_msgs/Header header
#  uint32 seq
#  time stamp
#  string frame_id
#string[] joint_names
#trajectory_msgs/JointTrajectoryPoint desired
#  float64[] positions
#  float64[] velocities
#  float64[] accelerations
#  float64[] effort
#  duration time_from_start
#trajectory_msgs/JointTrajectoryPoint actual
#  float64[] positions
#  float64[] velocities
#  float64[] accelerations
#  float64[] effort
#  duration time_from_start
#trajectory_msgs/JointTrajectoryPoint error
#  float64[] positions
#  float64[] velocities
#  float64[] accelerations
#  float64[] effort
#  duration time_from_start

### Result
#int32 SUCCESSFUL=0
#int32 INVALID_GOAL=-1
#int32 INVALID_JOINTS=-2
#int32 OLD_HEADER_TIMESTAMP=-3
#int32 PATH_TOLERANCE_VIOLATED=-4
#int32 GOAL_TOLERANCE_VIOLATED=-5
#int32 error_code
#string error_string

### trajectory_msgs/JointTrajectoryPoint
#float64[] positions
#float64[] velocities
#float64[] accelerations
#float64[] effort
#duration time_from_start

###nav_msgs/Odometry
#std_msgs/Header header
#  uint32 seq
#  time stamp
#  string frame_id
#string child_frame_id
#geometry_msgs/PoseWithCovariance pose
#  geometry_msgs/Pose pose
#    geometry_msgs/Point position
#      float64 x
#      float64 y
#      float64 z
#    geometry_msgs/Quaternion orientation
#      float64 x
#      float64 y
#      float64 z
#      float64 w
#  float64[36] covariance
#geometry_msgs/TwistWithCovariance twist
#  geometry_msgs/Twist twist
#    geometry_msgs/Vector3 linear
#      float64 x
#      float64 y
#      float64 z
#    geometry_msgs/Vector3 angular
#      float64 x
#      float64 y
#      float64 z
#  float64[36] covariance
