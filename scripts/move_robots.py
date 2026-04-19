#!/usr/bin/env python3
"""
HW2 - TurtleBot3 Digit Formation Controller
Digits: 2, 1, 5
Targets sorted by X = assigned to robots sorted by start X.
All robots move DIRECTLY to final target with staggered starts — no phase 1, no pile-ups.
"""

import rospy, math, threading, time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

TARGETS = [
    # Digit 2
    (-5.0,  2.0), (-5.0,  0.4), (-5.0, -0.4), (-5.0, -1.2),
    (-4.2,  2.0), (-4.2,  0.4), (-4.2, -1.2),
    (-3.4,  2.0), (-3.4,  1.2), (-3.4,  0.4), (-3.4, -1.2),
    # Digit 1
    (-1.2,  1.2), (-1.2, -1.2),
    (-0.4,  2.0), (-0.4,  1.2), (-0.4,  0.4), (-0.4, -0.4), (-0.4, -1.2),
    ( 0.4, -1.2),
    # Digit 5
    ( 2.2,  2.0), ( 2.2,  1.2), ( 2.2,  0.4), ( 2.2, -1.2),
    ( 3.0,  2.0), ( 3.0,  0.4), ( 3.0, -1.2),
    ( 3.8,  2.0), ( 3.8,  0.4), ( 3.8, -0.4), ( 3.8, -1.2),
]

NUM_ROBOTS   = len(TARGETS)   # 30
ARRIVE_DIST  = 0.12
LINEAR_SPEED = 0.22
ANG_GAIN     = 2.0
STAGGER_DT   = 0.4            # seconds between each robot start

def adiff(a, b):
    d = a - b
    while d >  math.pi: d -= 2*math.pi
    while d < -math.pi: d += 2*math.pi
    return d

class Robot:
    def __init__(self, idx):
        self.idx   = idx
        self.ns    = f'tb3_{idx}'
        self.x = self.y = self.yaw = 0.0
        self.ready = False
        self.pub   = rospy.Publisher(f'/{self.ns}/cmd_vel', Twist, queue_size=5)
        rospy.Subscriber(f'/{self.ns}/odom', Odometry, self._cb)

    def _cb(self, m):
        self.x, self.y = m.pose.pose.position.x, m.pose.pose.position.y
        q = m.pose.pose.orientation
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.ready = True

    def stop(self): self.pub.publish(Twist())

    def move_to(self, tx, ty):
        r = rospy.Rate(20)
        while not rospy.is_shutdown():
            dx, dy = tx-self.x, ty-self.y
            dist   = math.hypot(dx, dy)
            if dist < ARRIVE_DIST:
                self.stop(); return
            err = adiff(math.atan2(dy, dx), self.yaw)
            cmd = Twist()
            if abs(err) > 0.3:
                cmd.angular.z = ANG_GAIN * err
                cmd.linear.x  = 0.05
            else:
                cmd.linear.x  = min(LINEAR_SPEED, 0.5*dist)
                cmd.angular.z = ANG_GAIN * err
            self.pub.publish(cmd)
            r.sleep()

def run(robot):
    r = rospy.Rate(10)
    while not robot.ready and not rospy.is_shutdown(): r.sleep()
    time.sleep(robot.idx * STAGGER_DT)
    tx, ty = TARGETS[robot.idx]
    rospy.loginfo(f'[{robot.ns}] → ({tx}, {ty})')
    robot.move_to(tx, ty)
    rospy.loginfo(f'[{robot.ns}] arrived')

def main():
    rospy.init_node('digit_formation_controller')
    rospy.loginfo('Waiting 6s for Gazebo...')
    rospy.sleep(6.0)
    robots  = [Robot(i) for i in range(NUM_ROBOTS)]
    threads = [threading.Thread(target=run, args=(rb,), daemon=True) for rb in robots]
    rospy.loginfo(f'Launching {NUM_ROBOTS} robots (stagger={STAGGER_DT}s each)...')
    for t in threads: t.start()
    for t in threads: t.join()
    rospy.loginfo('Digits 2-1-5 complete!')

if __name__ == '__main__':
    main()
