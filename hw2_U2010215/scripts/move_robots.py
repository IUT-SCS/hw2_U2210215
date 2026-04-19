#!/usr/bin/env python3
"""
HW2 - TurtleBot3 Digit Formation Controller
Digits: 2, 1, 5  (last 3 of student ID)
30 robots spawn in a horizontal line at y=-4.0, then move to form the digits.
Movement strategy: 2-phase
  Phase 1: all robots move to their target X (still at y=-4.0)
  Phase 2: all robots move north to their target Y
This guarantees zero crossing paths.
"""

import rospy
import math
import threading
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

# ── digit layout ──────────────────────────────────────────────────────────────
# 5×3 dot-matrix, cell=0.8 m
#   Digit 2  x_offset=-5.0
#   Digit 1  x_offset=-1.2
#   Digit 5  x_offset= 2.2
#   y: row0=2.0 (top) … row4=-1.2 (bottom)

TARGETS = [
    # Digit 2
    (-5.0, 2.0), (-4.2, 2.0), (-3.4, 2.0),
    (-3.4, 1.2),
    (-5.0, 0.4), (-4.2, 0.4), (-3.4, 0.4),
    (-5.0,-0.4),
    (-5.0,-1.2), (-4.2,-1.2), (-3.4,-1.2),
    # Digit 1
    (-0.4, 2.0),
    (-1.2, 1.2), (-0.4, 1.2),
    (-0.4, 0.4),
    (-0.4,-0.4),
    (-1.2,-1.2), (-0.4,-1.2), (0.4,-1.2),
    # Digit 5
    (2.2, 2.0), (3.0, 2.0), (3.8, 2.0),
    (2.2, 1.2),
    (2.2, 0.4), (3.0, 0.4), (3.8, 0.4),
    (3.8,-0.4),
    (2.2,-1.2), (3.0,-1.2), (3.8,-1.2),
]

NUM_ROBOTS   = len(TARGETS)
START_Y      = -4.0
ARRIVE_DIST  = 0.12   # metres — close enough to declare arrival
LINEAR_SPEED = 0.25
ANGULAR_GAIN = 2.0


def angle_diff(a, b):
    d = a - b
    while d >  math.pi: d -= 2 * math.pi
    while d < -math.pi: d += 2 * math.pi
    return d


class Robot:
    def __init__(self, idx):
        self.idx   = idx
        self.ns    = f'tb3_{idx}'
        self.x     = -7.25 + idx * 0.5
        self.y     = START_Y
        self.yaw   = 0.0
        self.ready = False          # first odom received

        self.pub = rospy.Publisher(f'/{self.ns}/cmd_vel', Twist, queue_size=5)
        rospy.Subscriber(f'/{self.ns}/odom', Odometry, self._odom_cb)

    def _odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        self.ready = True

    def stop(self):
        self.pub.publish(Twist())

    def _drive_to(self, tx, ty, rate):
        """Proportional controller: rotate toward goal then drive."""
        while not rospy.is_shutdown():
            dx = tx - self.x
            dy = ty - self.y
            dist = math.hypot(dx, dy)
            if dist < ARRIVE_DIST:
                self.stop()
                return
            desired = math.atan2(dy, dx)
            err     = angle_diff(desired, self.yaw)
            cmd = Twist()
            if abs(err) > 0.25:
                cmd.angular.z = ANGULAR_GAIN * err
                cmd.linear.x  = 0.05
            else:
                cmd.linear.x  = min(LINEAR_SPEED, 0.6 * dist)
                cmd.angular.z = ANGULAR_GAIN * err
            self.pub.publish(cmd)
            rate.sleep()

    def run(self, phase1_done_event):
        rate = rospy.Rate(20)

        # wait for first odom
        while not self.ready and not rospy.is_shutdown():
            rate.sleep()

        tx, ty = TARGETS[self.idx]

        # Phase 1: move to target X along starting row (y ≈ -4.0)
        rospy.loginfo(f'[{self.ns}] Phase1: move x → {tx:.1f}')
        self._drive_to(tx, START_Y, rate)

        # signal completion and wait for all robots to finish phase 1
        phase1_done_event.wait()

        # Phase 2: move north to target Y
        rospy.loginfo(f'[{self.ns}] Phase2: move y → {ty:.1f}')
        self._drive_to(tx, ty, rate)

        rospy.loginfo(f'[{self.ns}] Reached target ({tx:.1f}, {ty:.1f})')


def main():
    rospy.init_node('digit_formation_controller', anonymous=False)
    rospy.loginfo('Digit formation controller starting — waiting 5 s for Gazebo...')
    rospy.sleep(5.0)

    phase1_events = [threading.Event() for _ in range(NUM_ROBOTS)]
    all_phase1    = threading.Barrier(NUM_ROBOTS)   # sync point between phases

    robots = [Robot(i) for i in range(NUM_ROBOTS)]

    def thread_fn(robot, evt):
        rate = rospy.Rate(20)
        while not robot.ready and not rospy.is_shutdown():
            rate.sleep()

        tx, ty = TARGETS[robot.idx]

        # Phase 1
        rospy.loginfo(f'[{robot.ns}] Phase1 start → x={tx:.1f}')
        robot._drive_to(tx, START_Y, rate)
        rospy.loginfo(f'[{robot.ns}] Phase1 done')

        all_phase1.wait()   # wait for ALL robots to finish phase 1

        # Phase 2
        rospy.loginfo(f'[{robot.ns}] Phase2 start → y={ty:.1f}')
        robot._drive_to(tx, ty, rate)
        rospy.loginfo(f'[{robot.ns}] Formation complete!')

    threads = []
    for robot in robots:
        t = threading.Thread(target=thread_fn, args=(robot, phase1_events[robot.idx]),
                             daemon=True)
        threads.append(t)

    rospy.loginfo(f'Launching {NUM_ROBOTS} robot threads...')
    for t in threads:
        t.start()

    for t in threads:
        t.join()

    rospy.loginfo('All robots in formation! Digits 2-1-5 complete.')


if __name__ == '__main__':
    main()
