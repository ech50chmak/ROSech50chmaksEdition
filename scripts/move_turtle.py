#!/usr/bin/env python3
import rospy
from math import pi, sin, cos
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose

pos = Pose()

def pose_callback(msg):
    global pos
    pos = msg

def normalize_angle(angle):
    return (angle + pi) % (2 * pi) - pi

def move(s, dist):
    global pos

    rate = rospy.Rate(50)
    move_cmd = Twist()

    x0, y0 = pos.x, pos.y
    x_aim, y_aim = x0 + cos(pos.theta)*dist, y0 + sin(pos.theta)*dist
    rospy.loginfo("x: %.2f y: %.2f xAim: %.2f yAim: %.2f ", x0, y0, x_aim, y_aim)
    u_min = 0.5
    while not rospy.is_shutdown():
        ux = float(((x_aim-pos.x)**2 + (y_aim-pos.y)**2)**0.5)
        if abs(ux) < 0.008: break  
        move_cmd.linear.x = ux + 0.5*(ux//abs(ux))
        pub.publish(move_cmd)
    move_cmd.linear.x = 0.0
    move_cmd.linear.y = 0.0
    pub.publish(move_cmd)


def turnOnAngle(absolut_angle, u0=0.5):
    global pos

    target_angle = absolut_angle / 180.0 * pi
    kp, kd = 1.4, 3
    max_speed = 6.0
    min_speed = min(abs(u0), max_speed)
    max_accel = 3.0
    angle_deadband = 0.02
    rate_hz = 50.0
    dt = 1.0 / rate_hz

    rate = rospy.Rate(rate_hz)
    move_cmd = Twist()
    current_speed = 0.0

    err_old = 0.0
    while not rospy.is_shutdown():
        err = normalize_angle(target_angle - pos.theta)
        angle_reached = abs(err) < 0.008

        derivative = err - err_old
        target_speed = kp * err + kd * derivative
        target_speed = max(-max_speed, min(max_speed, target_speed))

        if abs(target_speed) < min_speed and abs(err) > angle_deadband:
            direction = 1 if (target_speed if target_speed != 0 else err) >= 0 else -1
            target_speed = min_speed * direction

        delta_speed = target_speed - current_speed
        max_delta = max_accel * dt
        if abs(delta_speed) > max_delta:
            delta_speed = max_delta * (1 if delta_speed > 0 else -1)

        current_speed += delta_speed
        move_cmd.angular.z = current_speed
        pub.publish(move_cmd)

        err_old = err

        if angle_reached and abs(current_speed) < 0.02:
            break

        rate.sleep()

    move_cmd.angular.z = 0.0
    pub.publish(move_cmd)

if __name__ == '__main__':
    rospy.init_node('move_turtle', anonymous=True)
    rospy.Subscriber('/turtle1/pose', Pose, pose_callback)
    pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=10)
    rospy.sleep(1.0) 

    while not rospy.is_shutdown():
        for i in range(0, 360, (360//6)):
            turnOnAngle(i)  
            rospy.sleep(0.250)
            move(0, 1)
            rospy.sleep(0.250)
        # turnOnAngle(90)
        # rospy.sleep(0.250)
        # turnOnAngle(-90)
        # rospy.sleep(0.5)
