#!/usr/bin/env python3

import rospy
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import Pose, Point, Quaternion

def move_to_goal(x, y, z, w):
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = "map"
    goal.target_pose.header.stamp = rospy.Time.now()
    
    goal.target_pose.pose.position = Point(x, y, 0)
    goal.target_pose.pose.orientation = Quaternion(0, 0, z, w)

    move_base.wait_for_server(timeout=rospy.Duration(10))

    move_base.send_goal(goal)
    move_base.wait_for_result()

    if move_base.get_state() == actionlib.GoalStatus.SUCCEEDED:
        rospy.loginfo("Reached the waypoint!")
        return True
    else:
        rospy.loginfo("Failed to reach the waypoint!")
        return False

if __name__ == '__main__':
    try:
        rospy.init_node('multi_waypoint_navigation')

        move_base = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        move_base.wait_for_server()

        waypoints = [
            {'x': 4.3, 'y': -4.5, 'z': 0.0, 'w': 1.0},  # Point 1
            {'x': 1.74, 'y': -4.47, 'z': 0.0, 'w': 1.0}, # Point 2
            {'x': 0.74, 'y': 0.51, 'z': 0.0, 'w': 1.0}, # Point 3
           {'x': 0.28, 'y': -2.1, 'z': 0.0, 'w': 1.0},  # Point 4
        ]

        for i, waypoint in enumerate(waypoints):
            rospy.loginfo(f"Moving to waypoint {i+1}")
            success = move_to_goal(waypoint['x'], waypoint['y'], waypoint['z'], waypoint['w'])
            
            if not success:
                rospy.logwarn("Failed to reach a waypoint. Aborting.")
                break
            rospy.sleep(1.0) 
        
        rospy.loginfo("All waypoints visited!")
    
    except rospy.ROSInterruptException:
        rospy.loginfo("Navigation interrupted.")
