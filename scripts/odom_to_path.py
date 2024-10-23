#!/usr/bin/env python3

import rospy
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped

class OdomToPathPublisher:
    def __init__(self):
        # Create a ROS publisher for the Path message
        self.path_pub = rospy.Publisher('odom_path', Path, queue_size=10)
        self.path = Path()
        self.path.header.frame_id = "odom"  # Set the frame of the path

        # Subscribe to the /odom topic
        rospy.Subscriber('/odom', Odometry, self.odom_callback)

    def odom_callback(self, msg):
        # Create a PoseStamped message from odometry
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose

        # Append the pose to the path
        self.path.poses.append(pose)

        # Publish the path
        self.path.header.stamp = rospy.Time.now()  # Update the timestamp
        self.path_pub.publish(self.path)

if __name__ == '__main__':
    rospy.init_node('odom_to_path_publisher', anonymous=True)
    OdomToPathPublisher()  # Initialize the class
    rospy.spin()  # Keep the node running
