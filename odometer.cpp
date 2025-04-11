#include "ros/ros.h"
#include "nav_msgs/Odometry.h"
#include <tf/transform_broadcaster.h>
#include <cmath>
#include <geometry_msgs/PointStamped.h>


class PubSubNode {
    private:
        // ROS node handle
        ros::NodeHandle nh_;

        ros::Subscriber odometer_sub;
        tf::TransformBroadcaster odometer_br;
        tf::Transform transform;
        tf::Quaternion q;
        nav_msgs::Odometry odom_msg;
        ros::Publisher odometer_pub;
        
        // DATA: 
        double alpha, omega, x, y, theta, deg, speed, new_theta;// position in space; alpha -> wheel angle
        double freq= 19.93; //Hz
        double steering_factor = 32;
        double length = 176.5;  //m

        

    public:
        // Constructor: sets up subscriber, publisher
        PubSubNode() {
            x= 0.0;
            y= 0.0;
            theta= 0.0;

            // Subscribe to topics with a queue size of 1000
            odometer_sub = nh_.subscribe("/speedsteer", 1000, &PubSubNode::odometerCallback, this);
            
            // Publish the Odometrymsg to the /odom topic
            odometer_pub= nh_.advertise<nav_msgs::Odometry>("/odom", 1000);
        }
    
        // Callback function for the "odom" topic
        void odometerCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {

                // Reading values from the bag
                deg= msg->point.x;   //deg
                speed= msg->point.y; //km/h

                // Conversions
                speed= speed/3.6; // speed (m/s)
                alpha= (deg/steering_factor)/180*M_PI; //wheel angle (rad)
                omega= (speed*tan(alpha))/length;
            
                // Odometry
                new_theta= theta + omega*1/freq;
                x+= speed*(1/freq)*cos(new_theta-theta);
                y+= speed*(1/freq)*sin(new_theta-theta);
                theta= new_theta;

                //TF
                transform.setOrigin(tf::Vector3(x, y, 0)); 
                q.setRPY(0,0, theta);
                transform.setRotation(q);

                odometer_br.sendTransform(tf::StampedTransform(transform, ros::Time::now(), "odom", "vehicle"));

                // ODOMETRY MSG

                odom_msg.header.stamp = ros::Time::now();
                odom_msg.header.frame_id = "odom";
                odom_msg.child_frame_id= "vehicle"; 
                odom_msg.pose.pose.position.x = x;
                odom_msg.pose.pose.position.y = y; 
                odom_msg.pose.pose.position.z = 0;

                odom_msg.pose.pose.orientation.x = q[0]; 
                odom_msg.pose.pose.orientation.y = q[1];
                odom_msg.pose.pose.orientation.z = q[2];
                odom_msg.pose.pose.orientation.w = q[3];

                odom_msg.twist.twist.linear.x = speed;
                odom_msg.twist.twist.angular.z = omega;

                odometer_pub.publish(odom_msg);
            } 
        };
    
    
    int main(int argc, char **argv) {
        ros::init(argc, argv, "odom_pub_sub");
        PubSubNode node;
        ros::spin();
        return 0;
    }