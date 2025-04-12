#include "ros/ros.h"
#include "sensor_msgs/NavSatFix.h"
#include "nav_msgs/Odometry.h"
#include "tf/transform_broadcaster.h"
#include "cmath"

class GpsOdometer {
    private: 
    ros::NodeHandle nh;
    ros::Subscriber gps_sub; 
    ros::Publisher gps_pub;
    tf::Quaternion q;
    nav_msgs::Odometry odom_msg;
    tf::Transform transform;
    tf::TransformBroadcaster gps_odom_br;

    // PARAMETERS: 
    int a= 6378137;
    int b= 6356752;
    double e_sq= 1 - b^2/a^2;
    double latr= 0.796200571; // these are the values from the front gps, in rad
    double lonr= 0.16198713;
    double altr= 3.99766027;

    double Nr= a/sqrt(1-e_sq*pow(sin(latr), 2));
    double xr= (Nr+altr)*cos(latr)*cos(lonr);
    double yr= (Nr+altr)*cos(latr)*sin(lonr);
    double zr= (Nr*(1-e_sq)+altr)*sin(latr);

    double last_x= 0;
    double last_y= 0;

    public: 

    GpsOdometer() {

        // SUBSCRIBER: 
        gps_sub = nh.subscribe("/swiftnav/front/gps_pose", 50, &GpsOdometer::gpsCallback, this);
         
        // PUBLISHER:
        gps_pub = nh.advertise<nav_msgs::Odometry>("/gps_odom", 50);
    }


    void gpsCallback(const sensor_msgs::NavSatFix::ConstPtr &msg){

        double N, xp, yp, zp, x, y, z, theta;

        double lat_now= msg->latitude;
        double lon_now= msg->longitude;
        double alt_now= msg->altitude;

        // from deg to rad
        lat_now= lat_now*M_PI/180;
        lon_now= lon_now*M_PI/180;
        alt_now= alt_now*M_PI/180;

        // gps to ECEF
        N= a/sqrt(1-e_sq*pow(sin(lat_now), 2));
        xp= (N+alt_now)*cos(lat_now)*cos(lon_now);
        yp= (N+alt_now)*cos(lat_now)*sin(lon_now);
        zp= (N*(1-e_sq)+alt_now)*sin(lat_now);

        // ECEF to ENU position
        x= -sin(lonr)*(xp-xr) + cos(lonr)*(yp-yr);
        y= -sin(latr)*cos(lonr)*(xp-xr) - sin(latr)*sin(lonr)*(yp-yr) + cos(latr)*(zp-zr);
        z= cos(latr)*cos(lonr)*(xp-xr) + cos(latr)*sin(lonr)*(yp-yr) + sin(latr)*(zp-zr);

        // orientation 
        theta = atan2(y - last_y, x - last_x);
        last_x = x;
        last_y = y;

        // tf publishing
        transform.setOrigin(tf::Vector3(x, y, 0)); 
        q.setRPY(0,0, theta);
        transform.setRotation(q);

        gps_odom_br.sendTransform(tf::StampedTransform(transform, ros::Time::now(), "gps-odom", "vehicle"));

        // publish message
        odom_msg.header.stamp = ros::Time::now();
        odom_msg.header.frame_id = "gps_odom";
        odom_msg.child_frame_id= "vehicle"; 
        odom_msg.pose.pose.position.x = x;
        odom_msg.pose.pose.position.y = y; 
        odom_msg.pose.pose.position.z = 0;

        odom_msg.pose.pose.orientation.x = q[0]; 
        odom_msg.pose.pose.orientation.y = q[1];
        odom_msg.pose.pose.orientation.z = q[2];
        odom_msg.pose.pose.orientation.w = q[3];

        gps_pub.publish(odom_msg);
    }
};


int main(int argc, char **argv) {
    ros::init(argc, argv, "odom_pub_sub");
    GpsOdometer node;
    ros::spin();
    return 0;
}
