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

    public: 

    GpsOdometerFront() {

        // SUBSCRIBER: 
        gps_sub_f = nh.subscribe("/swiftnav/front/gps_pose", 50, &GpsOdometer::gpsCallback, this);
        gps_sub_r = nh.subscribe("/swiftnav/rear/gps_pose", 50, &GpsOdometer::gpsCallback, this);

        // PUBLISHER:
        gps_pub_f = nh.advertise<nav_msgs::Odometry>("/gps_odom", 50);
    }


    void gpsCallback(const sensor_msgs::NavSatFix::ConstPtr &msg){

        double N, xp, yp, zp, x, y, z;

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
        dy_f= ;
        dx_f= ;
        dy_r= ;
        dx_r= ;
    }

};



int main(int argc, char **argv) {
    ros::init(argc, argv, "odom_pub_sub");
    GpsOdometer node;
    ros::spin();
    return 0;
}
