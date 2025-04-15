// node to get the time of when the car switches from one sector to another

#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>

void callback(const sensor_msgs::NavSatFix::ConstPtr &msg) {

    double lat= msg->latitude;
    double lon= msg->longitude;
    float time= msg.header.stamp;
    int sector= 0;

    if (lat == 45.630124 && lon == 9.289846) || 
       (lat == 45.623551 && lon == 9.287237) ||
       (lat == 45.616376 && lon == 9.280819) 
       {
        sector+= 1;
        ROS_INFO("Time istant of end of sector %d is: %f", &sector, &time);
       } 
}

int main(int argc, char **argv){

	ros::init(argc, argv, "get_times"); //, ros::init_options::AnonymousName);
	ros::NodeHandle n;

    ros::Subscriber sub= n.subscribe("/swiftnav/front/gps_pose", 50, &callback);

	ros::spin();

  	return 0;
}