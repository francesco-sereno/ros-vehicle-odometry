#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include "first_project/sector_times.h"  // Custom Message
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include "cmath"

class SectorTimes {
    private: 
        ros::NodeHandle nh;
        ros::Publisher sector_pub;
        
        // Message filters per la sincronizzazione
        message_filters::Subscriber<geometry_msgs::PointStamped> speed_sub;
        message_filters::Subscriber<sensor_msgs::NavSatFix> gps_sub;
        
        // Policy di sincronizzazione: Approximate Time
        typedef message_filters::sync_policies::ApproximateTime<geometry_msgs::PointStamped, sensor_msgs::NavSatFix> SyncPolicy;
        message_filters::Synchronizer<SyncPolicy> sync;

        // ECEF type structure 
        struct Point {
            double x, y, z;
        };

        Point prev_pos, pos_now;

        // time and sectors parameters
        int current_sector = 0; 
        double sectors_time[3]= {0, 0, 0};
        double sectors_mean_speed[3]= {0, 0 ,0};
        double t0= 1574431772.153121948; // first sensor time from foxglove
        ros::Time prev_time;
        double ds= 0;
        double ds1= 0;
        double ds2= 0;

        // gps parameters 
        int a= 6378137;
        int b= 6356752;
        double e_sq= 1 - pow(b, 2)/pow(a, 2);
        double latr= 0.796200571; // these are the values from the front gps, in rad
        double lonr= 0.16198713;
        double altr= 229.0490615;
    
        double Nr= a/sqrt(1-e_sq*pow(sin(latr), 2));
        double xr= (Nr+altr)*cos(latr)*cos(lonr);
        double yr= (Nr+altr)*cos(latr)*sin(lonr);
        double zr= (Nr*(1-e_sq)+altr)*sin(latr);

    public: 
        // Constructor:
        SectorTimes()
            : 
            speed_sub(nh, "/speedsteer", 1),
            gps_sub(nh, "/swiftnav/front/gps_pose", 1),
            sync(SyncPolicy(12), speed_sub, gps_sub) // ho cambiato a 12 perché il speedsteer pubblica al doppio della frequenza e non vorrei che saltasse troppi messaggi con 10
        {

            sector_pub = nh.advertise<first_project::sector_times>("/sector_times", 50, this);

            //Coordinate di fine settore (in gradi)
            /*sectors_coord[0] = {45.630124, 9.289846};  // Fine del primo settore
            sectors_coord[1] = {45.623551, 9.287237};  // Fine del secondo settore
            sectors_coord[2] = {45.616376, 9.280819};  // Fine del terzo settore*/

            prev_time= ros::Time(0);
            prev_pos.x= 0;
            prev_pos.y= 0;
            prev_pos.z= 0;

            sync.registerCallback(boost::bind(&SectorTimes::Callback, this, _1, _2));

        }

        Point GPStoECEF(const sensor_msgs::NavSatFix::ConstPtr &msg) {

            double N, xp, yp, zp;
            Point pos;
    
            double lat_now= msg->latitude;
            double lon_now= msg->longitude;
            double alt_now= msg->altitude;
    
            // from deg to rad
            lat_now= lat_now*M_PI/180;
            lon_now= lon_now*M_PI/180;
    
            // gps to ECEF
            N= a/sqrt(1-e_sq*pow(sin(lat_now), 2));
            xp= (N+alt_now)*cos(lat_now)*cos(lon_now);
            yp= (N+alt_now)*cos(lat_now)*sin(lon_now);
            zp= (N*(1-e_sq)+alt_now)*sin(lat_now);

            pos.x= xp;
            pos.y= yp;
            pos.z= zp;

            return pos;
        }
        
        Point ECEFtoENU(Point p1) {

           double xp= p1.x;
           double yp= p1.y;
           double zp= p1.z;
        
            // ECEF to ENU position
            double x= -sin(lonr)*(xp-xr) + cos(lonr)*(yp-yr);
            double y= -sin(latr)*cos(lonr)*(xp-xr) - sin(latr)*sin(lonr)*(yp-yr) + cos(latr)*(zp-zr);
            double z= cos(latr)*cos(lonr)*(xp-xr) + cos(latr)*sin(lonr)*(yp-yr) + sin(latr)*(zp-zr);
            
            p1.x= x;
            p1.y= y;
            p1.z= z;

            return p1;
        }

        void Callback(const geometry_msgs::PointStamped::ConstPtr& speed_msg, const sensor_msgs::NavSatFix::ConstPtr& gps_msg) {

            double speed = speed_msg->point.y/3.6; //in m/s 
            double current_lat = gps_msg->latitude;
            double current_lon = gps_msg->longitude;

            ros::Time current_time= gps_msg->header.stamp;
            first_project::sector_times msg;

            if (current_lon != 0) { // if gps signal is present, does what it needs to do

                // compute delta x and y in ECEF coord
                pos_now= GPStoECEF(gps_msg);
                pos_now= ECEFtoENU(pos_now);
                double dx= pos_now.x - prev_pos.x;
                double dy= pos_now.y - prev_pos.y;
                
                // compute distance in ENU
                ds+= (sqrt(pow(dx, 2) + pow(dy, 2))); 
                
                if (current_time.toSec() <= 1574431910.043894) { //first sector end time

                    // computations
                    sectors_time[0]= current_time.toSec() - t0;  
                    current_sector= 1;
                    sectors_mean_speed[0]= ds/sectors_time[0];
    
                    // populate the message and publish it
                    msg.current_sector= current_sector;
                    msg.current_sector_time= sectors_time[0];
                    msg.current_sector_mean_speed= sectors_mean_speed[0];
                    this->sector_pub.publish(msg);

                    ds1= ds;
                }

                else if (current_time.toSec() > 1574431910.043894 && current_time.toSec() <= 1574432019.849450) { //> first end and < second sector end time

                    // computations
                    sectors_time[1]= current_time.toSec() - 1574431910.043894; 
                    current_sector= 2;
                    sectors_mean_speed[1]= (ds-ds1)/sectors_time[1];

                    // populate the message and publish it
                    msg.current_sector= current_sector;
                    msg.current_sector_time= sectors_time[1];
                    msg.current_sector_mean_speed= sectors_mean_speed[1];
                    this->sector_pub.publish(msg);

                    ds2= ds;
                }
                
                else { // third sector

                    // computations
                    sectors_time[2]= current_time.toSec() - 1574432019.849450; 
                    current_sector= 3;
                    sectors_mean_speed[2]= (ds-ds2)/sectors_time[2];

                    // populate the message and publish it
                    msg.current_sector= current_sector;
                    msg.current_sector_time= sectors_time[2];
                    msg.current_sector_mean_speed= sectors_mean_speed[2];
                    this->sector_pub.publish(msg);
                }

                prev_time= current_time;
                prev_pos= pos_now;
            }
        }
            
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "sector_times");
    SectorTimes st;
    ros::spin();
    return 0;
}