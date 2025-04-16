#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <sensor_msgs/NavSatFix.h>
#include "first_project/sector_times.h"  // Custom Message
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

struct Coordinate {
    double lat;
    double lon;
};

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

        // Variabili: 
        int current_sector = 0; 
        Coordinate sectors_coord[3]; //vettore delle coordinate di fine settore
        double sectors_time[3]= {0, 0, 0}; 

    public: 
        // Constructor:
        SectorTimes()
            : 
            speed_sub(nh, "/speedsteer", 1),
            gps_sub(nh, "/swiftnav/front/gps_pose", 1),
            sync(SyncPolicy(12), speed_sub, gps_sub) // ho cambiato a 12 perché il speedsteer pubblica al doppio della frequenza e non vorrei che saltasse troppi messaggi con 10
        {

            sector_pub = nh.advertise<first_project::sector_times>("/sector_times", 50);

            //Coordinate di fine settore (in gradi)
            /*sectors_coord[0] = {45.630124, 9.289846};  // Fine del primo settore
            sectors_coord[1] = {45.623551, 9.287237};  // Fine del secondo settore
            sectors_coord[2] = {45.616376, 9.280819};  // Fine del terzo settore*/

            sync.registerCallback(boost::bind(&SectorTimes::Callback, this, _1, _2));

        }

        void Callback(const geometry_msgs::PointStamped::ConstPtr& speed_msg, const sensor_msgs::NavSatFix::ConstPtr& gps_msg) {

            double speed = speed_msg->point.y/3.6; //in m/s 
            double current_lat = gps_msg->latitude;
            double current_lon = gps_msg->longitude;

            ros::Time current_time= gps_msg->header.stamp;
            first_project::sector_times msg;
            double t0= 1574431772.153121948; // il primo tempo è preso da Foxglove, inizia a contare da lì il sensore

            double msg_counter[3]={0, 0, 0};
            double sectors_mean_speed[3]= {0, 0 ,0};

            if (current_time.toSec() <= 1574431910.043894 ) { //first sector end time

                // computations
                sectors_time[0]= current_time.toSec() - t0;  
                current_sector= 1;
                msg_counter[0]+= 1;
                sectors_mean_speed[0]= (sectors_mean_speed[0]+speed)/msg_counter[0]; // dovrebbe reggere come ragionamento perché tanto è come se assumessimo la 
                                                                                     //  velocità costante messaggio per messaggio

                // populate the message and publish it

                msg.current_sector= current_sector;
                msg.current_sector_time= sectors_time[0];
                msg.current_sector_mean_speed= sectors_mean_speed[0];
                sector_pub.publish(msg);

            }
            else if (current_time.toSec() > 1574431910.043894 && current_time.toSec() <= 1574432019.849450 ) { //second sector end time

                // computations

                sectors_time[1]= current_time.toSec() - sectors_time[0]; 
                current_sector= 2;
                msg_counter[1]+= 1;
                sectors_mean_speed[1]= (sectors_mean_speed[1]+speed)/msg_counter[1]; 

                // populate the message and publish it
                msg.current_sector= current_sector;
                msg.current_sector_time= sectors_time[1];
                msg.current_sector_mean_speed= sectors_mean_speed[1];
                sector_pub.publish(msg);
            }
            else { // third sector

                // computations
                sectors_time[2]= current_time.toSec() - sectors_time[1]; 
                current_sector= 3;
                msg_counter[2]+= 1;
                sectors_mean_speed[2]= (sectors_mean_speed[0]+speed)/msg_counter[2]; 

                // populate the message and publish it
                
                msg.current_sector= current_sector;
                msg.current_sector_time= sectors_time[2];
                msg.current_sector_mean_speed= sectors_mean_speed[2];
                sector_pub.publish(msg);
            }
        }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "sector_times");
    SectorTimes st;
    ros::spin();
    return 0;
}