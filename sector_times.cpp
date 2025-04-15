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
        ros::Publisher pub;

        // Message filters per la sincronizzazione
        message_filters::Subscriber<geometry_msgs::PointStamped> speed_sub;
        message_filters::Subscriber<sensor_msgs::NavSatFix> gps_sub;
        
        // Policy di sincronizzazione: Approximate Time
        typedef message_filters::sync_policies::ApproximateTime<geometry_msgs::PointStamped, sensor_msgs::NavSatFix> SyncPolicy;
        message_filters::Synchronizer<SyncPolicy> sync;

        // Variabili: 
        int current_sector = 0; 
        Coordinate sectors_coord[3]; //vettore delle coordinate di fine settore


    public: 
        // Constructor:
        SectorTimes(
            : 
            speed_sub(nh, "/speedsteer", 1),
            gps_sub(nh, "/swiftnav/front/gps_pose", 1),
            sync(SyncPolicy(12), speed_sub, gps_sub) // ho cambiato a 12 perché il speedsteer pubblica al doppio della frequenza e non vorrei che saltasse troppi messaggi con 10
        ){

            sector_pub = nh.advertise<first_project::sector_times>("/sector_times", 50);

            //Coordinate di fine settore (in gradi)
            sectors_coord[0] = {45.630124, 9.289846};  // Fine del primo settore
            sectors_coord[1] = {45.623551, 9.287237};  // Fine del secondo settore
            sectors_coord[2] = {45.616376, 9.280819};  // Fine del terzo settore

            sync.registerCallback(boost::bind(SectorTimes::&Callback, this, _1, _2));

        }

        // la policy di cambio settore sarà possibile farla con i tempi esatti una volta compilato quel nodo fatto apposta e fatto andare una volta

        void Callback(const geometry_msgs::PointStamped::ConstPtr& speed_msg, const sensor_msgs::NavSatFix::ConstPtr& gps_msg){
            double speed = speed_msg->y; 
            double current_lat = gps_msg->latitude;
            double current_lon = gps_msg->longitude;
            double current_time= gps_msg.header.stamp;
            double t0= 1574431772.153121948; // il primo tempo è preso da Foxglove, inizia a contare da lì il sensore
            double sectors_time[3]= {0, 0, 0}; 
            double sectors_mean_speed[3]= {0, 0 ,0};
            int msg_counter[3]={0, 0, 0} ;
            double freq= 10; // Hz, slowest msg frequency

            if (current_lat > sectors_coord[0] && current_lon >) { //first sector 

                // computations
                sectors_time[0]= current_time - t0;  
                current_sector= 1;
                msg_counter[0]+= 1;
                sectors_mean_speed[0]= (sectors_mean_speed[0]+speed)/msg_counter; // dovrebbe reggere come ragionamento perché tanto è come se assumessimo la 
                                                                                  //  velocità costante messaggio per messaggio

                // populate the message and publish it
                sector_times.current_sector= current_sector;
                sector_times.current_sector_time= sectors_time[0];
                sector_times.current_sector_mean_speed= sectors_mean_speed[0];
                sector_times.publish(sector_times);

            }
            else if (current_lat > sectors_coord[1] && current_lat < sectors_coord[0]) { //second sector

                // computations

                sectors_time[1]= current_time - sector_times[0]; 
                current_sector= 2;
                msg_counter[1]+= 1;
                sectors_mean_speed[1]= (sectors_mean_speed[1]+speed)/msg_counter; 

                // populate the message and publish it
                sector_times.current_sector= current_sector;
                sector_times.current_sector_time= sectors_time[1];
                sector_times.current_sector_mean_speed= sectors_mean_speed[1];
                sector_times.publish(sector_times);
            }
            else if (current_lat > sectors_coord[2] && current_lat < sectors_coord[1]){ // third sector

                // computations
                sectors_time[2]= current_time - sector_times[1]; 
                current_sector= 3;
                msg_counter[2]+= 1;
                sectors_mean_speed[2]= (sectors_mean_speed[0]+speed)/msg_counter; 

                // populate the message and publish it
                sector_times.current_sector= current_sector;
                sector_times.current_sector_time= sectors_time[2];
                sector_times.current_sector_mean_speed= sectors_mean_speed[2];
                sector_times.publish(sector_times);
            }


        };
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "sector_times");
    SectorTimes st;
    ros::spin();
    return 0;
}