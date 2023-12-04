#include <iostream>
#include <ros/ros.h>
#include <opencv2/opencv.hpp>
//#include "sensor_msgs/Image.h"
//#include "image_transport/image_transport.h"
//#include <cv_bridge/cv_bridge.h>
//#include <sensor_msgs/image_encodings.h>
#include <geometry_msgs/PoseStamped.h>
#include "sensor_msgs/Range.h"
#include "sensor_msgs/Imu.h"
#include "sensor_msgs/LaserScan.h"
#include <visualization_msgs/Marker.h>
#include <fstream>
//#include <opencv2/imgproc/imgproc.hpp>
//#include <opencv2/highgui/highgui.hpp>
//#include <random>
//#include <opencv2/imgproc.hpp>

using namespace std;
using namespace cv;

/*collects information from sensors 
and converts it into a map of the area */
class BuilderMap{
        double                                              voxel_size;
        size_t                                              map_size;
        ros::NodeHandle                                     n;
        ros::Subscriber                                     range_sub;
        ros::Subscriber                                     local_pos_sub;
        ros::Publisher                                      map_pub;
        ros::Publisher                                      marker_pub;
        geometry_msgs::PoseStamped                          local_pos;
        visualization_msgs::Marker                          marker_msgs;
        sensor_msgs::LaserScan                              laser_msgs;
        double                                              local_orientation_w, x_point, y_point;
        std::vector<geometry_msgs::Point>                   points;
        geometry_msgs::Quaternion                           q;
        bool                                                is_point;
        bool***                                             voxel_map;
        unsigned short int***                               median_map;
        unsigned short int***                               median_map_buffer;
    public:
        ~BuilderMap();
        BuilderMap(ros::NodeHandle n);
        void rosNodeInit();
        void rangeCallback(const sensor_msgs::LaserScan::ConstPtr& msg);
        void local_posCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
        void send_voxels_map();
        void send_array_of_points();
        void range_to_map(double distance, long int angle, double &x_map, double &y_map);
        template <class T>
        T*** create_map(size_t size);
        template <class T>
        void delete_map(const size_t size, T***map);
        void save_map(string filename);
        void upload_map(string filename);
};

