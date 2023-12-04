#include "builder_map.hpp"

BuilderMap::BuilderMap(ros::NodeHandle node): n(node){
    voxel_size = 1;
    is_point = false;
    map_size = 50;

    rosNodeInit();

    voxel_map = create_map<bool>(map_size);
    median_map = create_map<short unsigned int>(map_size);
    median_map_buffer = create_map<short unsigned int>(map_size);
    upload_map("map");
}

BuilderMap::~BuilderMap() {
    save_map("test");
    delete_map<bool>(map_size, voxel_map);
    delete_map<short unsigned int>(map_size, median_map);
    delete_map<short unsigned int>(map_size, median_map_buffer);
}

void BuilderMap::rosNodeInit(){
    cout << "Startin build map" << endl;
    marker_pub = n.advertise<visualization_msgs::Marker>("/visualization_marker", 10);
    local_pos_sub = n.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, &BuilderMap::local_posCallback, this);
    range_sub = n.subscribe<sensor_msgs::LaserScan>("/laser/scan", 10, &BuilderMap::rangeCallback, this);

    marker_msgs.action = visualization_msgs::Marker::ADD;
    marker_msgs.header.frame_id = "map";
    marker_msgs.pose.orientation.w = 0;
    marker_msgs.pose.orientation.x = 0;
    marker_msgs.pose.orientation.y = 0;
    marker_msgs.pose.orientation.z = 0;
    marker_msgs.color.a = 1.0f;
    marker_msgs.color.g = 1.0;
    
    
        marker_msgs.type = visualization_msgs::Marker::POINTS;
        marker_msgs.id = 0;

        marker_msgs.scale.x = 0.05;
        marker_msgs.scale.y = 0.05;
        marker_msgs.scale.z = 0.05;
        marker_pub.publish(marker_msgs);

        marker_msgs.type = visualization_msgs::Marker::CUBE_LIST;
        marker_msgs.id = 1;
        
        marker_msgs.scale.x = voxel_size;
        marker_msgs.scale.y = voxel_size;
        marker_msgs.scale.z = voxel_size;
        

}

void BuilderMap::local_posCallback(const geometry_msgs::PoseStamped::ConstPtr& msg){
    local_pos = *msg;
    q = msg->pose.orientation;
}

void BuilderMap::rangeCallback(const sensor_msgs::LaserScan::ConstPtr& msg){
    laser_msgs = *msg;
    send_voxels_map();
}

void BuilderMap::range_to_map(double distance, long int angle, double &x_map, double &y_map){
    double x_body = distance * cos(angle* M_PI / 180);
    double y_body = distance * sin(angle* M_PI / 180);
    double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    double yaw = atan2(siny_cosp, cosy_cosp);
    x_map = -local_pos.pose.position.x + cos(yaw) * x_body + (-sin(yaw) * y_body);
    y_map = -local_pos.pose.position.y + sin(yaw) * x_body + (cos(yaw) * y_body);
}

void BuilderMap::send_array_of_points(){
    marker_msgs.points.clear();
    for (long int i = 0; i < 360; i++){ 
        if (laser_msgs.ranges[i] != numeric_limits<sensor_msgs::Range::_range_type>::infinity() and laser_msgs.ranges[i] != -numeric_limits<sensor_msgs::Range::_range_type>::infinity()){
            geometry_msgs::Point temp; 
            range_to_map(laser_msgs.ranges[i], i, temp.x, temp.y);
            temp.z = local_pos.pose.position.z;
            marker_msgs.points.push_back(temp);
        }
    }
    marker_pub.publish(marker_msgs); 
}

void BuilderMap::send_voxels_map(){
    marker_msgs.points.clear();
    // обнуляем карту точек
    for (int i = 0; i < map_size; i++)
    {
        for (int j = 0; j < map_size; j++) {
            for (int k = 0; k < map_size; k++) {
                median_map[i][j][k] = 0;
            }
        }
    }

    
    // в маштабе карты
    double half_map_size = map_size/2;
    // z в маштабе карты
    int z = local_pos.pose.position.z*(1/voxel_size);
    // записываем каждую точку в её куб
    for (int i = 0; i < 360; i++) {
        if (laser_msgs.ranges[i] != numeric_limits<sensor_msgs::Range::_range_type>::infinity() and laser_msgs.ranges[i] != -numeric_limits<sensor_msgs::Range::_range_type>::infinity()){
            double x; double y;
            // находим положение точки на карте
            range_to_map(laser_msgs.ranges[i], i, x, y);
            // смотрим что точка влезает в карту
            if (half_map_size*voxel_size >  x && half_map_size*voxel_size > y &&\
               -half_map_size*voxel_size <= x && -half_map_size*voxel_size <= y){
                
                // прибавляем к кубу точку
                median_map[z][(int)(half_map_size+x*(1/voxel_size))][(int)(half_map_size+y*(1/voxel_size))] += 1;
            }
        }
    }
    // перебираем полученную карту
    for (int i = 0; i < map_size; i++) {
        for (int j = 0; j < map_size; j++) {
            // если в кубе больше X точек то 
            if (median_map[z][i][j] > 5){
                // записываем данные в медианую карту
                if (median_map_buffer[z][i][j] != 30){
                    median_map_buffer[z][i][j] +=1;
                    // если этот куб появляется не первый раз то добавляем его в воксельную карту
                    if (median_map_buffer[z][i][j] == 20){
                        voxel_map[z][i][j] = 1;
                    }
                }
            }
        }
    }
    /// сообщение может быть нашей воксельной картой
    // вставляем в сообщение воксельную карту
    for (int i = 0; i < map_size; i++) {
        for (int j = 0; j < map_size; j++) {
            for (int k = 0; k < map_size; k++) {
                if (voxel_map[i][j][k]){
                    geometry_msgs::Point temp; 
                    temp.y = -(j-half_map_size)*voxel_size;
                    temp.x = (k-half_map_size)*voxel_size;
                    temp.z = (double) i*voxel_size;
                    marker_msgs.points.push_back(temp);
                }
            }
        }
    }
    // отправляем сообщение
     marker_pub.publish(marker_msgs);
     // сохраняем карту
     
}

void BuilderMap::save_map(string filename){
    // ../maps/
    string path = "" + filename + ".txt";
    ofstream file("/home/docker/add_map/map.txt");
    cout << "Saving map" << endl;
    if (!file.is_open()) // если файл не открыт
        cout << "Файл не может быть открыт!\n"; // сообщить об этом
    file << map_size;
    for (int i = 0; i < map_size; i++) {
        for (int j = 0; j < map_size; j++) {
            for (int k = 0; k < map_size; k++) {
                file << " " << voxel_map[i][j][k];
            }
        }
    }
    cout << path;
    file.close();
}

void BuilderMap::upload_map(string filename){
    string path = "/home/docker/add_map/" + filename + ".txt";
    fstream file;
    cout << "Uploading map " << endl;
    file.open(path);
    file >> map_size;
    for (int i = 0; i < map_size; i++) {
        for (int j = 0; j < map_size; j++) {
            for (int k = 0; k < map_size; k++) {
                file >> voxel_map[i][j][k];
            }
        }
    }
    file.close();
}

template <class T>
T ***BuilderMap::create_map(const size_t size){
    T*** map = new T**[size];
    for (int i = 0; i < size; i++)
    {
        map[i] = new T*[size];
        for (int j = 0; j < size; j++) {
            map[i][j] = new T[size];
            for (int k = 0; k < size; k++) {
                map[i][j][k] = 0;
            }
        }
    }
    return map;
}

template<class T>
void BuilderMap::delete_map(const size_t size, T***map){
    for (int i = 0; i < size; i++)
    {
        for (int j = 0; j < size; j++) {
            delete[] map[i][j];
        }
        delete[] map[i];
    }
 
    delete[] map;
}



