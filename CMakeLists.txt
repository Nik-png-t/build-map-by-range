cmake_minimum_required(VERSION 3.0.2)
project(building_map)
set(CMAKE_CXX_STANDARD 17)

set (OpenCV_DIR /home/nikita/Документы/opencv/build)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_CXX_STANDARD_REQUIRED ON)



# находим необходимые пакеты для сборки
# компоненты ROS
find_package(catkin REQUIRED COMPONENTS
  visualization_msgs
  sensor_msgs
  cv_bridge
  roscpp
  std_msgs
  image_transport)

include_directories(
  header
  ${OpenCV_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
)

# добавляем библиотеки для сборки
# библиотека постройки карты
add_library(builder_map_lib STATIC src/builder_map.cpp)

# добавляем исполняемые файлы
# нода для запуска построение карты
add_executable(builder_map_node src/builder_map_node.cpp)

# libraris link for building a map system
target_link_libraries(builder_map_node  builder_map_lib ${OpenCV_LIBS} ${catkin_LIBRARIES})