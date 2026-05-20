cmake_minimum_required (VERSION 3.8)
project(ros_camera)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")

set(CAMERA_TYPE "hik")

find_package(ament_cmake_auto REQUIRED) 
find_package(OpenCV REQUIRED)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
ament_auto_find_build_dependencies()


include_directories(
    ${SOURCE_DIR} 
    ${OpenCV_INCLUDE_DIRS} 
    /usr/include
)

if(CAMERA_TYPE STREQUAL "hik")
    include_directories(/opt/MVS/include)
    ament_auto_add_library(RosCam SHARED DIRECTORY src/hik)
    target_link_directories(RosCam PUBLIC /opt/MVS/lib/64)
    install(DIRECTORY /opt/MVS/lib/64/
        DESTINATION lib)
    target_link_libraries(RosCam MvCameraControl ${OpenCV_LIBS})    
    rclcpp_components_register_node(RosCam
       PLUGIN rmCamera::CameraNode
       EXECUTABLE camera_module)
elseif(CAMERA_TYPE STREQUAL "iray")
    include_directories(/opt/HuarayTech/MVviewer/include)
    ament_auto_add_library(RosCam SHARED DIRECTORY src/iray)
    target_link_directories(RosCam PUBLIC)
    target_link_libraries(RosCam
        ${OpenCV_LIBS} 
        /opt/HuarayTech/MVviewer/lib/libMVSDK.so)
    rclcpp_components_register_node(RosCam
        PLUGIN rmCamera::CameraNode
        EXECUTABLE camera_module)
elseif(CAMERA_TYPE STREQUAL "mdvs")

endif()

ament_auto_package(
    INSTALL_TO_SHARE
    config
    launch
    camera_matrix
)
