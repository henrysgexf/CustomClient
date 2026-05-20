cmake_minimum_required(VERSION 3.8)
project(robot_sender)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
# 不需要 rclcpp_components
find_package(doorlock_sniper REQUIRED) 
find_package(Protobuf REQUIRED)

# 生成 protobuf 代码
set(PROTO_FILES proto/custom_byte_block.proto)
# 生成 proto 文件
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${CMAKE_CURRENT_SOURCE_DIR}/proto/custom_byte_block.proto)

# 普通可执行文件
add_executable(sender_node src/sender_node.cpp ${PROTO_SRCS})
ament_target_dependencies(sender_node rclcpp doorlock_sniper)
target_link_libraries(sender_node ${Protobuf_LIBRARIES})

# 添加头文件目录（包括自己写的头文件和 protobuf 生成的头文件）
target_include_directories(sender_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_BINARY_DIR}
)

# 安装
install(TARGETS sender_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()