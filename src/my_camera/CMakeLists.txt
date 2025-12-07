cmake_minimum_required(VERSION 3.0.2)
project(my_camera)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  camera_info_manager
  image_transport
  rospy
  sensor_msgs
  # --- THÊM MỚI CHO C++ VÀ MESSAGE ---
  roscpp
  cv_bridge
  std_msgs
  message_generation
)

# --- THÊM MỚI: TÌM THƯ VIỆN OPENCV VÀ ZBAR ---
find_package(OpenCV REQUIRED)
# --- Tìm PkgConfig (công cụ tìm thư viện tiêu chuẩn của Linux) ---
find_package(PkgConfig REQUIRED)

# --- Yêu cầu PkgConfig tìm ZBar (nó sẽ tìm tệp zbar.pc) ---
# Thao tác này sẽ tự động tạo các biến ZBAR_INCLUDE_DIRS và ZBAR_LIBRARIES
pkg_check_modules(ZBAR REQUIRED zbar)


################################################
## Declare ROS messages, services and actions ##
################################################

# --- THÊM MỚI: BỎ COMMENT VÀ THÊM MESSAGE CỦA BẠN ---
## Generate messages in the 'msg' folder
add_message_files(
   FILES
   BarcodeData.msg
)

# --- THÊM MỚI: BỎ COMMENT ĐỂ TẠO MESSAGE ---
## Generate added messages and services with any dependencies listed here
generate_messages(
   DEPENDENCIES
   std_msgs
)

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################
# (Không thay đổi, giữ nguyên phần này)
# generate_dynamic_reconfigure_options(
#   cfg/DynReconf1.cfg
#   cfg/DynReconf2.cfg
# )

###################################
## catkin specific configuration ##
###################################
catkin_package(
  INCLUDE_DIRS include  # Bỏ comment
#  LIBRARIES my_camera
  CATKIN_DEPENDS 
    camera_info_manager 
    image_transport 
    rospy 
    sensor_msgs
    # --- THÊM MỚI CHO C++ VÀ MESSAGE RUNTIME ---
    roscpp
    cv_bridge
    std_msgs
    message_runtime
#  DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
include_directories(
  include # Bỏ comment
  ${catkin_INCLUDE_DIRS}
  # --- THÊM MỚI: ĐƯỜNG DẪN INCLUDE CỦA OPENCV VÀ ZBAR ---
  ${OpenCV_INCLUDE_DIRS}
  ${ZBAR_INCLUDE_DIRS}
)

## Declare a C++ library
# add_library(${PROJECT_NAME}
#   src/${PROJECT_NAME}/my_camera.cpp
# )
# add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})


# --- THÊM MỚI: KHAI BÁO NODE C++ "vision_node" ---
## Declare a C++ executable
add_executable(vision_node src/vision_node.cpp)

## Add cmake target dependencies of the executable
## Đảm bảo message được tạo TRƯỚC KHI biên dịch node
add_dependencies(vision_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(vision_node ${PROJECT_NAME}_generate_messages_cpp) # Rất quan trọng!

## Specify libraries to link a library or executable target against
target_link_libraries(vision_node
   ${catkin_LIBRARIES}
   # --- THÊM MỚI: LINK THƯ VIỆN OPENCV VÀ ZBAR ---
   ${OpenCV_LIBRARIES}
   ${ZBAR_LIBRARIES}
)

#############
## Install ##
#############

# (Không thay đổi, giữ nguyên phần này)
## Mark executable scripts (Python etc.) for installation
# catkin_install_python(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables for installation
# install(TARGETS ${PROJECT_NAME}_node
#   RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

# ... (Giữ nguyên phần còn lại của tệp)
