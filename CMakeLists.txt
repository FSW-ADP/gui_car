cmake_minimum_required(VERSION 3.5)
project(adp_gui)

# By default the system Qt5 (installed via rosdep: qtbase5-dev, qtdeclarative5-dev) is used.
# Only when using a separately installed Qt, pass its lib folder so the GUI finds it at runtime
# (otherwise: "version `Qt_5.15' not found"), e.g.:
#   colcon build --cmake-args -DQT_LIB_DIR=$HOME/Qt/5.15.2/gcc_64/lib -DCMAKE_PREFIX_PATH=$HOME/Qt/5.15.2/gcc_64
set(QT_LIB_DIR "" CACHE PATH "Lib folder of a custom Qt installation (empty = system Qt)")
if(QT_LIB_DIR)
  set(CMAKE_INSTALL_RPATH "${QT_LIB_DIR}")
endif()

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
#find_package(libros2qt REQUIRED)

set(CMAKE_INCLUDE_CURRENT_DIR ON)
set(CMAKE_AUTOMOC ON)

### form Qt orig project ###
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)
### ###

find_package(Qt5 COMPONENTS Core Widgets REQUIRED)
# QML
find_package(Qt5 COMPONENTS Quick QuickWidgets Qml REQUIRED)

find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(car_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(new_route_msgs REQUIRED)
find_package(routegoal_msgs REQUIRED)
find_package(recorder_msgs REQUIRED)

# find_package(Qt${QT_VERSION_MAJOR} COMPONENTS Widgets REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

set(MY_GUI_SRCS
    # create connections between View and Controller
    src/routing_node_gui/main.cpp

    # View
    src/routing_node_gui/mainwindow.cpp
    include/routing_node_gui/mainwindow.h
    src/routing_node_gui/mainwindow.ui

    # Resources
    # res.qrc contains the path to each image
    # because of autorcc ON the images are added to compilation automatically
    # the file should be edited with the QT-Designer when editing the .ui file: label -> pixmap -> select resource and/or scaledContent = true
    src/routing_node_gui/resources/images/res.qrc
    # QML
    src/routing_node_gui/resources/mapviewer/mapviewer.qrc

    # Controller
    src/routing_node_gui/controller.cpp
    include/routing_node_gui/controller.h

    # libros2qt for merging Qt and ROS into one Thread
    src/libros2qt/qt_executor.cpp
    include/libros2qt/qt_executor.h
)

add_executable(${PROJECT_NAME} ${MY_GUI_SRCS})

# ROS
ament_target_dependencies(${PROJECT_NAME} rclcpp std_msgs routegoal_msgs geometry_msgs nav_msgs new_route_msgs sensor_msgs ackermann_msgs car_msgs rcl_interfaces builtin_interfaces lifecycle_msgs std_srvs recorder_msgs)

# Qt specific
target_link_libraries(${PROJECT_NAME} Qt5::Core Qt5::Widgets Qt5::Quick Qt5::QuickWidgets)

#
install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
