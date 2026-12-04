#pragma once
#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <memory>
#include <thread>

#include <QCoreApplication>
#include <QTimer>
#include <QObject>
#include <QElapsedTimer>
#include <rclcpp/rclcpp.hpp>
#include "fstream"
#include "communicationStructDefinition.h"

// msgs
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <lifecycle_msgs/msg/transition_event.hpp>
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "car_msgs/msg/vehicle_state_stamped.hpp"
#include "car_msgs/msg/enable_disable_cmd_stamped.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "car_msgs/msg/brake_cmd_stamped.hpp"
#include "car_msgs/msg/throttle_cmd_stamped.hpp"
#include "car_msgs/msg/steering_cmd_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include <new_route_msgs/msg/route_stamped.hpp>
#include <routegoal_msgs/msg/routegoal_stamped.hpp>
#include "std_msgs/msg/bool.hpp"
// Services
#include <lifecycle_msgs/srv/change_state.hpp>
#include "std_srvs/srv/set_bool.hpp"
#include "recorder_msgs/srv/start_recording.hpp"
#include "recorder_msgs/srv/stop_recording.hpp"
#include <rclcpp/parameter.hpp>
//#include "lifecycle_msgs/srv/get_state.hpp"

#include "../../include/routing_node_gui/mainwindow.h"

QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class Controller : public QObject, public rclcpp::Node
{
    Q_OBJECT

public:
    Controller(Ui::MainWindow *ui, QObject* parent=nullptr);
    ~Controller();
    std::string namesp;

    // Subscriber for Logging output
    rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr routing_node_log_sub; //TODO ?

// Slots: incoming signals from view -> publish to ROS topics
public slots:
    void global_slotSrv_changeState(std::string transition, std::string topic); // changeState triggered by GUI
    void RP_slotSrv_setParam(std::string nodeName, std::string variableName, double value);
    void intRP_slot_TEerror(QString pLog); // needed because timeout is in another thread and ui is not accessible from there
    void intRP_slot_TEsucces(QString pLog);
    void intRP_log_succes(QString pLog);
    void intRP_log_error(QString pLog);
    void M_slotPub_startADP(car_msgs::msg::EnableDisableCMDStamped enabledisable, double travel_speed);
    void M_slotPub_lanechangeEnable(std_msgs::msg::Int16 lane);
    void M_slotPub_sygnalReset();
    void M_sigPub_getTopics();
    void M_sigPub_stopRecord();
    void M_sigPub_record(bagData_t);
    void M_sigPub_loadFile(std::string f);

// Outgoing signals to view/transmit data of ROS topics to view
// !! no Definitions needed only Declarations !! //
signals:
    void RP_sigSub_GPS(sensor_msgs::msg::NavSatFix::SharedPtr); // ROS callback == signal to slot of GUI
    //void cb_LOG(rcl_interfaces::msg::Log::SharedPtr); //TODO?
    void RP_sigSub_TE(lifecycle_msgs::msg::TransitionEvent::SharedPtr); // callback of ROS route_planner transitionEvent topic
    void intRP_sig_TEerror(QString); // needed because timeout is in another thread and ui is not accessible from there
    void M_sigSub_gps_vel(std_msgs::msg::Float64::SharedPtr);
    void M_sigSub_vehicle_state(car_msgs::msg::VehicleStateStamped::SharedPtr);
    void M_sigSub_brakeCMD(car_msgs::msg::BrakeCMDStamped::SharedPtr);
    void M_sigSub_throttleCMD(car_msgs::msg::ThrottleCMDStamped::SharedPtr);
    void M_sigSub_SteeringCMD(car_msgs::msg::SteeringCMDStamped::SharedPtr);
    void M_sigSub_RouteMsg(new_route_msgs::msg::RouteStamped::SharedPtr);
    void M_sigSub_routegoal(routegoal_msgs::msg::RoutegoalStamped::SharedPtr);
    void M_sigSub_log(rcl_interfaces::msg::Log::SharedPtr);
    void M_slotSub_topics(std::vector<std::string>);
    void M_slotSub_fileContent(bagData_t data);


private:

    // pointer on ui for making direct changes of UI elements in the Controller
    // e.g response of a service
    Ui::MainWindow *ui;
    bool bagRecording = false;
    void readFileConfig(std::string file, std::vector<std::string>& topics, bool& hdf,bool& mcap, std::vector<std::string>& can, std::string& path, bool& error);
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr hdf_client;
    bool gotHDFService = false;
    bool hdfRecording = false;
    bool canRecording = false;


    //// Subscriber Declarations & Callbacks of ROS topics -> emit signal ////
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_navsat_fix_sub; // Callback goes directly to transmitGPS()
    rclcpp::Subscription<lifecycle_msgs::msg::TransitionEvent>::SharedPtr route_planner_transitionEvent_sub;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gps_vel_sub;
    rclcpp::Subscription<car_msgs::msg::VehicleStateStamped>::SharedPtr vehicle_state_sub;
    rclcpp::Subscription<car_msgs::msg::BrakeCMDStamped>::SharedPtr brake_CMD_sub;
    rclcpp::Subscription<car_msgs::msg::ThrottleCMDStamped>::SharedPtr throttle_CMD_sub;
    rclcpp::Subscription<car_msgs::msg::SteeringCMDStamped>::SharedPtr steering_CMD_sub;
    rclcpp::Subscription<new_route_msgs::msg::RouteStamped>::SharedPtr routeMsg_sub;
    rclcpp::Subscription<routegoal_msgs::msg::RoutegoalStamped>::SharedPtr routegoal_sub;
    rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr log_sub;
    //rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr routing_node_log_sub; //TODO ?
    // void gps_navsat_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg); // sends gps coordinates maybe for debugging

    // Publisher Declarations
    // rclcpp::Publish
    rclcpp::Publisher<car_msgs::msg::EnableDisableCMDStamped>::SharedPtr enable_disable_pub;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr travel_speed_pub;
    rclcpp::Publisher<std_msgs::msg::Int16>::SharedPtr lanechange_enable_pub;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr sygnal_reset_pub;

    // Services
    std::shared_ptr<rclcpp::Client<lifecycle_msgs::srv::ChangeState>> client_change_state_;
    std::shared_ptr<rclcpp::Client<rcl_interfaces::srv::SetParameters>> client_setParam;
    std::shared_ptr<rclcpp::Client<recorder_msgs::srv::StartRecording>> client_startRecording;
    std::shared_ptr<rclcpp::Client<recorder_msgs::srv::StopRecording>> client_stopRecording;
    std::thread srv_timeout_thr; // extra threads for the timeouts of services, otherwise main thread would be blocked
};

#endif // CONTROLLER_H