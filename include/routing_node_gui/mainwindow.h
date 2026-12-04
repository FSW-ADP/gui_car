#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <string>

// msgs
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rcl_interfaces/msg/parameter_event.hpp> //TODO
#include <lifecycle_msgs/msg/transition_event.hpp>
#include "car_msgs/msg/vehicle_state_stamped.hpp"
#include "car_msgs/msg/enable_disable_cmd_stamped.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "car_msgs/msg/brake_cmd_stamped.hpp"
#include "car_msgs/msg/throttle_cmd_stamped.hpp"
#include "car_msgs/msg/steering_cmd_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include <new_route_msgs/msg/route_stamped.hpp>
#include "std_msgs/msg/int16.hpp"
#include <routegoal_msgs/msg/routegoal_stamped.hpp>
#include "filesystem"
#include "communicationStructDefinition.h"
QT_BEGIN_NAMESPACE
namespace Ui { class MainWindow; }
QT_END_NAMESPACE

class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();
    Ui::MainWindow *ui;

private:
    void showLogs();
    void showLastLog();
    void printLog(rcl_interfaces::msg::Log log);
    enum laneTypes_enum { NORMAL, EMERGENCY, MOTORWAY_ACCES, MOTORWAY_EXIT }; // for route_message 0 = normal, 1 = em, 2 = ma, 3 = me

public slots:
    // GUI Interface / events emitted by Qt GUI i.e. Button clicks
    void cb_rp_activateBtns(bool is_checked);
    void faster5Btn_clicked();
    void faster10Btn_clicked();
    void set_100();
    void slower5Btn_clicked();
    void slower10Btn_clicked();
    void set_0();
    void Start_gpsGoal_clicked();
    void Stop_gpsGoal_clicked();
    void lanechange_left_btn_clicked();
    void lanechange_right_btn_clicked();
    void lane_0_btn_clicked();
    void lane_1_btn_clicked();
    void lane_2_btn_clicked();
    void lane_3_btn_clicked();
    void sygnal_reset_clicked();
    void list_selection_changed();
    void list_level_changed();
    void log_btn_clicked();
    void add_topic_clicked();
    void record_clicked();
    void tab_changed(int);
    void loadFile_clicked();
    void refreshFile_clicked();
    void bagRefresh_clicked();
    void logPath_clicked();
    void refreshCan_clicked();

    // trigger lifecycle transitions with GUI Buttons
    void btn_rp_changeStateConfigure();
    void btn_rp_changeStateActivate();
    void btn_rp_changeStateDeactivate();
    void btn_rp_changeStateCleanup();

    // incoming topics/signals from Controller
    void RP_slotSub_GPS(sensor_msgs::msg::NavSatFix::SharedPtr gps);
    void RP_slotSub_LOG(rcl_interfaces::msg::Log::SharedPtr log);
    void RP_slotSub_TE(lifecycle_msgs::msg::TransitionEvent::SharedPtr te);
    void M_slotSub_vehicle_state(car_msgs::msg::VehicleStateStamped::SharedPtr vehicle);
    void M_slotSub_gps_vel(std_msgs::msg::Float64::SharedPtr);
    void M_slotSub_brakeCMD(car_msgs::msg::BrakeCMDStamped::SharedPtr);
    void M_slotSub_throttleCMD(car_msgs::msg::ThrottleCMDStamped::SharedPtr);
    void M_slotSub_SteeringCMD(car_msgs::msg::SteeringCMDStamped::SharedPtr);
    void M_slotSub_RouteMsg(new_route_msgs::msg::RouteStamped::SharedPtr);
    void M_slotSub_routegoal(routegoal_msgs::msg::RoutegoalStamped::SharedPtr);
    void M_slotSub_log(rcl_interfaces::msg::Log::SharedPtr log);
    void M_slotSub_topics(std::vector<std::string>);
    void M_slotSub_fileContent(bagData_t data);

signals:
    // signals for sending to Controller
    void global_sigSrv_changeState(std::string, std::string); // route_planner emit change state
    void RP_sigSrv_setParam(std::string, std::string, double); // route_planner emit change state
    void M_sigPub_enabledisable(car_msgs::msg::EnableDisableCMDStamped, double);
    void M_sigPub_lanechangeEnable(std_msgs::msg::Int16);
    void M_sigPub_to_lat_goal(rcl_interfaces::msg::ParameterEvent);
    void M_sigPub_to_lon_goal(rcl_interfaces::msg::ParameterEvent);
    void M_sigPub_to_laneletID_goal(rcl_interfaces::msg::ParameterEvent);
    void M_sigPub_sygnalReset();
    void M_sigPub_record(bagData_t);
    void M_sigPub_stopRecord();
    void M_sigPub_getTopics();
    void M_sigPub_log();
    void M_sigPub_loadFile(std::string);


};
#endif // MAINWINDOW_H
