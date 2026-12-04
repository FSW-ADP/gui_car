#include "../../include/routing_node_gui/controller.h"
#include <QDebug>
#include <QThread>

#include <chrono>
#include <sys/wait.h>

// needed for pointer to ui
#include "./ui_mainwindow.h"

using namespace rclcpp;
using namespace std::chrono_literals;
using std::placeholders::_1;


Controller::Controller(Ui::MainWindow *pui, QObject *parent):
    QObject (parent),
    Node("adp_gui")
{
    this->ui = pui;

    // subscriber directly bind to signal
    gps_navsat_fix_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>("gps/fix", 1, std::bind(&Controller::RP_sigSub_GPS, this, _1)); //gps_navsat_callback
    route_planner_transitionEvent_sub = this->create_subscription<lifecycle_msgs::msg::TransitionEvent>("RP/transition_event", 1, std::bind(&Controller::RP_sigSub_TE, this, _1));
    gps_vel_sub = this->create_subscription<std_msgs::msg::Float64>("gps/velocity", 1, std::bind(&Controller::M_sigSub_gps_vel, this, _1)); //gps_vel
    vehicle_state_sub = this->create_subscription<car_msgs::msg::VehicleStateStamped>("vehicle_state", 1, std::bind(&Controller::M_sigSub_vehicle_state, this, _1));
    brake_CMD_sub = this->create_subscription<car_msgs::msg::BrakeCMDStamped>("brake", 1, std::bind(&Controller::M_sigSub_brakeCMD, this, _1)); //break CMD
    throttle_CMD_sub = this->create_subscription<car_msgs::msg::ThrottleCMDStamped>("throttle", 1, std::bind(&Controller::M_sigSub_throttleCMD, this, _1)); //throttle CMD
    steering_CMD_sub = this->create_subscription<car_msgs::msg::SteeringCMDStamped>("steering_angle", 1, std::bind(&Controller::M_sigSub_SteeringCMD, this, _1)); //steering angle CMD
    routeMsg_sub = this->create_subscription<new_route_msgs::msg::RouteStamped>("local/route", 1, std::bind(&Controller::M_sigSub_RouteMsg, this, _1)); //route msg
    routegoal_sub = this->create_subscription<routegoal_msgs::msg::RoutegoalStamped>("routegoal", 1, std::bind(&Controller::M_sigSub_routegoal, this, _1));
    log_sub = this->create_subscription<rcl_interfaces::msg::Log>("/rosout2", 1, std::bind(&Controller::M_sigSub_log, this, _1));
// routing_node_log_sub = this->create_subscription<rcl_interfaces::msg::Log>("route_planning/rosout", 1, std::bind(&Controller::transmitLOG, this, _1)); //TODO ?

    // Publisher slots
    enable_disable_pub = this->create_publisher<car_msgs::msg::EnableDisableCMDStamped>("enable_disable", 1);
    travel_speed_pub = this->create_publisher<std_msgs::msg::Float64>("travel_speed", 1);
    lanechange_enable_pub = this->create_publisher<std_msgs::msg::Int16>("lanechange_enable", 1);
    sygnal_reset_pub = this->create_publisher<std_msgs::msg::Bool>("sygnal/reset", 1);

    // Services
    // client_change_state_ = this->create_client<lifecycle_msgs::srv::ChangeState>("/lc_route_planning/change_state"); //todo ?
    client_startRecording = this->create_client<recorder_msgs::srv::StartRecording>("/startRecording");
    client_stopRecording = this->create_client<recorder_msgs::srv::StopRecording>("/stopRecording");

    namesp = this->get_namespace();
    if(namesp != "/"){
        namesp += "/";
    }
    namesp = namesp.substr(1, namesp.size());
}

Controller::~Controller(){
    M_sigPub_stopRecord();
    using namespace std::chrono_literals;
    std::this_thread::sleep_for(1s);
}


void Controller::intRP_slot_TEerror(QString pLog)  {
    ui->tb_routing_node_log->moveCursor(QTextCursor::End);
    ui->tb_routing_node_log->textCursor().insertHtml(QString("<br><font color=\"red\">") + pLog + QString("</font>"));
    ui->tb_routing_node_log->moveCursor(QTextCursor::End);
}

void Controller::intRP_slot_TEsucces(QString pLog)  {
    ui->tb_routing_node_log->moveCursor(QTextCursor::End);
    ui->tb_routing_node_log->textCursor().insertHtml(QString("<br><font color=\"green\">") + pLog + QString("</font>"));
    ui->tb_routing_node_log->moveCursor(QTextCursor::End);
}

void Controller::intRP_log_succes(QString pLog)  {
    ui->tb_global_log->moveCursor(QTextCursor::End);
    ui->tb_global_log->textCursor().insertHtml(QString("<br><font color=\"green\">") + pLog + QString("</font>"));
    ui->tb_global_log->moveCursor(QTextCursor::End);
}

void Controller::intRP_log_error(QString pLog)  {
    ui->tb_global_log->moveCursor(QTextCursor::End);
    ui->tb_global_log->textCursor().insertHtml(QString("<br><font color=\"red\">") + pLog + QString("</font>"));
    ui->tb_global_log->moveCursor(QTextCursor::End);;
}

void Controller::M_slotPub_startADP(car_msgs::msg::EnableDisableCMDStamped enabledisable, double travel_speed) {
    enabledisable.header.stamp = this->get_clock()->now();
    enable_disable_pub->publish(enabledisable);
    std_msgs::msg::Float64 speed;
    speed.data = travel_speed;
    travel_speed_pub->publish(speed);
}
void Controller::M_slotPub_lanechangeEnable(std_msgs::msg::Int16 lane) {
    lanechange_enable_pub->publish(lane);
}

void Controller::M_slotPub_sygnalReset(){
    auto tmp = std_msgs::msg::Bool();
    tmp.data = true;
    sygnal_reset_pub->publish(tmp);
    //tmp.data = false;
    //sygnal_reset_pub->publish(tmp);
}

///// Slots (signals emitted from GUI) /////
/**
 * @brief universal slot for changing the status of any lifecycle node
 * 
 * @param transition 
 * @param topic 
 */
void Controller::global_slotSrv_changeState(std::string transition, std::string topic) {
    // init service for changing State
    auto request = std::make_shared<lifecycle_msgs::srv::ChangeState::Request>();
    if(transition == "configure") {
        request->transition.id = lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE;
    } else if(transition == "activate") {
        request->transition.id = lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE;
    } else if(transition == "deactivate") {
        request->transition.id = lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE;
    } else if(transition == "cleanup") {
        request->transition.id = lifecycle_msgs::msg::Transition::TRANSITION_CLEANUP;
    }

    //auto thread_string = "Srv. THREAD " + std::to_string(std::hash<std::thread::id>()(std::this_thread::get_id()));
    //RCLCPP_INFO(this->get_logger(), thread_string);

    if(topic == "RP") { // alias for route_planner
        topic = "RP/change_state"; // maybe defined in config file/launch file
    }

    client_change_state_ = this->create_client<lifecycle_msgs::srv::ChangeState>(topic);

    // disable btns while waiting for response
    ui->cb_rp_activateBtns->setEnabled(false);
    ui->cb_rp_activateBtns->setChecked(false);

    // waiting for availability in a detached thread, so it does not stop the main/GUI thread
    {
        srv_timeout_thr = std::thread([this](){
            if (!client_change_state_->wait_for_service(1s)) {
                RCLCPP_ERROR(get_logger(), "Service %s is not available.", client_change_state_->get_service_name());
                // ui is not available from another thread so we need to use signal and slot to queue this into the main thread
                emit intRP_sig_TEerror(client_change_state_->get_service_name() + QString(" is not available."));
                ui->cb_rp_activateBtns->setChecked(true);
                ui->cb_rp_activateBtns->setEnabled(true);
                return;
            }
        });
        srv_timeout_thr.detach(); // detach so that the main thread continues
    } //thread handle is destroyed here, as it goes out of scope

    // callback for response of request
    using ServiceResponseFuture = rclcpp::Client<lifecycle_msgs::srv::ChangeState>::SharedFuture;
    auto lc_callback =
        [this](ServiceResponseFuture future_result) {

            //auto curr_thread = "Srv. THREAD Callback: " + std::to_string(std::hash<std::thread::id>()(std::this_thread::get_id()));
            //RCLCPP_INFO(this->get_logger(), curr_thread);

            // GUI gets current status over the subscription of TransitionEvent topic

            ui->cb_rp_activateBtns->setChecked(true);
            ui->cb_rp_activateBtns->setEnabled(true);

            if (future_result.get()->success) {
                RCLCPP_INFO(get_logger(), "Transition successfully triggered.");
                intRP_slot_TEsucces(QString("Transition successfully triggered. "));
                return;
            } else {
                RCLCPP_WARN(get_logger(), "Failed to trigger transition ");
                intRP_slot_TEerror(QString("Failed to trigger transition "));
                return;
            }
        };

    // send the request with callback as response so the main thread can continue working
    client_change_state_->async_send_request(request, lc_callback);
}

void Controller::RP_slotSrv_setParam(std::string nodeName, std::string variableName, double value) {
    // init service for changing State
    auto parameters_client = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    rcl_interfaces::msg::Parameter param;
    if(variableName == "routing.to_lat") {
        param.name = variableName;
        param.value.double_value = value;
        param.value.type = 3;
    }
    else if(variableName == "routing.to_lon") {
        param.name = variableName;
        param.value.double_value = value;
        param.value.type = 3;
    }
    else if(variableName == "routing.to_lanelet_id") {
        param.name = variableName;
        param.value.integer_value = (int)value;
        param.value.type = 2;
    }
    parameters_client->parameters.emplace_back(param);
    std::cout << "/" + namesp + nodeName+"/set_parameters" << std::endl;
    client_setParam = this->create_client<rcl_interfaces::srv::SetParameters>("/" + namesp + nodeName+"/set_parameters");

    // waiting for availability in a detached thread, so it does not stop the main/GUI thread
    {
        srv_timeout_thr = std::thread([this](){
            if (!client_setParam->wait_for_service(1s)) {
                RCLCPP_ERROR(get_logger(), "Service %s is not available.", client_setParam->get_service_name());
                // ui is not available from another thread so we need to use signal and slot to queue this into the main thread
                emit intRP_sig_TEerror(client_setParam->get_service_name() + QString(" is not available."));
                return;
            }
        });
        srv_timeout_thr.detach(); // detach so that the main thread continues
    } //thread handle is destroyed here, as it goes out of scope

    // callback for response of request
    using ServiceResponseFuture = rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture;
    auto lc_callback = [this](ServiceResponseFuture future_result) {

        //auto curr_thread = "Srv. THREAD Callback: " + std::to_string(std::hash<std::thread::id>()(std::this_thread::get_id()));
        //RCLCPP_INFO(this->get_logger(), curr_thread);

        // GUI gets current status over the subscription of TransitionEvent variableName
        if (future_result.get()->results.at(0).successful) {
            RCLCPP_INFO(get_logger(), "set param succes");
            intRP_log_succes("set param succes");
            //TODO give to global log console
            return;
        } else {
            RCLCPP_WARN_STREAM(get_logger(), "Failed to set param: " << future_result.get()->results.at(0).reason.c_str());
            intRP_log_error(QString(future_result.get()->results.at(0).reason.c_str()));
            //TODO give to global log console
            return;
        }
    };
    // send the request with callback as response so the main thread can continue working
    client_setParam->async_send_request(parameters_client, lc_callback);
}

void Controller::M_sigPub_getTopics() {
    auto topic_Types = this->get_topic_names_and_types();
    std::vector<std::string> topcis;
    for (auto a: topic_Types) {
        topcis.push_back(a.first);
    }
    emit M_slotSub_topics(topcis);
}


void Controller::M_sigPub_stopRecord() {
    if(client_stopRecording->service_is_ready()){
        auto request = std::make_shared<recorder_msgs::srv::StopRecording::Request>();
        auto result = client_stopRecording->async_send_request(request);
    }

}


void Controller::M_sigPub_record(bagData_t data) {
    if(client_startRecording->service_is_ready()){
        auto request = std::make_shared<recorder_msgs::srv::StartRecording::Request>();
        request->can = data.can;
        request->path = data.path;
        request->topics = data.topics;
        request->mcap = data.mcap;
        request->hdf = data.hdf;
        auto result = client_startRecording->async_send_request(request);

    }
}

void Controller::M_sigPub_loadFile(std::string f) {
    std::vector<std::string> c;
    bool mcap = false;
    std::vector<std::string> can;
    bool hdf = false;
    std::string path;
    bool error = false;
    readFileConfig(f, c, hdf, mcap, can, path, error);
    if(error){
        c.clear();
        c.push_back("Error");
    }

    bagData_t data;
    data.hdf = hdf;
    data.mcap = mcap;
    data.can = can;
    if(!path.empty()) {
        data.path = path;
    }
    data.topics = c;
    emit M_slotSub_fileContent(data);
}

void Controller::readFileConfig(std::string file, std::vector<std::string>& topics, bool& hdf,bool& mcap, std::vector<std::string>& can, std::string& path, bool& error){
    std::ifstream fileHandler(file);
    if (fileHandler.is_open()) {
        std::string line;
        while (std::getline(fileHandler, line)) {
            if(line.empty()){
                continue;
            }
            // using printf() in all tests for consistency
            if(line.at(0) == 't' && line.at(1) == ':') {
                topics.push_back(line.substr(2, line.size()));
            }else if(line.at(0) == 'f' && line.at(1) == ':'){
                readFileConfig(line.substr(2, line.size()), topics, hdf, mcap, can, path, error);
            }
            else if(line.at(0) == 'c' && line.at(1) == ':'){
                can.push_back(line.substr(2, line.size()));
            }
            else if(line.substr(0,4) == "mcap"){
                mcap = true;
            }
            else if(line.substr(0,3) == "hdf"){
                hdf = true;
            }
            else if(line.at(0) == 'p' && line.at(1) == ':'){
                path = line.substr(2, line.size());
            }
        }
        fileHandler.close();
    }else{
        error = true;
    }
}

//////// ROS Callbacks/Subscriptions ////////
/*void Controller::gps_navsat_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
    // emit signal
    // emit transmitGPS(msg->latitude, msg->longitude);

}*/
//////// ROS Callbacks/Subscriptions ////////
