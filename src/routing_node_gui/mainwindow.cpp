#include "../../include/routing_node_gui/mainwindow.h"
#include "./ui_mainwindow.h"
#include <qmessagebox.h>
#include <QLocale>

#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTextBlockFormat>
#include <QCheckBox>
#include <fstream>
#include <ctime>
#include <thread>
#include <chrono>
#include <iostream>
#include <QFileDialog>
#include <QNetworkInterface>

//#include <iostream>
//#include <thread>

static std::string loading = "|/-\\";
static uint loadingIndexCMDbrake = 0;
static uint loadingIndexCMDsteering = 0;
static uint loadingIndexVehiclestate = 0;
static uint loadingIndexgps = 0;
static uint loadingIndexCMDthrottle = 0;
static uint logSize = 100;

/**
 * A small convenience function for converting a thread ID to a string
 **/
//std::string string_thread_id_mw()
//{
//  auto hashed = std::hash<std::thread::id>()(std::this_thread::get_id());
//  return std::to_string(hashed);
//}
std::map<std::string, std::vector<rcl_interfaces::msg::Log>> logs;
MainWindow::MainWindow(QWidget *parent):
    QMainWindow(parent),
    ui(new Ui::MainWindow)
{
    ui->setupUi(this);
    //////////////// Read goals.csv and show in ListWidget ////////////////
    //std::ofstream on("blub.txt", std::ios::out);
    std::ifstream in("goals.csv", std::ios::in);
    std::vector<std::string> filevector;
    std::string str;
    // Read the next line from File untill it reaches the end.
    while (std::getline(in, str)) {
        // Line contains string of length > 0 then save it in vector
        if (!str.empty()){
            filevector.push_back(str);
            //std::cout << str << std::endl;
        }

    }
    in.close();
//Habe hier etwas am Button angepasst, das hat beim Testen in der Gui gerade nicht funktioniert
    std::vector<std::string> values(3);

    for (auto & i : filevector) {
        for (int j = 0; j < 3; ++j) {
            int position = i.find_first_of(','); //komma finden
            values.at(j) = i.substr(0, position); //value schreiben
            i = i.substr(position + 1, i.size()); //alles außer dem value in den string übernehmen
        }
        ui->goalListWidget->addItem(QString::fromStdString(values.at(2) + " lat:" + values.at(0) + "-lon:" + values.at(1)));
    }

    ui->lineEdit_8->setText(std::filesystem::current_path().c_str());

    refreshCan_clicked();
    bagRefresh_clicked();
}

MainWindow::~MainWindow()
{
    emit M_sigPub_stopRecord();
    delete ui;
}

//// Slots ////
void MainWindow::faster5Btn_clicked() {
    //1. get value
    float speed = ui->wishedSpeed->text().toFloat();
    //2. add 5 km/h
    speed += 5.0f;
    //3. check if speed is to high
    if(speed > 200){
        speed = 200.0f;
    }
    //4. Set Value in GUI lable
    ui->wishedSpeed->setText(QString::number(speed, 'f', 2));
}


void MainWindow::set_100() {
	ui->wishedSpeed->setText(QString::number(100,'f',2));
}


void MainWindow::set_0() {
	ui->wishedSpeed->setText(QString::number(0,'f',2));
}

void MainWindow::faster10Btn_clicked() {
    //1. get value
    float speed = ui->wishedSpeed->text().toFloat();
    //2. add 5 km/h
    speed += 10.0f;
    //3. check if speed is to high
    if(speed > 200){
        speed = 200.0f;
    }
    //4. Set Value in GUI lable
    ui->wishedSpeed->setText(QString::number(speed, 'f', 2));
}

void MainWindow::slower5Btn_clicked() {
    //1. get value
    float speed = ui->wishedSpeed->text().toFloat();
    //2. sub 5 km/h
    speed -= 5.0f;
    //3. check if speed is negative
    if(speed < 0){
        speed = 0.0f;
    }
    //4. Set Value in GUI lable
    ui->wishedSpeed->setText(QString::number(speed, 'f', 2));
}

void MainWindow::slower10Btn_clicked() {
    //1. get value
    float speed = ui->wishedSpeed->text().toFloat();
    //2. sub 5 km/h
    speed -= 10.0f;
    //3. check if speed is negative
    if(speed < 0){
        speed = 0.0f;
    }
    //4. Set Value in GUI lable
    ui->wishedSpeed->setText(QString::number(speed, 'f', 2));
}

#include <typeinfo>
#include <math.h>

double stringToDouble(std::string input){
    int dot = input.find_first_of('.');

    auto x = std::stod(input.substr(0, dot));
    auto y = std::stod(input.substr(dot+1));
    auto z = pow(10,input.substr( dot+1).size());

    return x+y/z;
}

void MainWindow::Start_gpsGoal_clicked() {
    ui->tb_global_log->moveCursor(QTextCursor::End);
    if (ui->goalListWidget->currentItem() != nullptr) {
        car_msgs::msg::EnableDisableCMDStamped start;
        start.enable_disable.enable_brake.data = ui->checkBox_brakes->isChecked();
        start.enable_disable.enable_steering.data = ui->checkBox_steering->isChecked();
        start.enable_disable.enable_throttle.data = ui->checkBox_throttle->isChecked();;
        emit M_sigPub_enabledisable(start, ui->wishedSpeed->text().toDouble());
        std::string temp = ui->goalListWidget->currentItem()->text().toStdString();
        std::string lat;
        std::string lon;
        for (int j = 0; j < 2; ++j) {
            int position1 = temp.find_first_of(':'); //doppelpunkt finden
            int position2 = temp.find_first_of('-'); //minus finden
            if(j == 0){
                lat = temp.substr(position1 + 1, position2 - 1 - position1); //value schreiben
            }else if(j == 1){
                lon = temp.substr(position1 + 1, temp.size() - 2); //value schreiben
            }
            temp = temp.substr(position2 + 1, temp.size()); //alles außer dem value in den string übernehmen
        }
        // Set several different types of parameters.

        emit RP_sigSrv_setParam ("RP", "routing.to_lat", stringToDouble(lat));
        emit RP_sigSrv_setParam ("RP", "routing.to_lon", stringToDouble(lon));
        ui->tb_global_log->append("Selected Goal: " + QString(lat.c_str()) + " - " + QString(lon.c_str()));
    } else {
        ui->tb_global_log->append("Select goal first");
    }
}

void MainWindow::Stop_gpsGoal_clicked() {
    car_msgs::msg::EnableDisableCMDStamped stop;
    stop.enable_disable.enable_brake.data = false;
    stop.enable_disable.enable_steering.data = false;
    stop.enable_disable.enable_throttle.data = false;
    //stop.vehicle_state.acceleration.data = ui->wishedSpeed->text().toFloat();
    //std::cout << "Stopped" << std::endl;
    ui->goalStatus->setText("Stopped!");
    //TODO was passiert, wenn man während der fahrt disabled???
    emit M_sigPub_enabledisable(stop, 0.0);
}

void MainWindow::sygnal_reset_clicked(){
    emit M_sigPub_sygnalReset();
}

bool isRecording = false;
void MainWindow::record_clicked(){
    if(!isRecording) {
        std::vector<std::string> seletced;
        for (auto s: ui->listWidget_bag->selectedItems()) {
            seletced.push_back(s->text().toStdString());
        }
        isRecording = true;
        ui->pushButton_6->setText("Stop Recording");
        bagData_t data;
        data.path = ui->lineEdit_8->text().toStdString();
        data.topics = seletced;
        data.mcap = ui->checkBox->isChecked();
        data.hdf = ui->checkBox_2->isChecked();
        for (auto s: ui->listWidget->selectedItems()) {
            data.can.push_back(s->text().toStdString());
        }

        emit M_sigPub_record(data);
    }else{
        isRecording = false;
        ui->pushButton_6->setText("Start Recording");
        emit M_sigPub_stopRecord();
    }

}

void MainWindow::M_slotSub_vehicle_state(car_msgs::msg::VehicleStateStamped::SharedPtr vehicle) {
    QString speed = QString::number(
            (vehicle->vehicle_state.wheels.lf_speed.data+
            vehicle->vehicle_state.wheels.lr_speed.data+
            vehicle->vehicle_state.wheels.rf_speed.data+
            vehicle->vehicle_state.wheels.rr_speed.data)/4,'f', 1);
                    ui->tachoSpeed->setText(speed);
    ui->speed_kmh_value->setText(speed);
    ui->steering->setText(QString::number(vehicle->vehicle_state.steering_wheel.steering_wheel_angle.data,'f', 2));
    std::string loadingTempVehiclestate;
    loadingTempVehiclestate = loading.at((++loadingIndexVehiclestate/30) % 4);
    ui->steeringLoading->setText(loadingTempVehiclestate.c_str());
    ui->tachoLoading->setText(loadingTempVehiclestate.c_str());

    if(vehicle->vehicle_state.drivekit.brake_enabled.data){ //on
        ui->brake_status_Label->setStyleSheet("QLabel {color: #00ff00}");
    }else if(vehicle->vehicle_state.drivekit.brake_transition.data){ //changing
        ui->brake_status_Label->setStyleSheet("QLabel {color: #ffff00}");
    }else if((bool)vehicle->vehicle_state.drivekit.brake_operator_override.data){ //override
        ui->brake_status_Label->setStyleSheet("QLabel {color: #ff0000}");
    }else{
        ui->brake_status_Label->setStyleSheet("QLabel {color: #000000}");
    }

    if(vehicle->vehicle_state.drivekit.steering_enabled.data){ //on
        ui->steer_status_Label->setStyleSheet("QLabel {color: #00ff00}");
    }else if(vehicle->vehicle_state.drivekit.steering_transition.data){
        ui->steer_status_Label->setStyleSheet("QLabel {color: #ffff00}");
    }else if((bool)vehicle->vehicle_state.drivekit.steering_operator_override.data){ //override
        ui->steer_status_Label->setStyleSheet("QLabel {color: #ff0000}");
    }else{
        ui->steer_status_Label->setStyleSheet("QLabel {color: #000000}");
    }

    if(vehicle->vehicle_state.drivekit.throttle_enabled.data){ //on
        ui->throttle_status_Label->setStyleSheet("QLabel {color: #00ff00}");
    }else if(vehicle->vehicle_state.drivekit.throttle_transition.data){ //transition
        ui->throttle_status_Label->setStyleSheet("QLabel {color: #ffff00}");
    }else if((bool)vehicle->vehicle_state.drivekit.throttle_operator_override.data){ //override
        ui->throttle_status_Label->setStyleSheet("QLabel {color: #ff0000}");
    }else{
        ui->throttle_status_Label->setStyleSheet("QLabel {color: #000000}");
    }
    
    

}

void MainWindow::M_slotSub_gps_vel(std_msgs::msg::Float64::SharedPtr vel) {
    //std::cout << "vel: " << vel->data << std::endl << std::endl;
    ui->gpsSpeed->setText(QString::number(vel->data,'f', 1));
    std::string loadingTempgps;
    loadingTempgps = loading.at((++loadingIndexgps/5) % 4);
    ui->gpsLoading->setText(loadingTempgps.c_str());
}


bool log_btn_update = false, logPaused = false;

void MainWindow::log_btn_clicked(){
    logPaused = !logPaused;
}



std::vector<std::string> selected;
std::vector<std::string> level;

std::string charLevelToLevel(char level){
    if(level == rcl_interfaces::msg::Log::FATAL){
        return "Fatal";
    }else if(level == rcl_interfaces::msg::Log::ERROR){
        return "Error";
    }else if(level == rcl_interfaces::msg::Log::WARN){
        return "Warn";
    }else if(level == rcl_interfaces::msg::Log::INFO){
        return "Info";
    }else if(level == rcl_interfaces::msg::Log::DEBUG){
        return "Debug";
    }
}

void MainWindow::list_level_changed(){
    log_btn_update = true;
    level.clear();

    for(auto s : ui->listWidget_log_level->selectedItems()){
        level.push_back(s->text().toStdString());
    }

    ui->textBrowser_log->clear();
    showLogs();

}

bool inVector(std::string text, std::vector<std::string> vec){
    for (int i = 0; i < vec.size(); ++i) {
        if(vec[i] == text){
            return true;
        }
    }
    return false;
}

void MainWindow::list_selection_changed(){
    log_btn_update = true;

    selected.clear();

    for(auto s : ui->listWidget_log_nodes->selectedItems()){
        selected.push_back(s->text().toStdString());
    }

    //filter
    ui->textBrowser_log->clear();
    //for (int i = 0; i < logs.size(); ++i) {
        showLogs();
    //}
}

#include <time.h>
#include <QListWidgetItem>

std::chrono::time_point<std::chrono::system_clock> time2time_point(builtin_interfaces::msg::Time time){
    std::chrono::system_clock::duration a = std::chrono::seconds(time.sec) + std::chrono::nanoseconds(time.nanosec);
    return std::chrono::time_point<std::chrono::system_clock>(a);
}
void MainWindow::printLog(rcl_interfaces::msg::Log log){
    time_t rawtime = log.stamp.sec;
    struct tm ts;
    char buf[80];
    ts = *localtime(&rawtime);
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &ts);
    ui->textBrowser_log->append(QString::fromStdString(
            buf + ("."+std::to_string(log.stamp.nanosec)+ " " + std::to_string(log.level) + " " +log.name + ": " +
            log.msg + "   " + std::to_string(time2time_point(log.stamp).time_since_epoch().count()))));
}



bool myfunction (rcl_interfaces::msg::Log i,rcl_interfaces::msg::Log j) {
    if(time2time_point(i.stamp).time_since_epoch().count() < time2time_point(j.stamp).time_since_epoch().count()){
        return true;
    }
    return false;
    //return (i<j);
}

void MainWindow::showLogs() {
    std::vector<rcl_interfaces::msg::Log> tmp;
    if (selected.empty()){
        for(auto log: logs){
            tmp.insert(tmp.end(), log.second.begin(), log.second.end());
        }
    }else{
        for(auto log: logs){
            if(inVector(log.first, selected)) {
                tmp.insert(tmp.end(), log.second.begin(), log.second.end());
            }
        }
    }
    std::vector<rcl_interfaces::msg::Log> t;
    if(!level.empty() && level.size() != 5){ //not all levels
        for (int i = 0; i < tmp.size(); ++i) {
            if(inVector(charLevelToLevel(tmp[i].level), level)){
                t.push_back(tmp[i]);
            }
        }
    }else{
        for (int i = 0; i < tmp.size(); ++i) {
            t.push_back(tmp[i]);
        }
    }

    std::sort(t.begin(), t.end(), myfunction);

    for (int i = 0; i < t.size(); i++) {
        printLog(t[i]);
    }
}

void MainWindow::showLastLog(){
    std::vector<rcl_interfaces::msg::Log> tmp;
    if (selected.empty()){
        for(auto log: logs){
            tmp.insert(tmp.end(), log.second.begin(), log.second.end());
        }
    }else{
        for(auto log: logs){
            if(inVector(log.first, selected)) {
                tmp.insert(tmp.end(), log.second.begin(), log.second.end());
            }
        }
    }
    std::vector<rcl_interfaces::msg::Log> t;
    if(!level.empty() && level.size() != 5){ //not all levels
        for (int i = 0; i < tmp.size(); ++i) {
            if(inVector(charLevelToLevel(tmp[i].level), level)){
                t.push_back(tmp[i]);
            }
        }
    }else{
        for (int i = 0; i < tmp.size(); ++i) {
            t.push_back(tmp[i]);
        }
    }

    std::sort(t.begin(), t.end(), myfunction);

    //for (int i = 0; i < t.size(); i++) {
        printLog(t[0]);
    //}

}


void MainWindow::M_slotSub_log(rcl_interfaces::msg::Log::SharedPtr log) {
    if(logPaused) {
        return;
    }


    logs[log->name].push_back(*log);

    for(auto log : logs){
        if (log.second.size() >= logSize){
            log.second.erase(log.second.begin());
        }
    }

    if(ui->listWidget_log_nodes->findItems(QString::fromStdString(log->name), Qt::MatchContains).empty()) {
        ui->listWidget_log_nodes->addItem(QString::fromStdString(log->name));
    }


    std::vector<rcl_interfaces::msg::Log> tmp;
    if (selected.empty()){
        if(!level.empty() && level.size() != 5){ //not all levels
            if(inVector(charLevelToLevel(log->level), level)){
                printLog(*log);
                return;
            }
        }else{
            printLog(*log);
            return;
        }
    }else{
        if(inVector(log->name, selected)) {
            if(!level.empty() && level.size() != 5){ //not all levels
                if(inVector(charLevelToLevel(log->level), level)){
                    printLog(*log);
                    return;
                }
            }else{
                printLog(*log);
                return;
            }
        }
    }


}

void MainWindow::M_slotSub_brakeCMD(car_msgs::msg::BrakeCMDStamped::SharedPtr brake) {
    ui->brake->setText(QString::number(brake->brake.brake_percentage.data*100,'f', 2));
    std::string loadingTempCMDbrake;
    loadingTempCMDbrake = loading.at((++loadingIndexCMDbrake/5) % 4);
    ui->CMDbrakeLoading->setText(loadingTempCMDbrake.c_str());
}

void MainWindow::M_slotSub_throttleCMD(car_msgs::msg::ThrottleCMDStamped::SharedPtr throttle) {
    ui->throttle->setText(QString::number(throttle->throttle.throttle_percentage.data*100,'f', 2));
    std::string loadingTempCMDthrottle;
    loadingTempCMDthrottle = loading.at((++loadingIndexCMDthrottle/5) % 4);
    ui->CMDthrottleLoading->setText(loadingTempCMDthrottle.c_str());
}

void MainWindow::M_slotSub_SteeringCMD(car_msgs::msg::SteeringCMDStamped::SharedPtr steering) {
    ui->steeringCMD->setText(QString::number(steering->steering.steering_angle.data,'f', 1));
    std::string loadingTempCMDsteering;
    loadingTempCMDsteering = loading.at((++loadingIndexCMDsteering/5) % 4);
    ui->CMDsteeringLoading->setText(loadingTempCMDsteering.c_str());
}

void MainWindow::M_slotSub_RouteMsg(new_route_msgs::msg::RouteStamped::SharedPtr route) {
    QString available_lanes;
    bool emergency_lane = false;
    int lanes = (int)route->routes.paths.size();

    for (ulong i = 0; i < route->routes.paths.size(); ++i) {
        available_lanes += QString::number(i) + ", ";
    }
    available_lanes.chop(2); //cut away last two places
    ui->available_lanes_value->setText(available_lanes);
    QString recomended_lanes;
    for (int i = 0; i < route->routes.ending_m.size(); ++i) {
        if (route->routes.ending_m.at(i) == -1 || route->routes.ending_m.at(i) >= 300) { //todo maybe make the 300 an dynamic parameter based on current speed,t he faster we go, the more space we need for a lanechange. also this value should always be lower, then the maximum allowed route look a head ;)
            recomended_lanes += QString::number(i) + ", ";
        }
    }
    recomended_lanes.chop(2); //cut away last two places
    ui->recomended_lanes_value->setText(recomended_lanes);
    if(route->routes.lanetype == EMERGENCY)
        ui->emergency_lane_value->setText("true");
    else
        ui->emergency_lane_value->setText("false");
    ui->current_lane_value->setText(QString::number(route->routes.current_lane));

}

void MainWindow::M_slotSub_routegoal(routegoal_msgs::msg::RoutegoalStamped::SharedPtr subgoal) {
    ui->alert_grafic->setEnabled(subgoal->routegoal.alert_driver);
    ui->label_speed->setText("<html><head/><body><p><span style=\" font-size:20pt; font-weight:600;\">" + QString::number(subgoal->routegoal.speed_kmh) +"</span></p></body></html>");
    //<html><head/><body><p><span style=" font-size:20pt; font-weight:600;">150</span></p></body></html>
}

void MainWindow::cb_rp_activateBtns(bool is_checked) {
    if(is_checked) {
        ui->btn_rp_configure->setEnabled(true);
        ui->btn_rp_activate->setEnabled(true);
        ui->btn_rp_deactivate->setEnabled(true);
        ui->btn_rp_cleanup->setEnabled(true);
    } else {
        ui->btn_rp_configure->setEnabled(false);
        ui->btn_rp_activate->setEnabled(false);
        ui->btn_rp_deactivate->setEnabled(false);
        ui->btn_rp_cleanup->setEnabled(false);
    }
}

void MainWindow::RP_slotSub_GPS(sensor_msgs::msg::NavSatFix::SharedPtr gps) {
    //auto thread_string = "GUI GPS: THREAD " + string_thread_id_mw();
    //std::cout << thread_string << std::endl;
    ui->latSpeed->setText(QString::number(gps->latitude,'f', 6));
    ui->lonSpeed->setText(QString::number(gps->longitude,'f', 6));
    ui->lab_lat->setText(QString::number(gps->latitude, 'f', 8));
    ui->lab_lon->setText(QString::number(gps->longitude, 'f', 8));
    ui->lab_ele->setText(QString::number(gps->altitude, 'f', 8));
}

/**
 * @brief evaluate and display TransitionEvents
 * 
 * @param te 
 */
void MainWindow::RP_slotSub_TE(lifecycle_msgs::msg::TransitionEvent::SharedPtr te) {
    
    //auto thread_string = "GUI RP TE: THREAD " + string_thread_id_mw();
    //std::cout << thread_string << std::endl;

    QTextBlockFormat format;
    // format.setBackground(Qt::red);

    ui->tb_routing_node_log->moveCursor(QTextCursor::End);
    //ui->tb_routing_node_log->textCursor().insertHtml( QString::fromStdString("blockcount: ") + QString::number(ui->tb_routing_node_log->document()->blockCount()) + "<br>");
    //ui->tb_routing_node_log->textCursor().insertHtml( "lineCount: " + QString::number(ui->tb_routing_node_log->document()->lineCount()) + "<br>");
    ui->tb_routing_node_log->textCursor().insertBlock(format);

    ui->tb_routing_node_log->textCursor().insertHtml( QString::fromStdString(te->start_state.label) + " -> " + QString::fromStdString(te->goal_state.label));

    if(te->goal_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
        ui->rb_inactive->setChecked(1);
    } else if(te->goal_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED) {
        ui->rb_unconfigured->setChecked(1);
    } else if(te->goal_state.id == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        ui->rb_active->setChecked(1);
    }  else {
        ui->rb_unconfigured->setChecked(0);
        ui->rb_inactive->setChecked(0);
        ui->rb_active->setChecked(0);
    }

    if(ui->tb_routing_node_log->document()->blockCount() % 2 != 0) {
        // One transition consists of two published topics
        ui->tb_routing_node_log->textCursor().insertHtml(QString("<br>"));
    }
    ui->tb_routing_node_log->moveCursor(QTextCursor::End);
}

void MainWindow::RP_slotSub_LOG(rcl_interfaces::msg::Log::SharedPtr log) { //TODO what is this?
    // QTableWidgetItem twi;
    // ui->tw_routing_node_log->insertRow(ui->tw_routing_node_log->rowCount());
    // QTextCursor text_cursor = QTextCursor(ui->tb_routing_node_log->document());
    // text_cursor.movePosition(QTextCursor::End);
    // text_cursor.insertText("string to append. ");
    // QString test = QString::fromStdString(log->msg);
    /*QString test = "test";
    ui->tb_routing_node_log->moveCursor(QTextCursor::End);
    ui->tb_routing_node_log->textCursor().insertHtml( test + "<br>");
    ui->tb_routing_node_log->moveCursor(QTextCursor::End);*/
    // ui->tb_routing_node_log->
}

void MainWindow::lanechange_left_btn_clicked() {
    std_msgs::msg::Int16 lane;
    lane.data = ui->current_lane_value->text().toShort();
    lane.data++;
    emit M_sigPub_lanechangeEnable(lane);
}

void MainWindow::lanechange_right_btn_clicked() {
    std_msgs::msg::Int16 lane;
    lane.data = ui->current_lane_value->text().toShort();
    std::cout << lane.data << std::endl;
    lane.data -= 1;
    std::cout << lane.data << std::endl;
    emit M_sigPub_lanechangeEnable(lane);
}

void MainWindow::lane_0_btn_clicked() {
    std_msgs::msg::Int16 lane;
    lane.data = 0;
    emit M_sigPub_lanechangeEnable(lane);
}
void MainWindow::lane_1_btn_clicked() {
    std_msgs::msg::Int16 lane;
    lane.data = 1;
    emit M_sigPub_lanechangeEnable(lane);
}
void MainWindow::lane_2_btn_clicked() {
    std_msgs::msg::Int16 lane;
    lane.data = 2;
    emit M_sigPub_lanechangeEnable(lane);
}
void MainWindow::lane_3_btn_clicked() {
    std_msgs::msg::Int16 lane;
    lane.data = 3;
    emit M_sigPub_lanechangeEnable(lane);
}

void MainWindow::btn_rp_changeStateConfigure() {
    emit global_sigSrv_changeState("configure", "RP"); // RP => alias for RoutePlanner, translated in slotSrv in Controller
}
void MainWindow::btn_rp_changeStateActivate() {
    emit global_sigSrv_changeState("activate", "RP");
}
void MainWindow::btn_rp_changeStateDeactivate() {
    emit global_sigSrv_changeState("deactivate", "RP");
}
void MainWindow::btn_rp_changeStateCleanup() {
    emit global_sigSrv_changeState("cleanup", "RP");
}

void MainWindow::add_topic_clicked() {
    QString text = ui->lineEdit_7->text();
    QListWidgetItem *newItem = new QListWidgetItem(text);
    QList<QListWidgetItem *> list = ui->listWidget_bag->findItems(newItem->text(), Qt::MatchContains);
    if(list.empty()){
        ui->listWidget_bag->addItem(newItem);
        QList<QListWidgetItem *> list = ui->listWidget_bag->findItems(newItem->text(), Qt::MatchContains);
        for ( QListWidgetItem *item : list ){
            item->setSelected(true);
        }
    }else{
        for ( QListWidgetItem *item : list ){
            item->setSelected(true);
        }
    };
}

void MainWindow::tab_changed(int num) {
    if(num == 5){
        if(ui->listWidget_bag->count() == 0){
            bagRefresh_clicked();
        }
    }
}

void MainWindow::M_slotSub_topics(std::vector<std::string> t) {
    if(!isRecording) {
        ui->listWidget_bag->clear();
        for (int i = 0; i < t.size(); i++) {
            ui->listWidget_bag->addItem(QString::fromStdString(t[i]));
        }
    }
}

void MainWindow::loadFile_clicked() {
    std::string fileName = QFileDialog::getOpenFileName(this, tr("Open Preset"), std::filesystem::current_path().c_str(),
                                                            tr("Txt Files (*.txt)")).toStdString();
    if(!fileName.empty()) {
        ui->lineEdit_11->setText(fileName.c_str());
        emit M_sigPub_loadFile(fileName);
    }
}

void MainWindow::refreshFile_clicked() {

    emit M_sigPub_loadFile(ui->lineEdit_11->text().toStdString());


}

void MainWindow::M_slotSub_fileContent(bagData_t data) {
    if(data.topics.size() > 0 && data.topics[0] == "Error"){
        ui->tb_global_log->append("Error: Could not open file");
    }else{
        for (int i = 0; i < data.topics.size(); ++i) {
            QList<QListWidgetItem *> list = ui->listWidget_bag->findItems(QString::fromStdString(data.topics[i]), Qt::MatchExactly);
            if(list.empty()){
                QListWidgetItem *newItem = new QListWidgetItem(QString::fromStdString(data.topics[i]));
                ui->listWidget_bag->addItem(newItem);
                QList<QListWidgetItem *> list = ui->listWidget_bag->findItems(newItem->text(), Qt::MatchExactly);
                for ( QListWidgetItem *item : list ){
                    item->setSelected(true);
                }

            }else{
                for ( QListWidgetItem *item : list ){
                    item->setSelected(true);
                }
            };
        }
        ui->checkBox->setChecked(data.mcap);
        ui->checkBox_2->setChecked(data.hdf);
        if(!data.path.empty()) {
            ui->lineEdit_8->setText(QString::fromStdString(data.path));
        }
        std::vector<std::string> canInterfaces;
        foreach (QNetworkInterface interface, QNetworkInterface::allInterfaces()) {
            if (interface.flags().testFlag(QNetworkInterface::IsUp) &&
                interface.type() == QNetworkInterface::CanBus) {
                canInterfaces.push_back(interface.name().toStdString());
            }
        }
        for (int i = 0; i < data.can.size(); ++i) {
            QList<QListWidgetItem *> list = ui->listWidget->findItems(QString::fromStdString(data.can[i]), Qt::MatchExactly);
            if(list.empty()){
                if(std::find(canInterfaces.begin(), canInterfaces.end(), data.can[i]) != canInterfaces.end()){
                    QListWidgetItem *newItem = new QListWidgetItem(QString::fromStdString(data.can[i]));
                    ui->listWidget->addItem(newItem);
                    QList<QListWidgetItem *> list = ui->listWidget->findItems(newItem->text(), Qt::MatchExactly);
                    for ( QListWidgetItem *item : list ){
                        item->setSelected(true);
                    }
                }else{
                    ui->tb_global_log->append(QString::fromStdString("Error: Requested unavailable can interface: " + data.can[i]));
                }

            }else{
                for ( QListWidgetItem *item : list ){
                    item->setSelected(true);
                }
            }
        }
    }
}

void MainWindow::bagRefresh_clicked() {
    emit M_sigPub_getTopics();
}

void MainWindow::logPath_clicked() {
    QString dir = QFileDialog::getExistingDirectory(this, tr("Open Directory"),
                                                    std::filesystem::current_path().c_str(),
                                                    QFileDialog::ShowDirsOnly
                                                    | QFileDialog::DontResolveSymlinks);
    ui->lineEdit_8->setText(dir.toStdString().c_str());
}

void MainWindow::refreshCan_clicked() {
    if(!isRecording) {
        ui->listWidget->clear();
                foreach (QNetworkInterface interface, QNetworkInterface::allInterfaces()) {
                if (interface.flags().testFlag(QNetworkInterface::IsUp) &&
                    interface.type() == QNetworkInterface::CanBus) {
                    QListWidgetItem *newItem = new QListWidgetItem(
                            QString::fromStdString(interface.name().toStdString()));
                    ui->listWidget->addItem(newItem);
                }
            }
    }
}



