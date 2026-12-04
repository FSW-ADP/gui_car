#include <rclcpp/rclcpp.hpp>

#include <QCoreApplication>
#include <QApplication>
#include <QTimer>
#include <rclcpp/executor.hpp>
#include <QSharedPointer>
#include <QObject>
#include <QString>

// QML
#include <QGuiApplication>
#include <QQmlApplicationEngine>
#include <QQuickView>
#include <QQmlContext>
#include <QTextStream>
#if QT_CONFIG(ssl)
#include <QSslSocket>
#endif
#include <QtQuick/QQuickItem>
#include <QQmlContext>

// ROS/Qt Controller
#include "../../include/libros2qt/qt_executor.h"
#include "../../include/routing_node_gui/controller.h"

// msgs (sending to GUI)
#include <string>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <lifecycle_msgs/msg/transition_event.hpp>

// GUI, Window
#include "../../include/routing_node_gui/mainwindow.h"

using namespace rclcpp;

int main(int argc, char* argv[])
{
    // QCoreApplication a(argc, argv);
    QApplication a(argc, argv);

  /**
   * QML GPS Map stuff

    // Mapviewer example //
    // https://doc.qt.io/qt-5/qtlocation-mapviewer-example.html
    QVariantMap parameters;
    QStringList args(QCoreApplication::arguments());

    // Fetch tokens from the environment, if present
    const QByteArray mapboxMapID = qgetenv("MAPBOX_MAP_ID");
    const QByteArray mapboxAccessToken = qgetenv("MAPBOX_ACCESS_TOKEN");
    const QByteArray hereAppID = qgetenv("HERE_APP_ID");
    const QByteArray hereToken = qgetenv("HERE_TOKEN");
    const QByteArray esriToken = qgetenv("ESRI_TOKEN");

    if (!mapboxMapID.isEmpty())
        parameters["mapbox.map_id"] = QString::fromLocal8Bit(mapboxMapID);
    if (!mapboxAccessToken.isEmpty()) {
        parameters["mapbox.access_token"] = QString::fromLocal8Bit(mapboxAccessToken);
        parameters["mapboxgl.access_token"] = QString::fromLocal8Bit(mapboxAccessToken);
    }
    if (!hereAppID.isEmpty())
        parameters["here.app_id"] = QString::fromLocal8Bit(hereAppID);
    if (!hereToken.isEmpty())
        parameters["here.token"] = QString::fromLocal8Bit(hereToken);
    if (!esriToken.isEmpty())
        parameters["esri.token"] = QString::fromLocal8Bit(esriToken);

    QQmlApplicationEngine engine;
#if QT_CONFIG(ssl)
    engine.rootContext()->setContextProperty("supportsSsl", QSslSocket::supportsSsl());
#else
    engine.rootContext()->setContextProperty("supportsSsl", false);
#endif
    engine.addImportPath(QStringLiteral(":/imports"));
    engine.load(QUrl(QStringLiteral("qrc:///mapviewer.qml")));
    QObject::connect(&engine, SIGNAL(quit()), qApp, SLOT(quit()));

    QObject *item = engine.rootObjects().first();
    Q_ASSERT(item);

    QMetaObject::invokeMethod(item, "initializeProviders", Q_ARG(QVariant, QVariant::fromValue(parameters)));
    // Mapviewer example //

*/

    rclcpp::init(argc, argv);

    // Open Qt Window
    MainWindow view;
    view.show();

    auto controller = std::make_shared<Controller>(view.ui);

    ///// setup Signal -> Slot connections START /////

    // !! naming convention !! => {prefix of the node|global|int}_{sig|slot}{Sub|Pub|Srv}_...
    // "global" prefix  => usable by any node
    // "int" prefix     => internal/only inside Controller
    // "RP" prefix      => RoutePlanner

    // internal signals/slots (mainly for merging the timeout thread of services into the main thread)
    QObject::connect(controller.get(), &Controller::intRP_sig_TEerror, controller.get(), &Controller::intRP_slot_TEerror); // needed because timeout is in another thread and ui is not accessible from there

    // Incoming/Subscribing (ROS env -> controller -> view)
    QObject::connect(controller.get(), &Controller::RP_sigSub_GPS, &view, &MainWindow::RP_slotSub_GPS);
    //QObject::connect(controller.get(), SIGNAL(transmitLOG(rcl_interfaces::msg::Log::SharedPtr)), &view, SLOT(slotSubLOG(rcl_interfaces::msg::Log::SharedPtr))); //TODO what is this?
    QObject::connect(controller.get(), &Controller::RP_sigSub_TE, &view, &MainWindow::RP_slotSub_TE);
    QObject::connect(controller.get(), &Controller::M_sigSub_vehicle_state, &view, &MainWindow::M_slotSub_vehicle_state);// /vehicle_state
    QObject::connect(controller.get(), &Controller::M_sigSub_gps_vel, &view, &MainWindow::M_slotSub_gps_vel);
    QObject::connect(controller.get(), &Controller::M_sigSub_brakeCMD, &view, &MainWindow::M_slotSub_brakeCMD);
    QObject::connect(controller.get(), &Controller::M_sigSub_throttleCMD, &view, &MainWindow::M_slotSub_throttleCMD);
    QObject::connect(controller.get(), &Controller::M_sigSub_SteeringCMD, &view, &MainWindow::M_slotSub_SteeringCMD);
    QObject::connect(controller.get(), &Controller::M_sigSub_RouteMsg, &view, &MainWindow::M_slotSub_RouteMsg);
    QObject::connect(controller.get(), &Controller::M_sigSub_routegoal, &view, &MainWindow::M_slotSub_routegoal);
    QObject::connect(controller.get(), &Controller::M_sigSub_log, &view, &MainWindow::M_slotSub_log);
    QObject::connect(controller.get(), &Controller::M_slotSub_topics, &view, &MainWindow::M_slotSub_topics);
    QObject::connect(controller.get(), &Controller::M_slotSub_fileContent, &view, &MainWindow::M_slotSub_fileContent);



    // Outgoing/Publishing  (view -> controller -> ROS env)
    QObject::connect(&view, &MainWindow::global_sigSrv_changeState, controller.get(), &Controller::global_slotSrv_changeState);// string holds destination for transition, and topic of srv
    QObject::connect(&view, &MainWindow::RP_sigSrv_setParam, controller.get(), &Controller::RP_slotSrv_setParam);
    QObject::connect(&view, &MainWindow::M_sigPub_enabledisable, controller.get(), &Controller::M_slotPub_startADP);
    QObject::connect(&view, &MainWindow::M_sigPub_lanechangeEnable, controller.get(), &Controller::M_slotPub_lanechangeEnable);
    QObject::connect(&view, &MainWindow::M_sigPub_sygnalReset, controller.get(), &Controller::M_slotPub_sygnalReset);
    QObject::connect(&view, &MainWindow::M_sigPub_getTopics, controller.get(), &Controller::M_sigPub_getTopics);
    QObject::connect(&view, &MainWindow::M_sigPub_stopRecord, controller.get(), &Controller::M_sigPub_stopRecord);
    QObject::connect(&view, &MainWindow::M_sigPub_record, controller.get(), &Controller::M_sigPub_record);
    QObject::connect(&view, &MainWindow::M_sigPub_loadFile, controller.get(), &Controller::M_sigPub_loadFile);

    ///// setup Signal -> Slot connections END /////

    QtExecutor executor;
    executor.add_node(controller);

    executor.start();

    auto res = a.exec();
    printf("Exited QT thread\n");
    rclcpp::shutdown();
    return res;
}