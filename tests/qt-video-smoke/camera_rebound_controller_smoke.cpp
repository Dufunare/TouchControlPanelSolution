// Real DeviceController + real Qt telemetry parser, with in-memory device/
// command backends and a loopback-only relay. No hardware libraries or robot.
#include "DeviceController.h"
#include "RelayStateClient.h"
#include <QCoreApplication>
#include <QJsonDocument>
#include <QJsonArray>
#include <QTcpServer>
#include <QElapsedTimer>
#include <QThread>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace fake {
touchpanel::DeviceState touch;
std::array<double,6> pose{200,0,200,0,0,0};
std::vector<std::array<double,6>> targets;
touchpanel::CommunicationBackend::OperationCallback operation;
int stops=0,disconnects=0,touchStops=0;
bool acknowledge=true,sendOk=true,follow=true;
}
namespace touchpanel {
struct TouchBackend::Impl {};
TouchBackend::TouchBackend():m_impl(new Impl){} TouchBackend::~TouchBackend()=default;
bool TouchBackend::initialize(){return true;} bool TouchBackend::start(){return true;}
void TouchBackend::stop(){++fake::touchStops;} void TouchBackend::reset(){++fake::touchStops;}
bool TouchBackend::requestCalibrationCheck(){return true;}
DeviceState TouchBackend::latestState()const{return fake::touch;}
bool TouchBackend::isInitialized()const{return true;} bool TouchBackend::isRunning()const{return true;}
std::string TouchBackend::lastError()const{return {};}
CommunicationBackend::CommunicationBackend()=default;CommunicationBackend::~CommunicationBackend()=default;
void CommunicationBackend::setMessageCallback(MessageCallback){}
void CommunicationBackend::setConnectionCallback(ConnectionCallback){}
void CommunicationBackend::setRobotStatusCallback(TextCallback){}
void CommunicationBackend::setTcpTxCallback(TextCallback){}
void CommunicationBackend::setTcpRxCallback(TextCallback){}
void CommunicationBackend::setOperationCallback(OperationCallback cb){fake::operation=std::move(cb);}
void CommunicationBackend::setJointSolutionCallback(JointSolutionCallback){}
void CommunicationBackend::connectTransit(const std::string&,std::uint16_t){}
void CommunicationBackend::disconnectTransit(){++fake::disconnects;}
bool CommunicationBackend::isTransitConnected()const{return true;}
void CommunicationBackend::requestControlledStop(){
    ++fake::stops;if(fake::acknowledge&&fake::operation)fake::operation("ResetRobot",true,"");
}
CommunicationBackend::ServoPSendResult CommunicationBackend::sendServoCartesianTarget(const std::array<double,6>& p){
    if(!fake::sendOk)return {ServoPSendCode::TransportFailed};
    fake::targets.push_back(p);if(fake::follow)fake::pose=p;return {ServoPSendCode::Sent};
}
void CommunicationBackend::sendMotion(double,double,double){}
void CommunicationBackend::requestInverseSolution(const std::array<double,6>&,int,int,const std::array<double,6>&){}
void CommunicationBackend::sendLinearStep(const std::array<double,6>&,int,int){}
bool CommunicationBackend::sendServoJointTarget(const std::array<double,6>&){return false;}
void CommunicationBackend::requestRobotMode(){} void CommunicationBackend::requestCurrentPose(){}
bool CommunicationBackend::isRobotModeReady()const{return true;}
bool CommunicationBackend::tryGetLastPose(std::array<double,6>& p)const{p=fake::pose;return true;}
void CommunicationBackend::powerOn(){} void CommunicationBackend::enableRobot(){}
void CommunicationBackend::disableRobot(){} void CommunicationBackend::clearError(){}
void CommunicationBackend::emergencyStop(){} void CommunicationBackend::startDrag(){}
void CommunicationBackend::stopDrag(){}
}
static void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
static bool waitFor(const std::function<bool()>& pred,int ms=3000){
    QElapsedTimer t;t.start();while(t.elapsed()<ms){
        QCoreApplication::processEvents(QEventLoop::AllEvents,5);
        if(pred())return true;QThread::msleep(1);
    }return pred();
}
static void runFor(int ms){QElapsedTimer t;t.start();waitFor([&]{return t.elapsed()>=ms;},ms+100);}
static QByteArray frame(QJsonObject object){
    object["v"]=2;object["session_id"]="rebound-test";
    if(!object.contains("request_id"))object["request_id"]="";
    const auto json=QJsonDocument(object).toJson(QJsonDocument::Compact);
    const auto wire=touchpanel::protocol::V2FrameCodec::encode(
        std::string_view(json.constData(),static_cast<std::size_t>(json.size())));
    return QByteArray(wire.data(),static_cast<qsizetype>(wire.size()));
}
int main(int argc,char** argv){QCoreApplication app(argc,argv);try{
    const QString scenario=argc>1?QString::fromLocal8Bit(argv[1]):"normal";
    fake::touch.valid=true;fake::touch.initialized=true;fake::touch.schedulerRunning=true;
    fake::touch.deviceCalibrated=true;fake::touch.orientationValid=true;
    fake::touch.calibrationEpoch=1;
    touchpanel::TouchBackend touch;touchpanel::CommunicationBackend commands;
    RelayStateClient relay;DeviceController controller(&touch,&commands);
    controller.setRelayStateClient(&relay);
    QObject::connect(&relay,&RelayStateClient::stateInvalidated,&controller,&DeviceController::onRelayStateInvalidated);
    QStringList logs;
    QObject::connect(&controller,&DeviceController::backendMessageChanged,&app,[&](const QString& text){logs<<text;});
    const auto logged=[&](const QString& text){for(const auto& s:logs)if(s.contains(text))return true;return false;};
    QTcpServer server;require(server.listen(QHostAddress::LocalHost,0),"loopback listen");
    relay.connectToRelay("127.0.0.1",server.serverPort());
    require(waitFor([&]{return server.hasPendingConnections();}),"relay connection");
    auto* socket=server.nextPendingConnection();
    require(waitFor([&]{return socket->bytesAvailable()>0;}),"hello");socket->readAll();
    socket->write(frame({{"type","hello_ack"},{"request_id","1"}}));socket->flush();
    QJsonObject observation;int seq=0;
    QTimer producer;producer.setInterval(10);
    QObject::connect(&producer,&QTimer::timeout,&app,[&]{
        ++fake::touch.sampleCounter;
        QJsonArray pose;for(double v:fake::pose)pose.append(v);
        const QJsonArray zero{0,0,0,0,0,0};
        socket->write(frame({{"type","relay_status"},{"relay_ready",true},
            {"port_29999_connected",true},{"port_30003_connected",true},{"port_30004_connected",true},
            {"camera_observation",observation}}));
        socket->write(frame({{"type","robot_state"},{"state_seq",QString::number(++seq)},
            {"valid",true},{"robot_mode",5},{"tool_vector_actual",pose},
            {"q_actual",zero},{"qd_actual",zero},{"tcp_speed_actual",zero},{"q_target",zero},
            {"actual_quaternion",QJsonArray{1,0,0,0}},
            {"error_status",false},{"enable_status",true},{"drag_status",false},
            {"running_status",false},{"jog_status",false},{"pause_cmd_flag",false},
            {"run_queued_cmd",false},{"user",0},{"tool",0}}));socket->flush();
    });producer.start();
    require(waitFor([&]{return relay.hasFreshState();}),"fresh state");
    const auto session=relay.snapshot().sessionEpoch;
    controller.setCameraReboundSettings(true,30,2);
    if(scenario=="six-axis")controller.startContinuousServoP();else controller.startTranslationServoP();
    require(controller.realMotionActive(),"ServoP start");
    require(waitFor([&]{return logged("[SERVOP READY]");}),"ready");
    fake::touch.button1Pressed=true;
    require(waitFor([&]{return logged("[SERVOP CLUTCH]");}),"clutch");
    fake::touch.positionMm[0]=1;
    require(waitFor([&]{return !fake::targets.empty();}),"initial Touch motion");
    observation={{"valid",true},{"method","robot_motion_optical_flow"},
        {"distance_kind","optical_axis_depth"},{"depth_mm",30.0},{"support_points",8},
        {"age_ms",0.0},{"frame_seq","10"}};
    runFor(120);require(fake::stops==0,"equality triggered rebound");
    observation["depth_mm"]=20.0;observation["age_ms"]=300.0;
    runFor(120);require(fake::stops==0,"stale depth triggered rebound");
    observation["age_ms"]=0.0;observation["valid"]=false;observation["held"]=true;
    observation["held_depth_mm"]=20.0;
    runFor(120);require(fake::stops==0,"history triggered rebound");
    observation["valid"]=true;observation["held"]=false;observation.remove("held_depth_mm");
    if(scenario=="missing-ack")fake::acknowledge=false;
    if(scenario=="workspace")fake::pose[2]=499;
    // Give telemetry the changed pose before making the trigger available.
    observation["depth_mm"]=40.0;runFor(80);
    // Workspace scenario must not be mistaken for lag from the initial Touch target.
    if(scenario=="workspace") {
        controller.stopTeleop();fake::touch.button1Pressed=false;
        runFor(100);logs.clear();controller.startTranslationServoP();
        require(waitFor([&]{return logged("[SERVOP READY]");}),"workspace ready");
        fake::touch.button1Pressed=true;
        require(waitFor([&]{return logged("[SERVOP CLUTCH]");}),"workspace clutch");
    }
    const auto before=fake::pose;const auto sentBefore=fake::targets.size();
    observation["depth_mm"]=20.0;observation["frame_seq"]="11";
    require(waitFor([&]{return logged("[CAMERA REBOUND START]");}),"rebound not triggered");
    fake::touch.positionMm={50,-50,50}; // Must never leak into retreat targets.
    if(scenario=="send-fail")fake::sendOk=false;
    if(scenario=="cancel")controller.stopTeleop();
    if(scenario=="telemetry-loss")producer.stop();
    if(scenario=="stall")fake::follow=false;
    if(scenario=="normal"||scenario=="six-axis") {
        require(waitFor([&]{return logged("[CAMERA REBOUND COMPLETE]");}),"rebound completion");
        require(fake::stops==2,"expected one pre-stop and one completion stop");
        require(controller.realMotionActive(),"mode exited after completion");
        require(std::abs(fake::pose[2]-before[2]-2)<1e-8,"wrong distance");
        for(std::size_t i=sentBefore;i<fake::targets.size();++i){
            const auto& p=fake::targets[i];
            require(p[0]==before[0]&&p[1]==before[1],"Touch contaminated retreat XY");
            for(int j=3;j<6;++j)require(p[j]==before[j],"retreat rotated TCP");
        }
        const auto count=fake::targets.size();runFor(180);
        require(fake::targets.size()==count,"held button resumed old Touch target");
        logs.clear();fake::touch.button1Pressed=false;++fake::touch.button1ReleaseCounter;
        require(waitFor([&]{return logged("[SERVOP READY]");}),"ready without reconnect");
        fake::touch.button1Pressed=true;
        require(waitFor([&]{return logged("[SERVOP CLUTCH]");}),"new clutch without reconnect");
        runFor(100);require(fake::targets.size()==count,"old camera frame or old anchor replayed");
        observation["depth_mm"]=40;fake::touch.positionMm[0]+=1;
        require(waitFor([&]{return fake::targets.size()>count;}),"Touch motion did not resume");
        require(std::abs(fake::pose[2]-before[2]-2)<1e-8,"resume returned to old Z");
    } else {
        require(waitFor([&]{return !controller.realMotionActive();},4000),"fault/cancel did not halt");
        if(scenario=="missing-ack"||scenario=="workspace"||scenario=="cancel"||scenario=="send-fail")
            require(fake::targets.size()==sentBefore,"motion after stop failure or cancellation");
        require(!logged("[CAMERA REBOUND COMPLETE]"),"fault mislabeled complete");
    }
    require(fake::disconnects==0&&fake::touchStops==0,"rebound closed a connection/device");
    require(socket->state()==QAbstractSocket::ConnectedState&&relay.snapshot().sessionEpoch==session,
        "8891 session recreated");
    controller.stopTeleop();producer.stop();
    std::cout<<"PASS: real controller / loopback relay rebound scenario "<<scenario.toStdString()<<'\n';
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
