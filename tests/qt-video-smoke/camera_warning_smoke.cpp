#include "widgets/VideoWidget.h"
#include <QApplication>
#include <QThread>
#include <QFontDatabase>
#include <QTemporaryDir>
#include <iostream>
#include <stdexcept>
#include <limits>
static void require(bool ok,const char* reason){if(!ok)throw std::runtime_error(reason);}
int main(int argc,char** argv){QApplication app(argc,argv);try{
    // The offscreen Windows platform may not enumerate system fonts.
    const int fontId=QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc");
    if(fontId>=0)app.setFont(QFont(QFontDatabase::applicationFontFamilies(fontId).first(),10));
    CameraWarningState state;
    QJsonObject observation{{"valid",true},{"gap_mm",40.0},{"age_ms",10.0}};
    state.receive(observation,1000,1000);
    require(!state.warning(1000),"default warning too early");
    state.setThreshold(50,1000);require(state.warning(1000),"raising threshold did not warn immediately");
    state.setThreshold(20,1000);require(!state.warning(1000),"lowering threshold did not clear old hold");
    state.setThreshold(40,1000);require(state.warning(1000),"inclusive threshold boundary");
    require(!state.fresh(1251)&&state.warning(1251),"expired reading should retain only historical warning");
    require(state.text(1251).contains(QStringLiteral("未知")),"stale distance shown as current");
    require(!state.warning(3001),"warning hold did not expire");
    state.setThreshold(500,3001);require(!state.warning(3001),"threshold update revived stale reading");
    state.receive(observation,3000,3300);require(!state.fresh(3300),"GUI queue delay ignored");
    observation["age_ms"]=240.0;state.receive(observation,4000,4020);
    require(!state.fresh(4020),"relay age and queue delay not combined");
    observation["age_ms"]=0;observation["gap_mm"]="0";state.receive(observation,5000,5000);
    require(!state.fresh(5000),"invalid distance interpreted as zero");
    state.setThreshold(std::numeric_limits<double>::quiet_NaN(),5000);
    require(state.threshold()==30,"invalid saved threshold fallback");
    state.receive({},6000,6000);require(!state.fresh(6000),"missing extension treated as valid");
    QJsonObject depth{{"valid",true},{"method","robot_motion_optical_flow"},
        {"distance_kind","optical_axis_depth"},{"depth_mm",24.0},{"support_points",8},{"age_ms",0.0}};
    state.receive(depth,7000,7000);
    require(state.fresh(7000)&&state.warning(7000),"supported optical depth threshold");
    require(state.liveDepthBelowThreshold(7000),"live optical depth not usable for trigger");
    state.setThreshold(24,7000);
    require(!state.liveDepthBelowThreshold(7000),"rebound threshold must be strict");
    state.setThreshold(30,7000);
    require(!state.liveDepthBelowThreshold(7251),"two-second banner used as live trigger");
    require(state.text(7000).contains(QStringLiteral("光轴深度"))&&
            !state.text(7000).contains(QStringLiteral("估计间隙")),"depth mislabeled as clearance");
    depth["support_points"]=2;state.receive(depth,7100,7100);
    require(!state.fresh(7100),"unsupported close point accepted");
    require(!state.liveDepthBelowThreshold(7100),"weak optical depth triggered motion");
    depth["valid"]=false;depth["reason"]="waiting_for_axial_baseline";depth.remove("depth_mm");
    state.receive(depth,7200,7200);
    require(state.text(7200).contains(QStringLiteral("轴向实际位移")),"unknown reason hidden");
    depth["reason"]="motion_direction_mismatch";depth["reference_attempts"]=2;
    depth["axial_baseline_mm"]=-12.0;depth["tracked_points"]=40;depth["flow_inliers"]=3;
    state.receive(depth,7300,7300);
    require(!state.fresh(7300)&&state.text(7300).contains(QStringLiteral("方向相反"))&&
            state.text(7300).contains(QStringLiteral("光流 3/40")),"direction diagnostics hidden");
    QJsonObject history{{"valid",false},{"held",true},{"reason","stationary_memory"},
        {"method","robot_motion_optical_flow"},{"distance_kind","optical_axis_depth"},
        {"held_depth_mm",24.0},{"held_age_ms",3000.0},{"support_points",8},{"age_ms",10.0}};
    state.receive(history,8000,8000);
    require(state.held(8000)&&!state.fresh(8000)&&!state.warning(8000),"historical data treated as live");
    require(!state.liveDepthBelowThreshold(8000),"stationary memory triggered motion");
    require(state.text(8000).contains(QStringLiteral("停稳记忆"))&&
            state.text(8000).contains(QStringLiteral("24.0"))&&
            state.text(8000).contains(QStringLiteral("非实时")),"history label or value missing");
    require(state.held(8350)&&!state.held(8510),"historical confirmation expiry");
    history["held_age_ms"]=12000.0;state.receive(history,9000,9000);
    require(state.held(9000)&&state.text(9000).contains(QStringLiteral("12.0")),"history source age lost");
    state.receive(depth,9100,9100);require(!state.held(9100),"invalid current state retained history");
    state.receive(history,9200,9200);state.receive({},9250,9250);
    require(!state.held(9250),"disconnect retained memory");
    history["depth_mm"]=24.0;state.receive(history,9300,9300);
    require(!state.held(9300)&&!state.fresh(9300),"ambiguous history/live payload accepted");
    VideoWidget widget;widget.resize(640,360);QImage frame(640,360,QImage::Format_RGB32);
    frame.fill(QColor(60,75,90));widget.setFrame(frame);widget.updateFrame();
    observation={{"valid",true},{"gap_mm",40.0},{"age_ms",0.0}};
    widget.setCameraObservation(observation,CameraWarningState::nowMs());
    widget.setWarningThreshold(50);widget.show();app.processEvents();
    require(widget.cameraWarningText().contains(QStringLiteral("距离过近")),"widget did not re-evaluate threshold");
    require(widget.grab().toImage().pixelColor(2,2).red()>100,"warning banner not painted");
    QTemporaryDir screenshots;require(screenshots.isValid(),"screenshot directory");
    const auto screenshotPath=screenshots.filePath("warning.png");
    require(widget.saveFrame(screenshotPath),"warning screenshot failed");
    const QImage screenshot(screenshotPath);
    require(screenshot.size()==frame.size() && screenshot.pixelColor(2,2).red()>100,
            "native-sized screenshot omitted local warning");
    if(argc==2)require(widget.grab().save(QString::fromLocal8Bit(argv[1])),"preview save failed");
    widget.showNoSignal();widget.updateFrame();
    require(!widget.hasSignal(),"last frame incorrectly reported live");
    require(widget.saveFrame(screenshotPath),"video loss discarded last image");
    const QImage frozen(screenshotPath);
    require(frozen.pixelColor(2,frame.height()-2)!=frame.pixelColor(2,frame.height()-2),
            "frozen screenshot missing stale banner");
    require(frozen.pixelColor(2,frame.height()/2)==frame.pixelColor(2,frame.height()/2),
            "last video frame was blanked");
    widget.setFrame(frame);widget.updateFrame();require(widget.hasSignal(),"video did not recover");
    widget.setWarningThreshold(20);
    require(!widget.cameraWarningText().contains(QStringLiteral("距离过近")),"widget kept previous warning");
    QThread::msleep(300);widget.updateFrame();
    require(widget.cameraWarningText().contains(QStringLiteral("未知")),"frozen video retained current distance");
    std::cout<<"Manual threshold, immediate re-evaluation, warning hold, stale/malformed observations and video overlay passed\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}}
