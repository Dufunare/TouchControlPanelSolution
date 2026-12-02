#include "RelayVideoClient.h"
#include <QCoreApplication>
#include <QEventLoop>
#include <QHostAddress>
#include <QMetaObject>
#include <QNetworkDatagram>
#include <QThread>
#include <QUdpSocket>
#include <QElapsedTimer>
#include <iostream>
#include <stdexcept>
#include <functional>
static bool until(const std::function<bool()>& f,int timeout=3000){
    QElapsedTimer clock;clock.start();while(clock.elapsed()<timeout){
        QCoreApplication::processEvents(QEventLoop::AllEvents,10);
        if(f())return true;QThread::msleep(2);
    }return f();
}
static void check(bool condition,const char* why){if(!condition)throw std::runtime_error(why);}
int main(int argc,char** argv){QCoreApplication app(argc,argv);try{
    QUdpSocket relay;check(relay.bind(QHostAddress::LocalHost,0),"bind");
    RelayVideoClient client;
    client.start(QStringLiteral("127.0.0.1"),relay.localPort());
    quint16 sourcePort=0;
    auto got=[&](const QByteArray& expected){
        return until([&]{while(relay.hasPendingDatagrams()){
            auto d=relay.receiveDatagram();
            if(d.data()==expected){
                if(sourcePort)check(d.senderPort()==sourcePort,"socket changed");
                else sourcePort=d.senderPort();
                return true;
            }
        }return false;},3000);
    };
    check(got("VIDEO_START"),"legacy default");
    client.setFeatureOverlayEnabled(false);
    check(got("VIDEO_START_PLAIN"),"live off");
    check(got("VIDEO_START_PLAIN"),"heartbeat reversed off");
    client.setFeatureOverlayEnabled(true);
    check(got("VIDEO_START"),"live on");
    client.stop();check(got("VIDEO_STOP"),"stop");
    client.setFeatureOverlayEnabled(false);
    client.start(QStringLiteral("127.0.0.1"),relay.localPort());
    sourcePort=0;check(got("VIDEO_START_PLAIN"),"restart remembered setting");
    client.stop();
    std::cout<<"PASS: overlay switch, stable UDP endpoint, heartbeat and restart\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
