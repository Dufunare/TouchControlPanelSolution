#include <winsock2.h>
#include "../ControlBackend/include/CommunicationBackend.h"
#include <atomic>
#include <cassert>
#include <chrono>
#include <iostream>
#include <thread>

int main() {
    WSADATA data{};assert(WSAStartup(MAKEWORD(2,2),&data)==0);
    SOCKET listener=socket(AF_INET,SOCK_STREAM,IPPROTO_TCP);
    sockaddr_in address{};address.sin_family=AF_INET;address.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
    assert(bind(listener,reinterpret_cast<sockaddr*>(&address),sizeof(address))==0);
    assert(listen(listener,2)==0);int size=sizeof(address);
    assert(getsockname(listener,reinterpret_cast<sockaddr*>(&address),&size)==0);
    touchpanel::CommunicationBackend backend;
    std::atomic<int> lost{0},modeReplies{0},rejected{0},stopReplies{0},duplicateStops{0};
    backend.setConnectionCallback([&](bool connected){if(!connected)++lost;});
    backend.setOperationCallback([&](const std::string& op,bool ok,const std::string&){
        if(op=="RobotMode" && ok)++modeReplies;
        if(op=="ClearError" && !ok)++rejected;
        if(op=="ResetRobot" && ok)++stopReplies;
        if(op=="ResetRobot" && !ok)++duplicateStops;
    });
    for(int iteration=0;iteration<2;++iteration) {
        backend.connectTransit("127.0.0.1",ntohs(address.sin_port));
        assert(backend.isTransitConnected());
        SOCKET peer=accept(listener,nullptr,nullptr);assert(peer!=INVALID_SOCKET);
        DWORD timeout=2000;setsockopt(peer,SOL_SOCKET,SO_RCVTIMEO,reinterpret_cast<char*>(&timeout),sizeof(timeout));
        std::string received;char buffer[512];
        while(received.find("RelayHeartbeat()") == std::string::npos) {
            int n=recv(peer,buffer,sizeof(buffer),0);assert(n>0);received.append(buffer,n);
        }
        // No motion is generated while the periodic lease remains alive.
        received.clear();int n=recv(peer,buffer,sizeof(buffer),0);assert(n>0);received.append(buffer,n);
        assert(received.find("RelayHeartbeat()")!=std::string::npos);
        assert(received.find("Servo")==std::string::npos);
        // Exercise actual command send and reply, not just heartbeats.
        auto readUntil=[&](const std::string& expected){
            std::string bytes;
            while(bytes.find(expected)==std::string::npos) {
                const int count=recv(peer,buffer,sizeof(buffer),0);
                assert(count>0);bytes.append(buffer,count);
            }
        };
        auto await=[&](const std::atomic<int>& count,int expected){
            const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(2);
            while(count.load()<expected && std::chrono::steady_clock::now()<until)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            assert(count.load()==expected);
        };
        backend.requestRobotMode();
        readUntil("29999|RobotMode()");
        const char mode[]="0,{5},RobotMode();";
        assert(send(peer,mode,sizeof(mode)-1,0)>0);
        await(modeReplies,iteration*2+1);
        backend.clearError();
        readUntil("29999|ClearError()");
        const char reject[]="ERROR|command_rejected|command=ClearError,reason=stop_pending,waiting for idle;";
        assert(send(peer,reject,sizeof(reject)-1,0)>0);
        await(rejected,iteration+1);
        assert(backend.isTransitConnected() && lost.load()==iteration);
        backend.requestRobotMode();
        readUntil("29999|RobotMode()");
        assert(send(peer,mode,sizeof(mode)-1,0)>0);
        await(modeReplies,iteration*2+2);
        assert(backend.isTransitConnected());
        backend.requestControlledStop();
        readUntil("29999|ResetRobot()");
        // A repeated stop while awaiting the first ACK must not cancel
        // that pending operation. Then test the relay's explicit refusal
        // once its ACK was received but physical idle is still pending.
        backend.requestControlledStop();
        const char stopAck[]="0,{},ResetRobot();";
        assert(send(peer,stopAck,sizeof(stopAck)-1,0)>0);
        await(stopReplies,iteration+1);
        assert(duplicateStops.load()==iteration);
        backend.requestControlledStop();
        readUntil("29999|ResetRobot()");
        const char duplicate[]="ERROR|command_rejected|command=ResetRobot,reason=stop_already_pending,waiting for idle;";
        assert(send(peer,duplicate,sizeof(duplicate)-1,0)>0);
        await(duplicateStops,iteration+1);
        assert(backend.isTransitConnected() && lost.load()==iteration);
        // Actual motion faults still disconnect; only confirmed unrouted
        // ordinary requests / redundant stops are nonfatal.
        const std::string failure=iteration==0?"ERROR|motion_interlocked|test;":"ERROR|motion_safety_stop|test;";
        assert(send(peer,failure.data(),static_cast<int>(failure.size()),0)>0);
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
        while(lost.load()<=iteration && std::chrono::steady_clock::now()<deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        assert(!backend.isTransitConnected() && lost.load()>iteration);
        // Reconnect must join old threads even though connected is already false.
        closesocket(peer);
    }
    backend.disconnectTransit();closesocket(listener);WSACleanup();
    std::cout<<"Real backend heartbeat, ordinary command replies, correlated nonfatal rejection, fatal motion error and reconnect passed\n";
}
