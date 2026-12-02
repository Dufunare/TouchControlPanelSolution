#include "../shared/CameraRebound.h"
#include "../shared/FixedAxisServoP.h"
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace touchpanel::teleop;
using Action=CameraRebound::Action;
static void require(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
static Pose6 origin{200,0,200,180,0,0};
static void stopped(CameraRebound& r,Pose6 actual=origin,bool outside=false) {
    require(r.begin(10,1000,10),"begin");
    require(r.tick(actual,true,11,1033,33).action==Action::None,"idle before ACK");
    require(r.acknowledgeStop(11),"stop ACK");
    for(int i=0;i<4;++i)r.tick(actual,true,11,1066+i*33,33);
    require(r.phase()==CameraRebound::Phase::Stopping,"duplicate idle counted");
    r.tick(actual,true,12,1200,33);r.tick(actual,true,13,1233,33);
    r.tick(actual,false,14,1266,33);
    r.tick(actual,true,15,1299,33);r.tick(actual,true,16,1332,33);
    require(r.phase()==CameraRebound::Phase::Stopping,"non-idle did not reset count");
    require(r.tick(actual,true,17,1365,33).action==(outside?Action::Fault:Action::None),"capture sent motion or missed invalid goal");
}
int main(){try{
    CameraRebound r;
    require(!r.begin(0,1000,1)&&!r.begin(101,1000,1)&&
        !r.begin(std::numeric_limits<double>::quiet_NaN(),1000,1),"invalid distance");
    require(!r.begin(10,1000,0),"invalid sequence");
    stopped(r);
    require(r.phase()==CameraRebound::Phase::Lifting,"stop did not allow lift");
    require(!r.begin(10,1400,18),"reentrant trigger");
    Pose6 actual=origin;
    auto previous=actual;
    std::int64_t now=1365;std::uint64_t seq=17;
    int sends=0,stops=0;
    while(r.phase()==CameraRebound::Phase::Lifting) {
        now+=33;++seq;
        auto out=r.tick(actual,true,seq,now,33);
        require(out.action!=Action::Fault,"normal retreat faulted");
        if(out.action==Action::Send) {
            require(out.target[0]==origin[0]&&out.target[1]==origin[1],"lateral movement");
            for(int i=3;i<6;++i)require(out.target[i]==origin[i],"rotation changed");
            require(out.target[2]>previous[2]&&out.target[2]<=210&&
                out.target[2]-previous[2]<=0.330001,"direction/step/endpoint");
            require(r.lastTarget()==previous,"unwritten target was committed");
            require(r.acknowledgeSent(out.target),"sent target rejected");
            actual=previous=out.target;++sends;
        } else if(out.action==Action::Stop)++stops;
        require(sends<100,"unbounded trajectory");
    }
    require(sends>1&&stops==1&&actual[2]==210,"retreat endpoint or stop count");
    require(r.tick(actual,true,++seq,now+=33,33).action==Action::None,"completion before final ACK");
    require(r.acknowledgeStop(seq),"final ACK");
    for(int i=0;i<2;++i)require(r.tick(actual,true,++seq,now+=33,33).action==Action::None,"premature completion");
    require(r.tick(actual,true,++seq,now+=33,33).action==Action::Complete&&!r.active(),"completion");

    // Holding Touch throughout retreat cannot capture old or new anchors.
    FixedAxisServoP clutch;ManualAxisMap map;Vec3 hand{10,20,30};
    clutch.reset();require(clutch.configureSixAxis(actual),"preserve six-axis mode");
    const auto rotation=servoPRotation(actual);
    for(int i=0;i<5;++i) {
        auto out=clutch.tick(true,hand,actual,true,++seq,map,false,identity(),rotation);
        require(out.action!=ServoPAction::Captured&&out.action!=ServoPAction::Send,"held button resumed");
    }
    for(int i=0;i<3;++i)clutch.tick(false,hand,actual,true,++seq,map,false,identity(),rotation);
    require(clutch.phase()==ServoPPhase::Ready,"release did not rearm");
    require(clutch.tick(true,hand,actual,true,++seq,map,false,identity(),rotation).action==ServoPAction::Captured,
            "new press not captured");
    require(clutch.anchorRobot()==actual&&clutch.anchorTouch()==hand,"stale anchors after rebound");

    r.reset();require(r.begin(10,1000,1),"restart");
    require(r.tick(origin,true,2,2501,33).action==Action::Fault,"missing stop ACK timeout");
    r.reset();auto high=origin;high[2]=495;stopped(r,high,true);
    require(r.phase()==CameraRebound::Phase::Stopping,"workspace silently clipped");
    require(r.tick(high,true,18,1398,33).action==Action::Fault,"outside goal allowed");
    r.reset();auto shifted=origin;shifted[0]+=1;shifted[2]+=2;stopped(r,shifted);
    require(r.goal()[0]==shifted[0]&&r.goal()[2]==shifted[2]+10,"used pre-stop position");
    r.reset();stopped(r);
    require(r.tick(origin,true,18,1466,101).action==Action::Fault,"late tick allowed");
    r.reset();stopped(r);
    auto out=r.tick(origin,true,18,1398,33);
    auto wrong=out.target;wrong[0]+=1;
    require(!r.acknowledgeSent(wrong),"wrong send committed");
    require(r.tick(origin,true,19,1431,33).action==Action::Fault,"uncommitted send ignored");
    r.reset();stopped(r);
    now=1365;seq=17;
    for(int i=0;i<20;++i) {
        out=r.tick(origin,true,++seq,now+=33,33);
        if(out.action==Action::Send)require(r.acknowledgeSent(out.target),"stall send");
    }
    require(r.lastTarget()[2]<=202,"unbounded lead while stalled");
    require(r.tick(origin,true,++seq,3000,33).action==Action::Fault,"stalled motion not stopped");
    std::cout<<"PASS: rebound stop barriers, +Z trajectory, endpoint, workspace, stall, timing and re-clutch\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
