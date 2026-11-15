#include "vision_link.hpp"
extern "C" {
#include "dart_vision.h"
}
#include <cassert>
#include <cmath>
#include <chrono>
#include <fcntl.h>
#include <iostream>
#include <thread>
#include <unistd.h>
#ifdef __APPLE__
#include <util.h>
#else
#include <pty.h>
#endif
int main()
{
    int master,slave;char device[256];assert(openpty(&master,&slave,device,nullptr,nullptr)==0);
    fcntl(master,F_SETFL,O_NONBLOCK);
    VisionLink host(device);DartVisionInit();
    DartVisionFeedback f{2,0,-6,6,7,0,1};
    using Clock=std::chrono::steady_clock;auto start=Clock::now();
    unsigned phase=0;uint32_t phaseAt=0;bool manual=false;
    host.poll();
    for(;;){
        uint32_t now=uint32_t(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-start).count());assert(now<6000);
        if(phase<4){
            uint8_t bytes[DV_FEEDBACK_SIZE];DVEncodeYawFeedback(f.angle_deg,bytes);
            assert(write(master,bytes,7)==7);assert(write(master,bytes+7,DV_FEEDBACK_SIZE-7)==DV_FEEDBACK_SIZE-7);
        }
        host.poll();
        if(auto actual=host.yawDegrees())assert(std::abs(*actual-f.angle_deg)<0.001);
        uint8_t bytes[256];ssize_t n;
        while((n=read(master,bytes,sizeof(bytes)))>0)DartVisionReceive(bytes,size_t(n));
        float goal=DartVisionStep(1,!manual,&f,now);
        if(phase==0 && host.yawDegrees()){
            assert(!host.sendYaw(NAN));assert(!host.sendYaw(7));
            assert(host.sendYaw(2.1f));phase=1;
        }else if(phase==1 && dart_vision.accepted){
            assert(std::abs(goal-2.1f)<0.001f);
            assert(host.sendYaw(2.1f));phase=2;
        }else if(phase==2 && dart_vision.accepted==2){
            assert(std::abs(goal-2.1f)<0.001f);manual=true;phase=3;phaseAt=now;
        }else if(phase==3 && now-phaseAt>20){
            assert(host.sendYaw(3));phase=4;phaseAt=now;
        }else if(phase==4 && now-phaseAt>200){
            assert(!host.yawDegrees() && !host.sendYaw(3));
            assert(dart_vision.accepted==2 && !dart_vision.link_online);manual=false;
            DartVisionInit();phase=5;
        }else if(phase==5){
            // Protocol has no handshake: a fresh encoder yaw after MCU reset is sufficient.
            uint8_t packet[DV_FEEDBACK_SIZE];DVEncodeYawFeedback(f.angle_deg,packet);assert(write(master,packet,sizeof(packet))==sizeof(packet));
            host.poll();assert(host.sendYaw(-1));phase=6;
        }else if(phase==6 && dart_vision.accepted){assert(goal==-1);break;}
        f.angle_deg=goal;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    close(master);close(slave);
    std::cout<<"PASS actual C++ <-> C via PTY: 8-byte encoder yaw, 8-byte target yaw, split frames, absolute/idempotent target, manual exclusion, stale encoder feedback, MCU restart\n";
}
