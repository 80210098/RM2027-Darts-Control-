// Run the real Linux client against the real firmware protocol/controller over a PTY.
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
    int master,slave;char device[256];
    assert(openpty(&master,&slave,device,nullptr,nullptr)==0);
    fcntl(master,F_SETFL,O_NONBLOCK);
    VisionLink host(device);DartVisionInit();
    DartVisionFeedback f{2.0f,0.0f,-6.0f,6.0f,7,0,1};
    using Clock=std::chrono::steady_clock;auto start=Clock::now();
    unsigned phase=0;uint32_t acceptedAt=0,oldSession=0;
    bool manual=false;
    for(;;){
        uint32_t now=uint32_t(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-start).count());
        assert(now<6000);
        host.poll();
        uint8_t bytes[256];ssize_t n;
        while((n=read(master,bytes,sizeof(bytes)))>0)DartVisionReceive(bytes,size_t(n));
        float goal=DartVisionStep(1,!manual,&f,now);
        DVFrame status{};DartVisionGetStatus(&status);uint8_t out[DV_PACKET_SIZE];DVEncode(&status,out);
        // Split every firmware reply to exercise stream assembly in the C++ client.
        assert(write(master,out,7)==7);assert(write(master,out+7,DV_PACKET_SIZE-7)==DV_PACKET_SIZE-7);
        host.poll();
        if(phase==0){
            if(auto grant=host.captureGrant()){
                host.submit(*grant,0.1,60);host.submit(*grant,0.1,60); // Duplicate must be suppressed.
                phase=1;
            }
        }else if(phase==1 && dart_vision.accepted){
            assert(dart_vision.accepted==1 && std::abs(goal-2.07f)<0.001f);
            acceptedAt=now;oldSession=dart_vision.session;phase=2;
        }else if(phase==2 && now-acceptedAt>100){
            assert(dart_vision.accepted==1);
            manual=true;phase=3;
        }else if(phase==3){
            assert(!host.captureGrant());
            // Reset firmware while retaining the same OS serial connection.
            DartVisionInit();manual=false;phase=4;
        }else if(phase==4 && dart_vision.session && dart_vision.session!=oldSession && dart_vision.capture_ready){
            auto grant=host.captureGrant();assert(grant);
            host.submit(*grant,std::nullopt,60);phase=5;
        }else if(phase==5 && dart_vision.rejected){
            assert(dart_vision.accepted==0);break;
        }
        // Fake mechanism follows the firmware target; motor PID has separate integration tests.
        f.angle_deg=goal;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    close(master);close(slave);
    std::cout<<"PASS real C++ USB client <-> real C controller: handshake, split packets, once-only correction, manual mode, MCU reset, invalid target\n";
}
