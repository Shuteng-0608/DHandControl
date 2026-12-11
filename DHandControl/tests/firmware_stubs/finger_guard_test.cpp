#include "FingerGuard.h"
#include "FingerGuardBus.h"
#include "FingerGuardRuntime.h"
#include <cassert>
#include <iostream>
#include <vector>
using namespace mh6;

FingerLimits benchLimits() {
    FingerLimits c;
    // Synthetic units for tests only. These are not suggested hardware loads.
    c.forceControlEnabled=true; c.forceSign=1;
    c.releaseForceG=50; c.contactForceG=100; c.holdForceG=150;
    c.limitForceG=250; c.dangerForceG=400; c.continuousCurrentMa=200;
    c.tripCurrentMa=500; c.maximumTemperatureC=60;
    c.speedStepsPerSecond=200; c.contactMs=10; c.releaseMs=20;
    c.overCurrentMs=20; c.commandTimeoutMs=500; return c;
}
FingerFeedback sample(int pos,int force=0,int current=50) {
    FingerFeedback f; f.position=pos; f.forceG=force; f.currentMa=current; f.temperatureC=25;
    return f;
}
std::vector<uint8_t> v2reply(uint8_t id,uint8_t cmd,uint16_t reg,int pos=100,int force=0) {
    std::vector<uint8_t> p={0xAA,0x55,15,id,cmd,uint8_t(reg),uint8_t(reg>>8),
        0x34,0x12,uint8_t(pos),uint8_t(pos>>8),0x56,0x04,uint8_t(force),uint8_t(force>>8),
        0x89,0x07,32,0,0};
    p.back()=FingerGuardBus::checksum(p.data(),19); return p;
}
void busTests() {
    HardwareSerial uart; FingerGuardBus bus(uart);
    assert(bus.query(2,100));
    assert(uart.writes.back()==std::vector<uint8_t>({0x55,0xAA,3,2,0x30,0,0,0x35}));
    auto good=v2reply(2,0x30,0,0x345,-1234);
    // Noise, wrong ID/command/address, CRC failure and old 22-byte replies cannot pass.
    for (int kind=0;kind<4;++kind) {
        auto bad=good;
        if(kind==0)bad[3]=3;
        if(kind==1)bad[4]=0x32;
        if(kind==2)bad[5]=1;
        if(kind!=3)bad.back()=FingerGuardBus::checksum(bad.data(),19);
        else bad.back()^=1;
        for(auto b:bad)uart.input.push_back(b);
        assert(bus.poll(101,5)==FingerGuardBus::Result::None);
    }
    for(size_t i=0;i<good.size();++i) {
        uart.input.push_back(good[i]);
        auto result=bus.poll(101,5);
        assert(result==(i+1==good.size()?FingerGuardBus::Result::Good:FingerGuardBus::Result::None));
    }
    assert(bus.feedback.position==0x345 && bus.feedback.forceG==-1234);
    assert(bus.feedback.currentMa==0x456 && bus.feedback.forceAdc==0x789);
    assert(bus.feedback.temperatureC==32 && bus.feedback.errors==0);
    uint16_t words[5]={5,0,250,200,300};
    assert(bus.write(2,0x25,words,5,102));
    auto frame=uart.writes.back();
    assert(frame.size()==18 && frame[2]==13 && frame[4]==0x32 && frame[5]==0x25);
    assert(frame[7]==5 && frame[11]==250 && frame[15]==44 && frame[16]==1);
    assert(frame.back()==FingerGuardBus::checksum(frame.data(),17));
    assert(!bus.query(3,103));
    for(auto b:v2reply(2,0x32,0x25)) uart.input.push_back(b);
    assert(bus.poll(108,5)==FingerGuardBus::Result::Timeout);
}
void runtimeTests() {
    HardwareSerial uart; FingerGuardRuntime rt(uart);
    rt.begin(); uint8_t ids[5]={1,2,3,4,5}; int16_t goals[5]={300,300,300,300,300};
    // The deployed profile is enabled, but boot alone cannot send motion.
    assert(rt.configured() && !rt.palmsAllowed(100));
    rt.tick(100);
    assert(uart.writes.size()==1 && uart.writes[0][4]==0x30);
    for(const auto &f:rt.fingers) assert(!f.hasTarget);
    FingerLimits cfg[5]; for(auto &c:cfg)c=benchLimits();
    rt.begin(cfg,false);
    assert(!rt.configured() && !rt.accept(5,ids,goals,100));
    rt.begin(cfg,true);
    assert(rt.accept(5,ids,goals,100));
    assert(!rt.beginIdMaintenance());
    uint32_t fakeNow=100;
    uart.onWrite=[&](const std::vector<uint8_t>& q) {
        auto p=v2reply(q[3],q[4],q[5]|(q[6]<<8),100,0);
        // current must remain below synthetic limits.
        p[11]=50;p[12]=0;p.back()=FingerGuardBus::checksum(p.data(),19);
        for(auto b:p)uart.input.push_back(b);
    };
    for (;fakeNow<180;++fakeNow) rt.tick(fakeNow);
    for(const auto &f:rt.fingers)assert(f.hasFeedback && f.state!=FingerState::Fault);
    // Scheduler writes only V2.0.4 commands, serialized with >=4ms slot spacing.
    for(const auto &q:uart.writes) assert(q[4]==0x30 || q[4]==0x32);
    bool motion=false;
    for(const auto &q:uart.writes) if(q[4]==0x32) {
        assert(q[5]!=0x20); // Preserve the actuator's native overcurrent setting.
        if(q[5]!=0x25) continue;
        motion=true; assert(q.size()==18); assert(q[7]==0); // position mode
        assert(q[11]==0 && q[12]==0); // unused force register
    }
    assert(motion);
    uint16_t regs[86]; rt.registers(regs,86,180);
    assert(regs[0]==0x4647 && regs[2]==0x1F03 && regs[3]==0x0204);
    assert(regs[8]==300 && regs[6+15]==1);
    const auto before=uart.writes.size();
    goals[0]=2000; assert(!rt.accept(5,ids,goals,180));
    assert(uart.writes.size()==before && rt.fingers[0].desired==300);
    // Valid other fingers do not overwrite the replaced F1 opening destination.
    int16_t open=20; assert(rt.accept(1,ids,&open,181));
    rt.tick(181); rt.tick(182); rt.tick(184); rt.tick(185);
    assert(rt.fingers[0].desired==20);
    // Offline diagnostics/targets never enqueue historical destination values.
    int16_t latest=40; assert(rt.accept(1,ids,&latest,186));
    latest=60; assert(rt.accept(1,ids,&latest,187));
    assert(rt.fingers[0].desired==60);
    // No replies: bounded timeout, fault latch and quarantined late RX.
    uart.onWrite=nullptr;
    for(uint32_t t=190;t<400;++t) rt.tick(t);
    bool fault=false; for(const auto &f:rt.fingers) fault|=f.state==FingerState::Fault;
    assert(fault);
    // One-finger commissioning cannot enable the other fingers or the palms.
    HardwareSerial singleUart; FingerGuardRuntime single(singleUart);
    FingerLimits isolated[5]; isolated[0]=benchLimits(); single.begin(isolated,true,1);
    assert(single.configured() && !single.palmsAllowed(100));
    int16_t goal=100; uint8_t first=1,second=2;
    assert(single.accept(1,&first,&goal,100)); assert(!single.accept(1,&second,&goal,100));
    single.registers(regs,86,100); assert(regs[2]==0x0103);
}

// Use the production state machine with a synthetic linear spring. Values here
// validate control logic; stiffness and time constants are not a model of LASF.
void springTest(int stiffness, int polarity) {
    FingerGuard g;
    g.limits=fingerGuardLimits(2);
    g.limits.forceSign=polarity;
    int x=100;
    int goal=230;
    bool blocked=true;
    uint32_t now=100;
    int peakForce=0;
    auto step=[&]() {
        int load=blocked ? std::max(0,x-150)*stiffness : 0;
        peakForce=std::max(peakForce,load);
        g.observe(sample(x,load*polarity),now);
        g.setTarget(goal,now);
        auto act=g.decide(now,true);
        assert(act.mode==0 && std::abs(act.target-x)<=6);
        assert(act.target>=20 && act.target<=g.limits.maximum);
        x=act.target;
        now+=20;
    };
    for(int i=0;i<130;++i) step();
    assert(g.state==FingerState::Holding);
    assert(std::abs(stiffness*(x-150)-400)<=stiffness);
    assert(peakForce<=g.limits.holdForceG+stiffness);
    assert(peakForce<g.limits.dangerForceG);
    std::cout<<"spring "<<stiffness<<" gf/step | polarity "<<polarity
             <<" | steady "<<stiffness*(x-150)<<" gf | peak "<<peakForce<<" gf\n";
    int held=x;
    goal=270;
    for(int i=0;i<15;++i) step();
    assert(std::abs(x-held)<=1);
    goal=240; // Latest goal replaces 270 during contact.
    blocked=false;
    for(int i=0;i<70;++i) step();
    assert(x==240 && g.state==FingerState::Following);
    goal=100;
    for(int i=0;i<50;++i) step();
    assert(x==100);
    blocked=true; goal=300;
    for(int i=0;i<50;++i) step();
    assert(g.state==FingerState::Holding);
    held=x; goal=20; step();
    assert(g.state==FingerState::Opening && x<held);
    for(int i=0;i<80;++i) step();
    assert(x==20);
}
void boundaryTests() {
    FingerGuard g; g.limits=fingerGuardLimits(2);
    g.observe(sample(9,13,11),100); assert(g.clearLatch());
    g.setTarget(20,100);
    g.observe(sample(9,350),120);
    assert(g.decide(120,true).target==20 && g.state==FingerState::Opening);
    g.setTarget(240,140);
    g.observe(sample(100,350),140); g.observe(sample(100,350),180);
    auto a=g.decide(180,true);
    assert(g.state==FingerState::Holding && a.upper==110);
    for(uint32_t t=200;t<800;t+=20) {
        g.observe(sample(100,305),t);
        a=g.decide(t,true); assert(a.target<=110);
    }
    assert(a.target==110);
    // Shrinking the requested grasp below the envelope must cap the next target.
    g.setTarget(104,800); g.observe(sample(100,305),800);
    assert(g.decide(800,true).target<=104);
    g.observe(sample(100,650),820);
    assert(g.decide(820,true).target<100);
    auto old=g;
    assert(old.decide(921,true).mode==0xFE);
    g.observe(sample(100,1000),840); assert(g.decide(840,true).mode==0xFD);
    g.setTarget(20,850); assert(g.decide(850,true).mode==0xFD && !g.clearLatch());
    g.observe(sample(100,0),860); assert(g.clearLatch() && !g.hasTarget);
    auto f=sample(100,0,1200); g.observe(f,880); assert(g.reason==FingerReason::OverCurrent);
    f=sample(100); f.errors=1; g.observe(f,900); assert(g.reason==FingerReason::DriverFault);
    f=sample(100); f.temperatureC=46; g.observe(f,920); assert(g.reason==FingerReason::OverTemperature);
    g.observe(sample(1821),940); assert(g.reason==FingerReason::PositionInvalid);
}
void delayedActuatorTest() {
    FingerGuard g;
    g.limits=fingerGuardLimits(2);
    int actual=100, lastTarget=100;
    for (uint32_t t=20;t<4020;t+=20) {
        // One sample of lag and at most three physical steps per interval.
        int force=std::max(0,actual-150)*35;
        g.observe(sample(actual,force),t);
        g.setTarget(300,t);
        auto action=g.decide(t,true);
        assert(action.mode==0);
        assert(std::abs(action.target-actual)<=10);
        actual+=std::max(-3,std::min(3,lastTarget-actual));
        lastTarget=action.target;
    }
    assert(g.state==FingerState::Holding && std::abs((actual-150)*35-400)<=35);
}

void sustainedCurrentTest() {
    FingerGuard g; g.limits=fingerGuardLimits(1);
    g.setTarget(300,100);
    for(uint32_t t=100;t<200;t+=20) {
        g.observe(sample(200,0,850),t);
        assert(g.decide(t,true).mode==0);
    }
    g.observe(sample(200,0,850),200);
    assert(g.decide(200,true).mode==0xFD && g.reason==FingerReason::OverCurrent);
}

void leaseTest() {
    HardwareSerial uart;
    FingerGuardRuntime rt(uart); rt.begin();
    const uint8_t id=2;
    int16_t goal=500;
    auto &f=rt.fingers[1];
    uint32_t start=0xffffff20;
    f.observe(sample(100),start);
    assert(rt.accept(1,&id,&goal,start,true));
    assert(f.decide(start,true).mode==0);
    f.observe(sample(101),start+301);
    assert(f.decide(start+301,true).mode==0xFE && f.reason==FingerReason::CommandExpired);
    goal=200;
    assert(rt.accept(1,&id,&goal,start+310,true));
    assert(f.decide(start+310,true).mode==0 && f.applied<=111);
    assert(rt.accept(1,&id,&goal,start+311)); // Manual one-shot.
    f.observe(sample(102),start+800);
    assert(f.decide(start+800,true).mode==0);
}
int main() {
    for (uint8_t id=1; id<=5; ++id) {
        const auto cfg=fingerGuardLimits(id);
        std::cout << "bounds F" << int(id) << " " << cfg.minimum << " " << cfg.maximum << "\n";
    }
    busTests(); runtimeTests(); boundaryTests(); leaseTest(); delayedActuatorTest(); sustainedCurrentTest();
    for(int k:{30,50}) for(int sign:{-1,1}) springTest(k,sign);
    std::cout<<"finger guard scenarios: OK\n";
}
