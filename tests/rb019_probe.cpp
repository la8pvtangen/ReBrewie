#define main original_harness_main
#include "full_brew_simulator.cpp"
#undef main
static void quiet(const std::string& context) {
    check(!m.speed&&!b.speed&&!gpio[INLET_1]&&!gpio[INLET_2]&&
          !controller.mashTarget&&!controller.boilTarget&&!valveRoutePending,context);
}
static void sustain(const std::string& context, unsigned ms=10000){
    const auto writes=nonzeroDacWrites;
    for(unsigned t=0;t<ms;t+=20){advance(20);quiet(context);}
    check(nonzeroDacWrites==writes,context+" no nonzero DAC write");
}
static void pending(unsigned offset,bool inlet=true){
    auto r=boil(0,300);
    if(inlet){r[STEP_SECONDARY]=4;r[STEP_WATER_INLET]=1;}
    send(r);
    for(unsigned n=0;n<2000&&!valveRoutePending;++n)advance(5);
    check(valveRoutePending&&Valve_Movement_Busy(),"P103 pending moving route");
    advance(offset);
    check(valveRoutePending&&Valve_Movement_Busy(),"pending at injection");
}
int main(int argc,char** argv){
    check(argc==3,"case and offset");
    std::string mode=argv[1];unsigned offset=std::stoul(argv[2]);
    boot();advance(10000);
    if(mode=="manual-resume"||mode=="manual-next"){
        auto r=boil(0,300);send(r);accept(0);send(boil(1,300));
        command("P127");sustain("manual interruption holds buffered successor",3000);
        check(manualRouteHold&&currStep==0&&newStep,"explicit handoff required");
        if(mode=="manual-resume"){
            command("P202");accept(0);inBoil();
        }else{
            command("P204");accept(1);inBoil();
        }
        check(!manualRouteHold,"explicit command releases manual hold");
    }else if(mode=="cool-pending"){
        send(boil(0,300));accept(0);
        auto r=recipe(1,10,300);route(r,0,120,0,1,0,1);
        r[STEP_COOL_VALVE]=1;r[STEP_BOIL_TEMP]=200;
        send(r);command("P204");
        for(unsigned t=0;t<2000&&!valveRoutePending;t+=5)advance(5);
        check(valveRoutePending&&Valve_Movement_Busy(),"cooling route pending");
        while(valveRoutePending){
            check(!controller.cooling&&!controller.boilTarget&&!m.speed&&!b.speed&&!gpio[INLET_2],"no cooling/heating or pump until route completes");
            advance(5);
        }
        accept(1);
        check(controller.cooling&&controller.boilTarget==20&&b.speed==120&&valveState[VALVE_COOL]==VALVE_OPEN_ANGLE,"cooling activates on completed route");
    }else if(mode=="invalid-valve"||mode=="invalid-angle"){
        rbActualSetValve(mode=="invalid-valve"?10:VALVE_BOIL_IN,mode=="invalid-valve"?1:254);
        check(valveFaultLatch,"invalid target triggers existing interlock");
        sustain("invalid valve command");
    }else if(mode=="sparge-natural"||mode=="sparge-boil-fault"||mode=="sparge-mash-fault"){
        send(sparge(0,300));accept(0);
        auto state=[&](){for(auto i=events.rbegin();i!=events.rend();++i)if(i->id==RB_SPARGE_STATE)return unsigned(i->b);return 0u;};
        const unsigned target=mode=="sparge-mash-fault"?3:mode=="sparge-boil-fault"?5:7;
        unsigned reached=0;
        for(unsigned t=0;t<100000&&state()!=target;t+=20){
            advance(20);
            const unsigned st=state();
            if(st==3&&!(reached&1)){check(m.speed&&!b.speed&&valveState[VALVE_BOIL_IN]==VALVE_OPEN_ANGLE&&valveState[VALVE_MASH_IN]==VALVE_CLOSE_ANGLE,"mash-to-boil natural flow route");reached|=1;}
            if(st==5&&!(reached&2)){check(b.speed&&!m.speed&&valveState[VALVE_MASH_IN]==VALVE_OPEN_ANGLE&&valveState[VALVE_BOIL_IN]==VALVE_CLOSE_ANGLE,"boil-to-mash natural flow route");reached|=2;}
            if(Valve_Movement_Busy())check(!m.speed&&!b.speed,"sparge route movement stops both pumps");
            check(!spargeFlowFault&&!valveFaultLatch,"natural sparge no fault");
        }
        check(state()==target,"natural sparge target reached without modifying pump state or tachs");
        if(mode=="sparge-natural"){
            check(reached==3,"both natural directions visited");
            send(boil(1,300));command("P204");accept(1);inBoil();
        }else{
            // Qualified driver flags injected, not direct scheduler latch writes.
            controller.mashError=true;controller.boilError=true;advance(10);
            quiet("combined thermal fault during physical transfer");
            check(thermalFaultLatch==6,"combined thermal latch");
            sustain("combined thermal fault during sparge");
            check(Serial.tx.find("E007,")!=std::string::npos&&Serial.tx.find("E008,")!=std::string::npos,"both thermal notifications delivered");
        }
    }else if(mode=="fill-closure"){
        auto r=recipe(0,1,300);r[STEP_WATER]=80;send(r);accept(0);
        uint32_t closureAt=0,nextAt=0;
        for(unsigned t=0;t<150000&&!nextAt;t+=20){
            advance(20);
            for(const auto& e:events)if(e.id==RB_FILL_STATE){
                if(e.a==7&&e.b==15)closureAt=e.ms;
                if(e.a==15&&e.b==8)nextAt=e.ms;
            }
            if(closureAt&&!nextAt)check(!gpio[INLET_1]&&!b.speed,"fill close wait is inert");
        }
        check(closureAt&&nextAt&&nextAt-closureAt>=800,"fill waits for queued closure");
        check(valveState[VALVE_BOIL_RET]==VALVE_CLOSE_ANGLE&&valveState[VALVE_BOIL_IN]==VALVE_CLOSE_ANGLE,"fill closure complete before refill");
        advance(7000);check(!gpio[INLET_1],"full settling delay after closure");
        for(unsigned t=0;t<5000&&!gpio[INLET_1];t+=20)advance(20);
        check(gpio[INLET_1],"second fill reaches actual target request");
    }else if(mode=="power-off"||mode=="power-off-fault"){
        send(boil(0,300));accept(0);
        // Model the power rail on a real shutdown call; no device access.
        PORTH|=0x80;digitalWrite(PWR_EN_ARM,HIGH);
        if(mode=="power-off-fault")valveCurrent[VALVE_HOP_1]=0;
        command("P999 1");
        quiet("shutdown request immediately switches dependent outputs off");
        check(powerOffPending&&powerOn&&(PORTH&0x80),"shutdown retains rail during queued valve movement");
        command("P126");quiet("start ignored during shutdown");
        for(unsigned i=0;i<600&&powerOffPending;++i){advance(20);quiet("shutdown prohibits outputs");}
        check(!powerOffPending&&!powerOn&&!(PORTH&0x80)&&!gpio[PWR_EN_SERVO]&&!gpio[PWR_EN_ARM],"shutdown completes power off");
        check(!Valve_Movement_Busy(),"no valve movement after shutdown");
        if(mode=="power-off")for(unsigned i=0;i<10;++i)check(valveState[i]==(i==VALVE_OUTLET?VALVE_CLOSE_ANGLE:VALVE_OPEN_ANGLE),"shutdown final commanded positions");
        else check(valveFaultLatch,"shutdown fault stays latched");
        sustain("powered down");
    }else if(mode=="queue-edge"){
        const unsigned v=VALVE_BOIL_IN;
        rbActualSetValve(v,1);Valve_Process();
        rbActualSetValve(v,0);
        advanceClock(800);Valve_Process();
        check(!valveMoving&&valveQueueCount,"old move completed, conflicting target queued");
        rbActualSetValve(v,1);advance(2000);
        check(valveState[v]==VALVE_OPEN_ANGLE&&!Valve_Movement_Busy(),"latest request supersedes queued close at completion boundary");
    }else if(mode=="queue"){
        for(unsigned j=0;j<20;++j) {
            for(unsigned k=0;k<10;++k)rbActualSetValve((k+j)%10,(j+k)%2);
            advance(100);
        }
        for(unsigned k=0;k<10;++k){rbActualSetValve(k,1);rbActualSetValve(k,0);rbActualSetValve(k,k%2);}
        advance(12000);
        check(!Valve_Movement_Busy()&&!valveFaultLatch,"queue completed");
        for(unsigned i=0;i<10;++i)check(valveState[i]==(i%2?VALVE_OPEN_ANGLE:VALVE_CLOSE_ANGLE),"all ten final positions");
    }else if(mode=="fault-idle"){
        valveCurrent[VALVE_BOIL_IN]=0;rbActualSetValve(VALVE_BOIL_IN,1);advance(1000);
        check(valveFaultLatch,"qualified low current");
        auto epoch=Valve_Epoch();auto count=events.size();
        advance(1000);
        check(epoch==Valve_Epoch(),"idle fault does not repeatedly cancel epoch");
        check(events.size()-count<20,"idle fault does not flood diagnostics");
    }else if(mode=="active-close"||mode=="active-stop"||mode=="buffered-stop"||mode=="reset-close"){
        auto r=boil(0,300);r[STEP_SECONDARY]=4;r[STEP_WATER_INLET]=1;
        send(r);accept(0);
        check(b.speed&&controller.boilTarget,"active recipe");
        if(mode=="buffered-stop"){send(boil(1,300));check(newStep,"buffered successor");}
        if(mode=="active-close")command("P115");
        else if(mode=="reset-close")command("P999");
        else command("P127");
        quiet("immediate active cancellation");
        sustain("active cancellation");
        if(mode=="reset-close")for(unsigned i=0;i<10;++i)check(valveState[i]==VALVE_CLOSE_ANGLE,"reset closed all valves");
        if(mode=="active-close")check(valveState[VALVE_BOIL_IN]==VALVE_CLOSE_ANGLE,"manual close final");
    }else if(mode=="valve-fault"||mode=="stop-with-fault"){
        valveCurrent[VALVE_BOIL_IN]=0;pending(0,false);
        for(unsigned i=0;i<300&&!valveFaultLatch;++i)advance(10);
        check(valveFaultLatch,"real driver low current fault latch");
        if(mode=="stop-with-fault")command("P999");
        sustain("valve fault");
        check(valveFaultLatch,"fault remains latched");
    }else{
        pending(offset);
        if(mode=="inlet-pending"){
            for(unsigned i=0;i<50&&valveRoutePending;++i){check(!gpio[INLET_1]&&!m.speed&&!b.speed&&!controller.boilTarget,"inert pending route");advance(20);}
        }else{
            if(mode=="pause")command("P201");
            else if(mode=="thermal"){controller.mashError=true;advance(10);check(thermalFaultLatch==2,"qualified E007 latched");}
            else if(mode=="next")command("P204");
            else if(mode=="pump-stop")command("P127");
            else if(mode=="manual-close")command("P115");
            else if(mode=="manual-start")command("P126");
            else return 2;
            quiet("immediate pending cancellation");
            sustain("pending cancellation");
            if(mode=="thermal"){
                check(thermalFaultLatch==2,"E007 stays latched");
                check(Serial.tx.find("E007,")!=std::string::npos,"E007 delivered");
            }
        }
    }
    std::cout<<"checks completed\n";
}
