#define main existing_fixture_main
#include "full_brew_simulator.cpp"
#undef main
int main(int argc,char** argv){
    if(argc!=2)return 2;
    std::string mode=argv[1];
    if(mode=="quality"){
        RBPressureQuality q;
        q.observePump(true,0xfffffff0u);q.rawAccepted(0xfffffff0u);q.levelAccepted(0xfffffff0u,2);
        check(q.levelFresh(20)&&q.lastSettledEnough,"millis wrap and exact threshold");
        check(!q.rawFresh(2000),"expired raw sample");
        q.rawAccepted(2000);check(!q.levelFresh(2000)&&!q.lastSettledEnough,"stale prior cannot be reused");
        q.levelAccepted(2000,5);q.observePump(false,2001);
        check(!q.levelFresh(2001)&&q.lastSettledEnough,"moving sample is not settled");
        q.failed();check(!q.rawFresh(2001)&&!q.lastSettledEnough,"invalid raw clears permission");
        q.reset();check(!q.rawFresh(2001),"calibration reset");
        std::cout<<"PASS quality\n";return 0;
    }
    brewie=&controller;mashPump=&m;boilPump=&b;clockMs=10000;
    Brewie_Reset();powerOn=true;brewing=true;stepActive=true;currStep=0;
    brewieStep[0]=0;brewieStep[STEP_PRIMARY]=6;
    EnableNotifications(true);ClearNotifications();
    machineVoltage=240;boardTemp=250;acCurrent=7;toLiter=100;
    massRaw=1000;massSensor=1000;waterVolume=10;
    pressureQuality.observePump(true,millis());pressureQuality.rawAccepted(millis());
    pressureQuality.levelAccepted(millis(),waterVolume);
    controller.boilTarget=75;controller.boilHeater=true;
    uint8_t expected=0;std::string code;
    if(mode=="low-water"){waterVolume=0.5;massSensor=50;pressureQuality.levelAccepted(millis(),waterVolume);expected=RB_PROCESS_LOW_WATER;code="E011,";}
    else if(mode=="pressure-error"){pressureQuality.failed();expected=RB_PROCESS_PRESSURE;code="E118,";}
    else if(mode=="stale"){clockMs+=1001;expected=RB_PROCESS_PRESSURE;code="E118,";}
    else if(mode=="overcurrent"||mode=="full-queue"||mode=="notifications-disabled"||mode=="in-flight"||mode=="manual"){
        acCurrent=13;expected=RB_PROCESS_OVERCURRENT;code="E210,";
        if(mode=="full-queue")for(int i=0;i<4;i++)check(AddNotification("P998"),"fill all message slots");
        if(mode=="notifications-disabled")EnableNotifications(false);
        if(mode=="in-flight"){requestNextStep=true;brewieStepRequestFlag=true;stepChangeState=1;newStep=true;brewieStepBuffer[0]=1;}
        if(mode=="manual"){brewing=false;stepActive=false;currStep=-1;}
    } else if(mode=="dry-boil"){b.speed=100;b.dry=true;expected=RB_PROCESS_BOIL_DRY;code="E221,";}
    else if(mode=="dry-mash"){m.speed=100;m.dry=true;controller.mashHeater=true;expected=RB_PROCESS_MASH_DRY;code="E220,";}
    else if(mode=="settling"){pressureQuality.observePump(false,millis());pressureQuality.observePump(true,millis());}
    else if(mode=="settling-expired"){pressureQuality.observePump(false,millis());pressureQuality.observePump(true,millis());clockMs+=4001;pressureQuality.rawAccepted(millis());expected=RB_PROCESS_PRESSURE;code="E118,";}
    else if(mode=="threshold"){waterVolume=2;massSensor=200;pressureQuality.levelAccepted(millis(),waterVolume);}
    else if(mode!="normal")return 2;
    Safety_Check();
    if(expected){
        check((processFaultLatch&expected)&&brewiePause&&!controller.boilTarget&&!controller.boilHeater&&!controller.mashHeater&&!m.speed&&!b.speed&&!gpio[INLET_1]&&!gpio[INLET_2],"independent latched shutdown");
        check(!controller.boilLevelPermit&&!requestNextStep&&!brewieStepRequestFlag&&!newStep&&brewieStepBuffer[0]==-1,"pending request invalidated");
        if(mode=="pressure-error")check(massSensor==1000&&waterVolume==10,"last valid reading not overwritten by error code");
        if(mode=="full-queue"){Brewie_Status_Write();check(pendingProcessFaults&expected,"full queue preserves pending safety message");}
        Serial.writeLimit=1;Brewie_Status_Write();check(pendingProcessFaults&expected,"partial transmission retains fault");
        Serial.writeLimit=size_t(-1);Brewie_Status_Write();check(Serial.tx.find(code)!=std::string::npos,"original code delivered");check(!(pendingProcessFaults&expected),"delivered bit cleared");
        acCurrent=7;
        for(auto c:{"P202","P200","P204","P999","P200","P151 950","P124","P110"})command(c);
        check((processFaultLatch&expected)&&!controller.boilTarget&&!controller.boilHeater&&!m.speed&&!b.speed&&!brewing,"UI commands cannot restart");
    } else if(mode=="settling"){
        check(!processFaultLatch&&!controller.boilLevelPermit&&!controller.boilHeater,"hold while no fresh settled measurement");
        pressureQuality.levelAccepted(millis(),10);Check_Process_Safety();
        check(controller.boilLevelPermit&&!processFaultLatch,"new healthy measurement restores permission");
    } else check(!processFaultLatch&&!brewiePause&&controller.boilLevelPermit&&controller.boilHeater,"healthy condition unchanged");
    std::cout<<"PASS R1 "<<mode<<" latch="<<int(processFaultLatch)<<"\n";
}
