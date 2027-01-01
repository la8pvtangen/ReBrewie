// Production parser/decoder/status functions come from firmware_extracted.inc.
// Every named case executes in a fresh process (fresh MCU static/RAM state).
#include <cfloat>
#include <limits>
static std::string serialFrame(const std::string& p,uint8_t id=91,int checkByte=-1){
    std::string f="$";f+=char(id);f+=char(p.size());f+=p;f+=char(checkByte<0?fixtureCheckByte(p):checkByte);f+='*';return f;
}
static void serialFeed(const std::string& bytes,bool paced=true){
    if(paced){for(unsigned char c:bytes){Serial.inject(c);Brewie_Read();}}
    else {for(unsigned char c:bytes)Serial.inject(c);while(Serial.available())Brewie_Read();}
}
static std::string serialSnapshot(){
    std::ostringstream s;
    for(auto v:brewieStepBuffer)s<<v<<',';
    for(auto v:brewieStep)s<<v<<',';
    for(auto v:valveState)s<<int(v)<<',';
    for(auto v:gpio)s<<v<<',';
    s<<m.speed<<','<<b.speed<<','<<controller.mashTarget<<','<<controller.boilTarget
     <<','<<controller.cooling<<','<<brewing<<','<<brewiePause<<','<<newStep
     <<','<<spargeOverride<<','<<brewieWaterFill<<','<<stepActive<<','<<int(currStep)
     <<','<<toLiter<<','<<toLiterNull<<','<<mashDelta<<','<<boilDelta;
    return s.str();
}
static void serialReject(const std::string& p){
    const auto state=serialSnapshot();const auto tx=Serial.tx.size();
    serialFeed(serialFrame(p));
    check(serialSnapshot()==state,"malformed packet cannot mutate recipe/actuators: "+p);
    check(Serial.tx.size()==tx,"malformed packet has no success ACK: "+p);
}
static void serialCase(const std::string& name){
    boot();Serial.rxCapacity=63;
    if(name=="syntax"){
        for(const auto& p:std::vector<std::string>{"P1:0","Q110","P999x","P000","P110 1","P150","P150 ",
             "P150 12x","P151 nan","P151 inf","P151 1e99","P205 2","P800 0 1 0 0 100",
             "P800 1 2 3 4","P800 1 2 3 4 100 6","P800 1 2 3 nan 100","P998 0 1"})serialReject(p);
        serialReject("P800 266 65536 0 0 100");
        serialReject("P800 266 -1 0 0 100");
        // Original frontend sends P80, not a four-character P800 token.
        for(const auto& p:std::vector<std::string>{"P80", "P81 266 2515 0 0 100", "P80 0 2515 0 0 100",
             "P80 266 -1 0 0 100", "P80 266 65536 0 0 100", "P80 266 2515 nan 0 100",
             "P80 266 2515 0 0", "P80 266 2515 0 0 100 1", "P80 266 2515 0 0 100 "}) serialReject(p);
        const std::string calibration="P80 266.5 2515.25 0.125 0.25 98.5";
        const auto before=serialSnapshot();const auto tx=Serial.tx.size();
        serialFeed(serialFrame(calibration,94,fixtureCheckByte(calibration)^1));
        check(serialSnapshot()==before && Serial.tx.size()==tx,"P80 invalid CRC has no effect or ACK");
        serialFeed(serialFrame(calibration,94));
        check(Serial.tx.substr(tx)==std::string("$\x01^*\r\n",6),"original P80 receives matching ACK");
        check(calibrationSent && toLiter==266.5f && toLiterNull==2515.25f && mashDelta==.125f && boilDelta==.25f && controller.GetBoilingPoint()==98.5f,"P80 retains calibration decode semantics");
        const auto next=Serial.tx.size();serialFeed(serialFrame("P800 266 2515 0 0 100",95));
        check(Serial.tx.substr(next)==std::string("$\x01_*\r\n",6),"existing P800 acceptance preserved");
    }else if(name=="recipe"){
        const auto valid=payload(boil(1,300));
        serialReject("P103 1");serialReject(valid+" 0 0 0");serialReject(valid+" ");
        auto corrupt=valid;corrupt.replace(5,1,"x");serialReject(corrupt);
        corrupt=valid;corrupt.replace(5,1,"32768");serialReject(corrupt);
        corrupt=valid;corrupt.replace(5,1,"1-2");serialReject(corrupt);
        corrupt=valid;corrupt.replace(5,1,"1  ");serialReject(corrupt);
        auto invalidPrimary=recipe(0,11,300);serialReject(payload(invalidPrimary));
        auto invalidSecondary=boil(1,300);invalidSecondary[STEP_SECONDARY]=9;
        serialReject(payload(invalidSecondary));
        serialFeed(serialFrame(valid));check(newStep && brewieStepBuffer[0]==1,"21-field recipe accepted");
        brewieStepBuffer[0]=-1;newStep=false;
        serialFeed(serialFrame(valid+" 0",92));check(newStep,"22-field legacy capacity accepted");
        // Independent direct-entry capacity check, even without UART validation.
        const auto before=serialSnapshot();brewieCommand[0][0]=23;Brewie_Step();
        check(serialSnapshot()==before,"independent recipe capacity guard");
    }else if(name=="negative"){
        auto r=boil(1,300);auto p=payload(r);auto at=p.find("300");check(at!=std::string::npos,"time fixture");
        p.insert(at,"-");serialFeed(serialFrame(p));
        check(newStep && brewieStepBuffer[STEP_TIME]==300,"legacy negative magnitude preserved");
        bool found=false;for(unsigned i=0;i<notificationCount;i++)found|=std::string(brewieMessage[i])=="P303";
        check(found,"negative recipe retains P303");
    }else if(name=="partial"){
        Serial.inject('$');check(!Brewie_Read(),"partial header does not gate process scheduler");
        const auto state=serialSnapshot();Serial.inject(1);Brewie_Read();advanceClock(101);Brewie_Read();
        check(serialSnapshot()==state,"partial header has no side effects");
        auto f=serialFrame("P125");serialFeed(f.substr(0,5));advanceClock(101);Brewie_Read();
        const auto start=Serial.tx.size();serialFeed(serialFrame("P125",93));
        check(Serial.tx.find(std::string("$\x01",2)+char(93)+"*\r\n",start)!=std::string::npos,"timeout recovery ACK");
    }else if(name=="framing"){
        for(unsigned n: {0u,1u,2u,3u,117u,120u,255u}){
            const auto before=serialSnapshot();std::string f="$";f+=char(92);f+=char(n);serialFeed(f);
            advanceClock(101);Brewie_Read();check(serialSnapshot()==before,"invalid length inert");
        }
        const auto tx=Serial.tx.size();auto missing=serialFrame("P110");missing.back()='?';serialFeed(missing);
        check(Serial.tx.size()==tx,"missing terminator not ACKed");
        serialReject("P150 65$0");serialReject("P150 65*0");
        serialFeed("noise\r\n");serialFeed(serialFrame("P125",'$'));
        check(Serial.tx.find(std::string("$\x01$*\r\n",6),tx)!=std::string::npos,"binary marker-valued ID allowed");
        const auto start=Serial.tx.size();serialFeed(serialFrame("P125",254)+serialFrame("P127",0),false);
        check(Serial.tx.size()==start+12,"consecutive packets and ID wrap ACKed");
    }else if(name=="budget"){
        for(int i=0;i<63;i++)Serial.inject('z');const auto n=Serial.reads;Brewie_Read();
        check(Serial.reads-n==32 && Serial.rx.size()==31,"fixed receive byte budget");serialFeed("");
        Serial.rx.clear();
        for(int i=0;i<200;i++)Serial.inject('z');
        check(Serial.rx.size()==63 && Serial.dropped==137,"AVR 64-slot ring has 63 usable bytes");
        while(Serial.available())Brewie_Read();serialFeed(serialFrame("P125"));
    }else if(name=="status"){
        currStep=127;totalTime=stepTime=65535;leftTime=32767;massSensor=65535;
        waterVolume=mashTemp=boilTemp=mashPumpA=boilPumpA=massTempInC=FLT_MAX;
        boardTemp=acCurrent=acMeasure=std::numeric_limits<float>::infinity();
        mashDelta=boilDelta=0;ClearNotifications();for(int i=0;i<4;i++)AddNotification("P303");
        std::memset(echoMessage,'P',119);echoMessage[119]=0;echoCount=119;newCommand=true;
        const auto from=Serial.tx.size();Brewie_Status_Write();const auto wire=Serial.tx.substr(from);
        check(wire.size()<255 && wire.size()>100 && wire.substr(wire.size()-2)=="\r\n","bounded complete status");
        check(std::count(wire.begin(),wire.end(),'\t')==26,"all 27 telemetry columns retained");
        check(wire.find("P303,P303,P303,P303,V7")!=std::string::npos,"notifications retained under echo pressure");
        check(wire.find(std::string(119,'P'))==std::string::npos,"optional whole echo omitted when necessary");
        std::cout<<"OBSERVATION worst telemetry bytes="<<wire.size()
                 <<" capacity=255 optional_echo=omitted\n";
    }else if(name=="legacy-status"){
        currStep=-1;totalTime=0;ClearNotifications();requestNextStep=false;
        massSensor=123;waterVolume=12.3456f;mashTemp=65.25f;boilTemp=99.75f;
        mashDelta=.125f;boilDelta=.25f;mashPumpA=480;boilPumpA=460;
        acMeasure=1.25f;massTempInC=18;acCurrent=5;boardTemp=250;
        std::strcpy(echoMessage,"P125");echoCount=4;newCommand=true;
        const auto from=Serial.tx.size();Brewie_Status_Write();
        const std::string expected="-1\t0\t\t\tV7\t123\t12.345\t65.125\t99.500\t652.50\t997.50\t0.0000\t0.0000\t0\t480.00\t0\t460.00\t0\t0\t250\tP125\t1.2500\t0.0000\t100.00\t18.000\t0.0000\t50\r\n";
        check(Serial.tx.substr(from)==expected,"legacy normal telemetry byte-for-byte golden record");
    }else if(name=="short-write"){
        ClearNotifications();AddNotification("E007");pendingThermalFaults=2;pendingValveFaults=1;
        requestNextStep=false;std::strcpy(echoMessage,"P125");echoCount=4;newCommand=true;
        Serial.writeLimit=7;Brewie_Status_Write();
        check(notificationCount==1 && pendingThermalFaults==2 && pendingValveFaults==1 && newCommand,"short write retains fault/echo state");
        Serial.writeLimit=size_t(-1);const auto from=Serial.tx.size();Brewie_Status_Write();
        check(Serial.tx.find("E007",from)!=std::string::npos && !pendingThermalFaults && !pendingValveFaults && !notificationCount && !newCommand,"complete retry carries faults before clearing");
    }else if(name=="notification"){
        ClearNotifications();check(!AddNotification("%n") && !AddNotification("E007junk") && !AddNotification("E0"),"invalid notification rejected");
        check(AddNotification("E007"),"legacy error accepted");
    }else if(name=="float"){
        for(float v: {0.f,12.345678f,-123.456f,FLT_MAX,-FLT_MAX,std::numeric_limits<float>::infinity(),std::numeric_limits<float>::quiet_NaN()}){
            char b[8];const auto n=floatToStringAppend(&v,b);check(n==7 && b[6]=='\t' && b[7]==0,"float writes only 8-byte destination");
            if(std::isfinite(v) && std::fabs(v)<10000){char reference[56]={};dtostrf(v,6,6,reference);check(!std::memcmp(b,reference,6),"legacy six-column float prefix");}
        }
    }else if(name=="wrap-retry"){
        // Existing tests prove lost/delayed ACK handling and intentional new IDs.
        retryIdentity();
        clockMs=0xFFFFFFF0u;serialFeed("$\x01");clockMs=95;Brewie_Read();
        const auto from=Serial.tx.size();serialFeed(serialFrame("P125",0));check(Serial.tx.size()==from+6,"receive timeout across millis wrap");
    }else if(name=="check-byte"){
        // Standard check and several observed exact frontend vectors. No recipe
        // details from the private historical logs are stored in the repository.
        for(const auto& v:std::vector<std::pair<std::string,unsigned>>{
            {"123456789",0xa1},{"P999",0x35},{"P202",0x66},{"P998 0",0x06},{"P998 1",0x58},
            {"P200",0xda},{"P201",0x84},{"P204",0xbb},{"P125",0x90},{"P127",0x2c}}){
            check(RBCommandCheckByte(v.first.data(),v.first.size())==v.second,"production known vector "+v.first);
            check(fixtureCheckByte(v.first)==v.second,"independent oracle known vector "+v.first);
        }
        // Verify all single-byte table indices against the independent oracle.
        for(unsigned n=0;n<256;++n){std::string value(1,char(n));check(RBCommandCheckByte(value.data(),1)==fixtureCheckByte(value),"all byte indices agree");}
        advance(10000);send(boil(0,300));accept(0);
        const auto before=serialSnapshot();const auto from=Serial.tx.size();
        // One valid byte and 255 invalid values; none may ACK or modify state.
        unsigned rejected=0;
        for(unsigned c=0;c<256;++c)if(c!=fixtureCheckByte("P127")){
            serialFeed(serialFrame("P127",44,c));++rejected;
            check(serialSnapshot()==before&&Serial.tx.size()==from,"bad stop checksum inert");
        }
        auto bad=serialFrame("P127",45);bad[6]='6';
        serialFeed(bad);check(serialSnapshot()==before&&Serial.tx.size()==from,"payload mutation cannot start pump");
        serialFeed(serialFrame("P127",44));
        check(Serial.tx.size()==from+6&&!m.speed&&!b.speed&&!controller.boilTarget,"valid retry ACKed and stop executed");
        // Binary check bytes that equal '$', '*' or zero are not frame delimiters.
        for(unsigned marker:{0u,36u,42u}){
            std::string payload;for(unsigned n=0;n<10000;++n){auto trial="P150 "+std::to_string(n);if(fixtureCheckByte(trial)==marker){payload=trial;break;}}
            check(!payload.empty(),"found valid marker vector");
            const auto tx=Serial.tx.size();serialFeed(serialFrame(payload,46));
            check(Serial.tx.size()==tx+6,"marker checksum accepted at fixed frame offset");
        }
        std::cout<<"PASS CRC-8/MAXIM known vectors, all 256 table indices, "<<rejected<<" corrupt checks, mutation, valid retry and binary markers\n";
    }else if(name=="finite-valve"){
        valveAckDelay();check(!Serial.dropped,"single short command fits finite ring");
    }else if(name=="finite-valve-overflow"){
        auto r=recipe(0,6,30);route(r,0,0,1,1,1,1);
        queuedDuringValve=serialFrame("P125",120);queueCopies=3;
        send(r);accept(0,15000,false);advance(500);
        check(Serial.dropped==0,"cooperative valve movement retains all finite-ring bytes");
        std::cout<<"OBSERVATION finite UART dropped_bytes="<<Serial.dropped<<" queued_copies="<<copiesInjected<<"\n";
        advanceClock(101);Brewie_Read();const auto from=Serial.tx.size();serialFeed(serialFrame("P125",121));
        check(Serial.tx.size()==from+6,"recovery after finite-buffer loss");
    }else if(name=="fuzz"){
        unsigned seed=16;
        for(int i=0;i<1000;i++){
            seed=seed*1664525u+1013904223u;
            serialReject("P150 "+std::to_string(seed)+"x");
        }
    }else check(false,"unknown serial case");
    std::cout<<"PASS serial case="<<name<<" rx_dropped="<<Serial.dropped<<"\n";
}
