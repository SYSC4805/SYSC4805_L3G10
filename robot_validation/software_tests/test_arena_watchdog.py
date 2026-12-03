from arena_test_support import check

TEST = r'''
void healthy(){rangeValid=true;lastRangeAt=fakeNow;clearanceMm=600;lineState[0]=lineState[1]=0;irBlocked[0]=irBlocked[1]=false;}
void step(uint32_t ms){fakeNow+=ms;RTT->RTT_VR+=ms*1024/1000;healthy();updateTimedHeading();controlRobot();}
void off(){for(int p:EN_PINS)assert(pwmValues[p]==0);}
void reboot(uint32_t type,uint32_t ticks){
 RTT->RTT_VR+=ticks;fakeNow=0;runStarted=false;runStartTick=0;
 state=STOPPED;controlReason="OK";healthyTracking=false;clearTracking=false;
 turnMotorActive=false;Serial.input="";resetRegisters.RSTC_SR=type<<8;setup();
}
int main(){
 watchdogSetup();setup();assert(wdtConfigured==750 && state==STARTUP);off();
 step(3000);assert(state==READY && runStarted);
 uint32_t epoch=runStartTick;
 step(1);step(200);step(1);assert(state==DRIVE && motorCommand[0]==150);
 irBlocked[0]=true;controlRobot();assert(state==BOUNDARY_STOP && !turnRight);off();
 step(300);assert(state==BACKUP);step(1);assert(motorCommand[0]==125);
 step(399);assert(state==TURN_STOP);step(300);step(1);step(950);
 assert(state==TURN_CHECK);step(500);step(200);assert(state==READY);
 assert(runStartTick==epoch);
 RTT->RTT_VR=epoch+30*1024-1;assert(!prepareAutomaticWatchdogTest());
 RTT->RTT_VR++;assert(runElapsedMs()==30000 && runRemainingMs()==260000);
 bool injected=prepareAutomaticWatchdogTest();assert(injected==AUTO_WATCHDOG_TEST);
 if(injected){assert(state==FAULT && GPBR->SYS_GPBR[5]==1);off();}
 assert(!prepareAutomaticWatchdogTest());
 reboot(2,1024);assert(state==FAULT && runStartTick==epoch && runStarted);off();
 assert(runElapsedMs()==31000);
 step(4999);assert(state==FAULT);step(1);assert(state==STARTUP);step(3000);
 assert(state==READY && runStartTick==epoch && !prepareAutomaticWatchdogTest());
 reboot(2,1024);step(5000);step(3000);
 assert(state==READY && runStartTick==epoch && !prepareAutomaticWatchdogTest());
 controlReason="ENCODER_NO_PULSES";enter(FAULT);step(5000);assert(state==READY);
 assert(runStartTick==epoch);
 RTT->RTT_VR=epoch+RUN_TICKS-1;healthy();controlRobot();assert(state!=COMPLETE);
 RTT->RTT_VR++;controlRobot();assert(state==COMPLETE && runRemainingMs()==0);off();
 reboot(2,1024);assert(state==COMPLETE);step(10000);assert(state==COMPLETE);off();
 // A fresh powered run rearms the test, but manual STOP suppresses injection.
 reboot(0,0);step(3000);assert(GPBR->SYS_GPBR[5]==0);
 epoch=runStartTick;RTT->RTT_VR=epoch+30*1024;enter(STOPPED);
 assert(!prepareAutomaticWatchdogTest());enter(READY);
 assert(prepareAutomaticWatchdogTest()==AUTO_WATCHDOG_TEST);
 // Expiry during reboot or recovery never grants extra time.
 RTT->RTT_VR=epoch+RUN_TICKS-512;reboot(2,1024);assert(state==COMPLETE);off();
 reboot(0,0);step(3000);epoch=runStartTick;
 GPBR->SYS_GPBR[5]=1;GPBR->SYS_GPBR[6]=~uint32_t(1);
 RTT->RTT_VR=epoch+289*1024;reboot(2,0);step(1000);assert(state==COMPLETE);off();
 // Backup corruption fails stopped.
 GPBR->SYS_GPBR[6]^=1;reboot(2,0);
 assert(state==FAULT && strcmp(controlReason,"TIMER_STATE_LOST")==0);off();
 unsigned int before=feeds;loop();assert(feeds==before+1);
 puts("PASS: automatic startup, preserved navigation/PWM, 30s injection boundary, one-shot flag across repeated resets, unchanged 290s deadline, expiry during reboot/recovery, completion persistence, new-run rearm, manual-stop suppression, corrupt-state stop, independent watchdog feed.");
}
'''

for sketch in ["Autonomous_Arena_Final", "Watchdog_Arena_Test"]:
    check(sketch, TEST, sketch)
