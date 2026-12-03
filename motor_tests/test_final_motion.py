from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_validation/software_tests"))
from arena_test_support import check

check("final motor and heading decisions", r"""
int main(){
 driveSides(true,true,150);
 for(int i=0;i<4;i++){assert(pinValues[DIR_PINS[i]]==FORWARD_LEVEL[i]);assert(pwmValues[EN_PINS[i]]==150);}
 driveSides(false,false,125);
 for(int i=0;i<4;i++)assert(pinValues[DIR_PINS[i]]!=FORWARD_LEVEL[i]);
 resetHeading();driveSides(false,true,200);fakeNow=950;updateTimedHeading();assert(fabs(turnDegrees()-90)<0.01);
 motorsOff();fakeNow+=500;updateTimedHeading();assert(fabs(turnDegrees()-90)<0.01);
 for(int p:EN_PINS)assert(pwmValues[p]==0);
 resetHeading();driveSides(true,false,200);fakeNow+=950;updateTimedHeading();assert(fabs(turnDegrees()-90)<0.01);
 motorsOff();assert(adjustedPwm(150,25,0)==158);assert(adjustedPwm(150,25,100)==138);
 assert(adjustedPwm(169,25,0)==170);assert(adjustedPwm(41,25,100)==40);assert(adjustedPwm(150,25,24)==150);
 encoderCount[0]=encoderCount[1]=10;encoderPrevious[0]=encoderPrevious[1]=0;
 encoderSampleAt=fakeNow;fakeNow+=1000;updateEncoders();assert(fabs(wheelSpeed[0]-20.42035)<0.01);
 approachSlow=true;enter(DRIVE);fakeNow+=1000;encoderCount[0]++;encoderCount[1]++;driveWithSpeedFeedback();
 assert(motorCommand[0]<=125 && motorCommand[2]<=125);
 approachSlow=false;enter(DRIVE);fakeNow+=1000;driveWithSpeedFeedback();assert(state==DRIVE);
 fakeNow+=1000;driveWithSpeedFeedback();assert(state==FAULT && strcmp(controlReason,"ENCODER_NO_PULSES")==0);
 for(int p:EN_PINS)assert(pwmValues[p]==0);
}
""")
