from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot_validation/software_tests"))
from arena_test_support import check

check("final sensor decisions", r"""
void fresh(){rangeValid=true;lastRangeAt=fakeNow;clearanceMm=600;lineState[0]=lineState[1]=0;irBlocked[0]=irBlocked[1]=false;}
void sample(int left,int right,int n){analogValues[A1]=left;analogValues[A0]=right;for(int i=0;i<n;i++){fakeNow+=5;updateInputs();}}
int main(){
 pinValues[26]=pinValues[27]=HIGH;
 sample(3100,2800,12);assert(lineState[0]==0 && lineState[1]==0);
 sample(4000,4000,1);assert(lineState[0]==0 && lineState[1]==0);
 sample(4000,4000,8);assert(lineState[0]==1 && lineState[1]==1);
 sample(3400,3200,8);assert(lineState[0]==1 && lineState[1]==1);
 sample(3100,2800,8);assert(lineState[0]==0 && lineState[1]==0);
 pinValues[26]=LOW;updateInputs();fakeNow+=19;updateInputs();assert(!irBlocked[0]);
 fakeNow++;updateInputs();assert(irBlocked[0] && !irBlocked[1]);
 pinValues[26]=HIGH;updateInputs();fakeNow+=49;updateInputs();assert(irBlocked[0]);
 fakeNow++;updateInputs();assert(!irBlocked[0]);
 fresh();enter(DRIVE);clearanceMm=76;controlRobot();assert(state==DRIVE);
 clearanceMm=75;controlRobot();assert(state==BOUNDARY_STOP && !turnRight);
 fresh();enter(DRIVE);irBlocked[1]=true;controlRobot();assert(state==BOUNDARY_STOP && turnRight);
 fresh();enter(DRIVE);lineState[0]=1;irBlocked[1]=true;controlRobot();assert(boundaryTurn && turnRight);
 fresh();enter(DRIVE);lineState[1]=1;controlRobot();assert(boundaryTurn && !turnRight);
 fresh();enter(DRIVE);clearanceMm=350;controlRobot();assert(approachSlow);
 clearanceMm=400;controlRobot();assert(approachSlow);
 clearanceMm=401;controlRobot();assert(!approachSlow);
 fakeNow=1000;pingActive=true;echoComplete=true;echoWidthUs=730;lastPingUs=micros();updateRange();
 assert(rangeValid && clearanceMm==75);
 fresh();enter(DRIVE);lastRangeAt=fakeNow-301;controlRobot();assert(state==SENSOR_WAIT);
 for(int p:EN_PINS)assert(pwmValues[p]==0);
}
""")
