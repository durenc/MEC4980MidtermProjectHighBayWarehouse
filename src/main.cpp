#include <Arduino.h>
#include <P1AM.h>
#include "MotorEncoder.h"

enum MachineStates{
  GrabBox,
  LoadBox,
  MoveBoxToArm,
  Waiting,
  MoveBoxBack,
  LoadPuck,
  PlacePuck
};
MachineStates curState=GrabBox;

const int modInput = 1;
const int modOutput = 2;
int modAnalog = 3;

// bay positions
//int PosL=555;
//int PosM=382;
//int PosR=210;
//int PosTopD=40;
//int PosMidD=125;
//int PosUnd=200;


int PosL=950;
int PosM=650;
int PosR=360;
//Array of bay positions

int PosTopD=60;
int PosMidD=125*2;
int PosUnd=420;

int PosTopP=1;
int PosMidP=85*2;
int PosUnP=380;

int BayPositionHori[]= {PosL,PosM,PosR,PosL,PosM,PosR,PosL,PosM,PosR};
int BayPositionVertDrop[]= {PosTopD,PosTopD,PosTopD,PosMidD,PosMidD,PosMidD,PosUnd,PosUnd,PosUnd};
int BayPositionVertPickup[]={PosTopP,PosTopP,PosTopP,PosMidP,PosMidP,PosMidP,PosUnP,PosUnP,PosUnP};
int CurrentBay=0 %9;

//inputs
int ConveyorLightBarrierFront=3;
int ConveyorLightBarrierBack=2;
int ConveyorForward=1;
int ConveyorBackwards=2;
//pushbotton probeArm
int ProbeArmPositionFront=9;
int ProbeArmPositionBack=10;


//Vertial Motor Positions
int DownPos=360;
int PickUpPos=320;

MotorEncoder ProbeArmMotor(modInput,modOutput,7,8,0,ProbeArmPositionBack,ProbeArmPositionFront);
MotorEncoder VertMotor(modInput,modOutput,5,6,7,4,0);
MotorEncoder HoriMotor(modInput,modOutput,3,4,5,1,0);



void setup() {
  delay(2000);
  Serial.begin(9600);
  delay(2000);
  //start up P1am modules!
  while(!P1.init()) {
    delay(10);
  }
  Serial.println("P1AM Initialised");
  ProbeArmMotor.Home();
  VertMotor.Home();
  HoriMotor.Home();
  Serial.println("motorsHomed");
}

bool RobotArmReady(){

  return P1.readDiscrete(1,11);

}

bool ConveyorTriggeredFront(){
  return !P1.readDiscrete(1,ConveyorLightBarrierFront);
}

bool ConveyorTriggeredBack(){
  return !P1.readDiscrete(1,ConveyorLightBarrierBack);
}

void ToggleConveyor(int s,int a){
  P1.writeDiscrete(s, modOutput, a);
}




void loop() {
  RobotArmReady();
  switch (curState){
  case GrabBox:
  {
    bool doneMoving = VertMotor.MoveTo(BayPositionVertDrop[CurrentBay]);
    while (!doneMoving) {
      doneMoving= VertMotor.MoveTo(BayPositionVertDrop[CurrentBay]);
    } 
    doneMoving = HoriMotor.MoveTo(BayPositionHori[CurrentBay]);
    while (!doneMoving) {
      doneMoving= HoriMotor.MoveTo(BayPositionHori[CurrentBay]);
    } 
    Serial.println("motors to position 1");
    ProbeArmMotor.Position2();

    doneMoving= VertMotor.MoveTo(BayPositionVertPickup[CurrentBay]);
    while (!doneMoving) {
      doneMoving= VertMotor.MoveTo(BayPositionVertPickup[CurrentBay]);
    } 
    ProbeArmMotor.Home();
    HoriMotor.Home();
    curState=LoadBox;

    break;
  }
  case LoadBox:
  {
    bool doneMovingVert = VertMotor.MoveTo(PickUpPos);
    while (!doneMovingVert) {
      doneMovingVert = VertMotor.MoveTo(PickUpPos);
    } 
    ProbeArmMotor.Position2();
    doneMovingVert = VertMotor.MoveTo(DownPos);
    while (!doneMovingVert) {
      doneMovingVert = VertMotor.MoveTo(DownPos);
    }     
    curState=MoveBoxToArm;

    break;
  }

  case MoveBoxToArm:
  {
    P1.writeDiscrete(true,modOutput,1);
    ToggleConveyor(true,ConveyorForward);
    while (!ConveyorTriggeredFront()){}
    ToggleConveyor(false,ConveyorForward);
    //singnal to robot arm box is ready
    P1.writeDiscrete(true, modOutput, 13);
    curState=Waiting;

    break;
  }
  case Waiting:
  {
    
    while (!RobotArmReady()){}
    delay(200);
    P1.writeDiscrete(false,modOutput,13);
    curState=MoveBoxBack;
    // Add your code for Waiting here
    break;
  }
  case MoveBoxBack:
  {
    ToggleConveyor(true,ConveyorBackwards);
    while (!ConveyorTriggeredBack()){}
    ToggleConveyor(false,ConveyorBackwards);  
    // Add your code for MoveBoxBack here
    ToggleConveyor(false,ConveyorBackwards);

    curState=LoadPuck;

    break;  
  }
  case LoadPuck:
  {
    bool doneMovingVert = VertMotor.MoveTo(PickUpPos);
    while (!doneMovingVert) {
      doneMovingVert = VertMotor.MoveTo(PickUpPos);
    } 
    ProbeArmMotor.Home();
    VertMotor.Home();

    curState=PlacePuck;
    break;
  }
  case PlacePuck:
  {
    bool doneMoving = VertMotor.MoveTo(BayPositionVertPickup[CurrentBay]);
    while (!doneMoving) {
      doneMoving= VertMotor.MoveTo(BayPositionVertPickup[CurrentBay]);
    } 
    doneMoving = HoriMotor.MoveTo(BayPositionHori[CurrentBay]);
    while (!doneMoving) {
      doneMoving= HoriMotor.MoveTo(BayPositionHori[CurrentBay]);
    }    
    Serial.println("motors to position 1");
    ProbeArmMotor.Position2();

    doneMoving= VertMotor.MoveTo(BayPositionVertDrop[CurrentBay]);
    while (!doneMoving) {
      doneMoving= VertMotor.MoveTo(BayPositionVertDrop[CurrentBay]);
    } 
    ProbeArmMotor.Home();
    HoriMotor.Home();
    VertMotor.Home();
    CurrentBay=CurrentBay+1;
    if (CurrentBay>8) {
      CurrentBay=0;
    }
    Serial.println(CurrentBay);
    curState=GrabBox;


    break;
  }
  default:
  {
    break;
  }
  }
  delay(10);
}

