// ESP32 SMART CAR - FINAL VERSION (PART 1 of 3)
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ESP32Servo.h>
#include <NewPing.h>
#include <ArduinoOTA.h>

// Motor pins
const int IN1=25, IN2=26, IN3=27, IN4=14, ENA=16, ENB=17;

// Light & indicator pins
const int headL=32, leftInd=21, rightInd=23;

// Sensor pins
const int trig=18, echo=19, servoPin=13;

const int modeButton=33;

#define DISTANCE_TO_CHECK 35
#define SAFETY_DISTANCE 20
#define SLOW_ZONE 70
const int AVOID_CRUISE=255;      // avoid mode e max speed
const int TURN_MIN_PWM=230;      // turn e minimum bol
const int statusLed=2;           // board LED (WiFi status)
NewPing mySensor(trig, echo, 400);
WebServer server(80);
WebSocketsServer ws(81);
Servo myServo;

const char* networks[][2] = {
  {"YOUR_WIFI_NAME", "YOUR_WIFI_PASSWORD"},
  {"BACKUP_WIFI_NAME", "BACKUP_WIFI_PASSWORD"}
};

int activeNetwork = -1;
unsigned long lastWiFiCheck = 0;
// Non-blocking WiFi state
bool wfConnecting=false;
unsigned long wfStart=0;
int wfTry=0, wfFails=0;

int motorSpeed=255, currentMode=0, servoAngle=83, flashCount=0;
bool manualLight=false, isPassing=false, indL_toggle=false, indR_toggle=false, forward_toggle=false;
bool isReversing=false, headLightOn=false, manualTurnActive=false, manualArrowPressed=false;
bool manualIndicatorLocked=false, stopButtonPressed=false;
bool safetyStop=false;
unsigned long lastMsg=0;   // heartbeat
bool fHeld=false;          // Forward button dhora ache kina
int safeHits=0;            // porpor koyta "kache" reading
unsigned long lastIndM=0, lastDistM=0, manualIndicatorStartTime=0;
unsigned long lastObjectSeen=0, directionStartTime=0;
unsigned long stopButtonLastTap=0, lastPassM=0;
long globalDist=400, distLeft=400, distCenter=400, distRight=400, lastObjectDist=400;
int manualTurnDirection=0, cruiseSpeed=210, turnSpeed=210;
int pathIndex=0, returnIndex=0, turn180Time=850, avoidTurnDirection=0, dLeft=0, dRight=0;
unsigned long avoidTurnMs=350;      // avoid turn er somoy (normal 45 degree / dead-end 180 degree)
char currentDirection='S';
int stopTapCount=0;
bool isRecording=false, isReturning=false;
bool headLightBeforeFlash=false;

// ---- Radar sweep (avoid mode) ----
int dC=400, dLd=400, dRd=400;       // center, left-diag, right-diag
unsigned long sweepT=0;
const int SIDE_MIN=30;              // side e ei distance er kache wall hole bake
const int SW_N=7;
const int swAng[SW_N]={38,53,68,83,98,113,128};   // 38 = right, 128 = left
int swDist[SW_N]={400,400,400,400,400,400,400};
int swIdx=3, swDir=1;

void resetSweep(){
  for(int i=0;i<SW_N;i++)swDist[i]=400;
  dC=400;dLd=400;dRd=400;
  swIdx=3;swDir=1;
}

struct PathCommand{char dir;int spd;unsigned long duration;};
PathCommand pathMemory[300];

enum ReturnState{IDLE,TURNING_AROUND,GOING_BACK,TURNING_ORIGINAL};
ReturnState returnState=IDLE;
enum ReturnSubState{RETURN_MOVING,RETURN_PAUSING};
ReturnSubState returnSubState=RETURN_MOVING;
unsigned long returnPauseStart=0, returnStateStartTime=0;

enum AvoidState{
  AVOID_FORWARD,
  AVOID_OBSTACLE_DETECTED,
  AVOID_REVERSE,
  AVOID_AFTER_REVERSE,
  AVOID_LOOK_LEFT,
  AVOID_LOOK_RIGHT,
  AVOID_BACK_CENTER,
  AVOID_DECIDE_TURN,
  AVOID_INDICATOR_WAIT,
  AVOID_TURNING,
  AVOID_TURN_DONE,
  AVOID_NUDGE_L,
  AVOID_NUDGE_R
};
AvoidState avoidState=AVOID_FORWARD;
unsigned long avoidStateStartTime=0;

int getDistanceNewPing(){
  int distance=mySensor.ping_cm();
  if(distance==0)return 400;
  return distance;
}

long getStableDistance(){
  static unsigned long lastReadTime=0;
  static long lastReading=400;
  if(millis()-lastReadTime<30)return lastReading;
  lastReadTime=millis();
  long current=getDistanceNewPing();
  if(abs(current-lastReading)>100)current=(lastReading+current)/2;
  lastReading=current;
  return current;
}

// ---- Soft start / soft stop ----
int pS[4]={0,0,0,0};
int curPWM=0, tgtPWM=0;
bool stopping=false;
unsigned long lastRamp=0;
const int START_PWM=140;
const int RAMP_UP=5;
const int RAMP_DOWN=15;

int getActiveSpeed(){return motorSpeed;}

void hardBrake(){
  digitalWrite(IN1,HIGH);digitalWrite(IN2,HIGH);
  digitalWrite(IN3,HIGH);digitalWrite(IN4,HIGH);
  analogWrite(ENA,255);analogWrite(ENB,255);
  delay(50);
  digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW);digitalWrite(IN4,LOW);
  analogWrite(ENA,0);analogWrite(ENB,0);
  curPWM=0;tgtPWM=0;stopping=false;
  for(int i=0;i<4;i++)pS[i]=0;
}

void setMotors(int s1,int s2,int s3,int s4,int spd){
  isReversing=(s1==0&&s2==1&&s3==0&&s4==1);
  if(spd<=0){
    tgtPWM=0;
    stopping=true;
    return;
  }
  bool isTurn=(s1==0&&s2==1&&s3==1&&s4==0)||(s1==1&&s2==0&&s3==0&&s4==1);
  if(isTurn&&spd<TURN_MIN_PWM)spd=TURN_MIN_PWM;
  stopping=false;
  bool change=(s1!=pS[0]||s2!=pS[1]||s3!=pS[2]||s4!=pS[3]);
  pS[0]=s1;pS[1]=s2;pS[2]=s3;pS[3]=s4;
  digitalWrite(IN1,s1);digitalWrite(IN2,s2);digitalWrite(IN3,s3);digitalWrite(IN4,s4);
  if(isTurn)curPWM=spd;                              // turn e soft start nai
  else if(change||curPWM==0)curPWM=min(spd,START_PWM);
  tgtPWM=spd;
  analogWrite(ENA,curPWM);analogWrite(ENB,curPWM);
}

void updateMotorRamp(){
  if(millis()-lastRamp<10)return;
  lastRamp=millis();
  if(curPWM<tgtPWM)curPWM=min(curPWM+RAMP_UP,tgtPWM);
  else if(curPWM>tgtPWM)curPWM=max(curPWM-RAMP_DOWN,tgtPWM);
  else if(!(stopping&&curPWM==0))return;
  analogWrite(ENA,curPWM);analogWrite(ENB,curPWM);
  if(stopping&&curPWM==0){
    digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);
    digitalWrite(IN3,LOW);digitalWrite(IN4,LOW);
    for(int i=0;i<4;i++)pS[i]=0;
    stopping=false;
  }
}

void setServoAngle(int angle){
  if(angle<23||angle>150)return;
  if(servoAngle!=angle){
    myServo.write(angle);
    servoAngle=angle;
  }
}

// Mode change (mode button + web dui jaygatei eta use hoy)
void changeMode(int newMode){
  currentMode=newMode;
  motorSpeed=255;
  hardBrake();
  forward_toggle=false;
  indL_toggle=false;
  indR_toggle=false;
  isReversing=false;
  digitalWrite(leftInd,LOW);
  digitalWrite(rightInd,LOW);
  setServoAngle(83);
  avoidState=AVOID_FORWARD;
  manualTurnActive=false;
  manualArrowPressed=false;
  manualIndicatorLocked=false;
  currentDirection='S';
  stopButtonPressed=false;
  safetyStop=false;
  fHeld=false;
  resetSweep();
  if(isReturning||isRecording){
    isReturning=false;
    isRecording=false;
    returnState=IDLE;
    pathIndex=0;
    returnIndex=0;
  }
}

// Servo chalte chalte 38..128 degree e sweep kore, 7 ta angle er distance rakhe
void sweepRead(){
  if(millis()-sweepT<45)return;      // 1 ping + servo settle
  sweepT=millis();

  int d=mySensor.ping_cm();
  if(d==0)d=400;
  swDist[swIdx]=d;                   // ei reading ei angle er

  swIdx+=swDir;                      // porer angle e jao (ping-pong)
  if(swIdx>=SW_N){swIdx=SW_N-2;swDir=-1;}
  else if(swIdx<0){swIdx=1;swDir=1;}
  setServoAngle(swAng[swIdx]);

  // 3 ta center bin er min = shamne, 2 ta kore side e
  dC =min(swDist[2],min(swDist[3],swDist[4]));
  dLd=min(swDist[5],swDist[6]);
  dRd=min(swDist[0],swDist[1]);
}

void runSmartObstacleAvoidance(){
  int spd=getActiveSpeed();
  unsigned long elapsed=millis()-avoidStateStartTime;

  switch(avoidState){
    case AVOID_FORWARD:{
      sweepRead();
      globalDist=dC;
      distCenter=dC;
      if(dC<45){                                   // sweep er jonno brake distance ektu beshi
        avoidState=AVOID_OBSTACLE_DETECTED;
        avoidStateStartTime=millis();
      }else if(dLd<SIDE_MIN){                      // left kache, right e bako
        avoidState=AVOID_NUDGE_R;
        avoidStateStartTime=millis();
      }else if(dRd<SIDE_MIN){
        avoidState=AVOID_NUDGE_L;
        avoidStateStartTime=millis();
      }else if(dC<SLOW_ZONE||dLd<50||dRd<50){
        setMotors(1,0,1,0,min(spd,160));
        currentDirection='F';
      }else{
        setMotors(1,0,1,0,min(spd,AVOID_CRUISE));
        currentDirection='F';
      }
      break;
    }

    case AVOID_NUDGE_R:
      setMotors(1,0,0,1,spd);
      currentDirection='R';
      if(elapsed>180){
        resetSweep();
        avoidState=AVOID_FORWARD;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_NUDGE_L:
      setMotors(0,1,1,0,spd);
      currentDirection='L';
      if(elapsed>180){
        resetSweep();
        avoidState=AVOID_FORWARD;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_OBSTACLE_DETECTED:
      hardBrake();
      currentDirection='S';
      if(elapsed>100){
        avoidState=AVOID_REVERSE;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_REVERSE:
      setMotors(0,1,0,1,spd);
      currentDirection='B';
      if(elapsed>450){
        avoidState=AVOID_AFTER_REVERSE;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_AFTER_REVERSE:
      setMotors(0,0,0,0,0);
      currentDirection='S';
      if(elapsed>200){
        avoidState=AVOID_LOOK_LEFT;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_LOOK_LEFT:
      setServoAngle(150);
      if(elapsed>500){
        dLeft=getDistanceNewPing();
        distLeft=dLeft;
        avoidState=AVOID_LOOK_RIGHT;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_LOOK_RIGHT:
      setServoAngle(23);
      if(elapsed>500){
        dRight=getDistanceNewPing();
        distRight=dRight;
        avoidState=AVOID_BACK_CENTER;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_BACK_CENTER:
      setServoAngle(83);
      if(elapsed>500){
        avoidState=AVOID_DECIDE_TURN;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_DECIDE_TURN:
      if(dLeft<30 && dRight<30){          // dead-end: duto-i bondho, 180 degree ghuro
        avoidTurnDirection=1;
        avoidTurnMs=turn180Time;
        indL_toggle=true;
        indR_toggle=true;
      }else if(dLeft>dRight){
        avoidTurnDirection=1;
        avoidTurnMs=350;
        indL_toggle=true;
        indR_toggle=false;
      }else{
        avoidTurnDirection=2;
        avoidTurnMs=350;
        indR_toggle=true;
        indL_toggle=false;
      }
      setMotors(0,0,0,0,0);
      currentDirection='S';
      avoidState=AVOID_INDICATOR_WAIT;
      avoidStateStartTime=millis();
      break;

    case AVOID_INDICATOR_WAIT:
      setMotors(0,0,0,0,0);
      currentDirection='S';
      if(elapsed>1000){
        avoidState=AVOID_TURNING;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_TURNING:
      if(avoidTurnDirection==1){
        setMotors(0,1,1,0,spd);
        currentDirection='L';
      }else{
        setMotors(1,0,0,1,spd);
        currentDirection='R';
      }
      if(elapsed>avoidTurnMs){
        setMotors(0,0,0,0,0);
        currentDirection='S';
        avoidState=AVOID_TURN_DONE;
        avoidStateStartTime=millis();
      }
      break;

    case AVOID_TURN_DONE:
      setMotors(0,0,0,0,0);
      currentDirection='S';
      if(elapsed>500){
        indL_toggle=false;
        indR_toggle=false;
        digitalWrite(leftInd,LOW);
        digitalWrite(rightInd,LOW);
        resetSweep();
        avoidState=AVOID_FORWARD;
        avoidStateStartTime=millis();
      }
      break;

    default:
      break;
  }
}

void runObjectFollower(){
  int spd=getActiveSpeed();
  int currentDist=getStableDistance();
  globalDist=currentDist;

  if(currentDist>0 && currentDist<400){
    lastObjectDist=currentDist;
    lastObjectSeen=millis();

    if(currentDist<=10){
      setMotors(0,1,0,1,spd*0.8);   // 0-10cm: Reverse
      currentDirection='B';
    }else if(currentDist<=40){
      setMotors(0,0,0,0,0);         // 11-40cm: Stop
      currentDirection='S';
    }else if(currentDist<=60){
      setMotors(1,0,1,0,spd*0.8);   // 41-60cm: Follow
      currentDirection='F';
    }else{
      setMotors(0,0,0,0,0);         // >60cm: Stop
      currentDirection='S';
    }
  }else{
    setMotors(0,0,0,0,0);
    currentDirection='S';
  }
}

void updateHeadlight(){
  digitalWrite(headL,headLightOn?HIGH:LOW);
}

void handleBlinkIndicators(){
  // Front safety stop - blink both indicators
  if(safetyStop){
    static unsigned long lastSafetyBlink=0;
    static bool safetyBlinkState=false;
    if(millis()-lastSafetyBlink>300){
      lastSafetyBlink=millis();
      safetyBlinkState=!safetyBlinkState;
      digitalWrite(leftInd,safetyBlinkState?HIGH:LOW);
      digitalWrite(rightInd,safetyBlinkState?HIGH:LOW);
    }
    return;
  }

  // Stop button pressed - solid indicators
  if(stopButtonPressed){
    digitalWrite(leftInd,HIGH);
    digitalWrite(rightInd,HIGH);
    return;
  }

  // Auto turn indicators in manual mode
  if(currentMode==0 && manualTurnActive && !manualArrowPressed && !manualIndicatorLocked){
    if(millis()-manualIndicatorStartTime>2000){
      indL_toggle=false;
      indR_toggle=false;
      manualTurnActive=false;
      digitalWrite(leftInd,LOW);
      digitalWrite(rightInd,LOW);
    }
  }

  if(!indL_toggle&&!indR_toggle){
    digitalWrite(leftInd,LOW);
    digitalWrite(rightInd,LOW);
    return;
  }

  if(millis()-lastIndM>500){
    lastIndM=millis();
    static bool blinkState=false;
    blinkState=!blinkState;
    digitalWrite(leftInd,(indL_toggle&&blinkState)?HIGH:LOW);
    digitalWrite(rightInd,(indR_toggle&&blinkState)?HIGH:LOW);
  }
}

void handleFlashPass(){
  if(!isPassing) return;

  if(millis()-lastPassM>100){
    lastPassM=millis();

    if(flashCount<6){ // 3 blinks = 6 toggles
      headLightOn=!headLightOn;
      updateHeadlight();
      flashCount++;
    }else{
      isPassing=false;
      flashCount=0;
      headLightOn=headLightBeforeFlash;
      updateHeadlight();
    }
  }
}

// Front ultrasonic safety (manual mode only)
void checkSafetyDistance(){
  if(currentMode!=0)return;

  int distance=globalDist;
  if(distance>0 && distance<=SAFETY_DISTANCE){
    if(safeHits<3)safeHits++;
  }else{
    safeHits=0;
  }

  if(safeHits>=2){                       // 2 ta porpor reading hole tobei
    if(!safetyStop){
      safetyStop=true;
      if(forward_toggle || currentDirection=='F'){
        hardBrake();
        forward_toggle=false;
        currentDirection='S';
      }
    }
  }else if(safeHits==0 && safetyStop){
    safetyStop=false;
    if(fHeld && !stopButtonPressed){     // button ekhono dhora, path clear -> abar chalu
      setMotors(1,0,1,0,motorSpeed);
      forward_toggle=true;
      currentDirection='F';
    }
  }
}

// ESP32 SMART CAR - FINAL VERSION (PART 2 of 3)

void handleModeButton(){
  static bool lastState=HIGH;
  static unsigned long lastPress=0;
  bool currentState=digitalRead(modeButton);

  if(currentState==LOW&&lastState==HIGH&&(millis()-lastPress>300)){
    lastPress=millis();
    changeMode((currentMode+1)%3);
  }
  lastState=currentState;
}

void recordPath(){
  if(!isRecording||currentMode!=0||isReturning)return;
  static char prevDir='S';
  static unsigned long prevTime=0;

  if(prevDir=='S'&&currentDirection!='S'){
    prevTime=millis();
    prevDir=currentDirection;
    return;
  }

  if(currentDirection!=prevDir&&prevDir!='S'){
    unsigned long duration=millis()-prevTime;
    if(pathIndex<300&&duration>50){
      pathMemory[pathIndex].dir=prevDir;
      pathMemory[pathIndex].spd=motorSpeed;
      pathMemory[pathIndex].duration=duration;
      pathIndex++;
    }
    prevDir=currentDirection;
    prevTime=millis();
  }
}

void returnToStart(){
  if(!isReturning)return;
  unsigned long elapsed=millis()-returnStateStartTime;

  switch(returnState){
    case IDLE:
      break;

    case TURNING_AROUND:
      if(returnStateStartTime==0){
        returnStateStartTime=millis();
        elapsed=0;
        currentDirection='L';
      }
      setMotors(0,1,1,0,220);
      if(elapsed>=turn180Time){
        hardBrake();
        currentDirection='S';
        returnState=GOING_BACK;
        returnStateStartTime=0;
        returnIndex=pathIndex-1;
        returnSubState=RETURN_PAUSING;
        returnPauseStart=millis();
      }
      break;

    case GOING_BACK:
      if(returnIndex<0){
        returnState=TURNING_ORIGINAL;
        returnStateStartTime=0;
        returnSubState=RETURN_MOVING;
        return;
      }

      if(returnSubState==RETURN_PAUSING){
        setMotors(0,0,0,0,0);
        currentDirection='S';
        if(millis()-returnPauseStart>=100){
          returnSubState=RETURN_MOVING;
          returnStateStartTime=0;
        }
        return;
      }

      if(returnStateStartTime==0){
        PathCommand cmd=pathMemory[returnIndex];
        returnStateStartTime=millis();
        elapsed=0;
        currentDirection=cmd.dir;
        switch(cmd.dir){
          case 'F':setMotors(1,0,1,0,220);break;
          case 'B':setMotors(0,1,0,1,220);break;
          case 'L':setMotors(1,0,0,1,220);break;  // car ulta, tai L -> R
          case 'R':setMotors(0,1,1,0,220);break;  // R -> L
        }
      }

      if(elapsed>=pathMemory[returnIndex].duration){
        hardBrake();
        currentDirection='S';
        returnIndex--;
        returnStateStartTime=0;
        returnSubState=RETURN_PAUSING;
        returnPauseStart=millis();
      }
      break;

    case TURNING_ORIGINAL:
      if(returnStateStartTime==0){
        returnStateStartTime=millis();
        elapsed=0;
        currentDirection='L';
      }
      setMotors(0,1,1,0,220);
      if(elapsed>=turn180Time){
        hardBrake();
        currentDirection='S';
        isReturning=false;
        returnState=IDLE;
        returnStateStartTime=0;
        returnSubState=RETURN_MOVING;
      }
      break;
  }
}

// ---------- WebSocket ----------

void sendStatus(){
  String ind="OFF";
  if(indL_toggle&&indR_toggle)ind="BOTH";
  else if(indL_toggle)ind="L";
  else if(indR_toggle)ind="R";

  // dist,dir,mode,ind,light,returning,safety,speed
  String j=String(globalDist)+","+String(currentDirection)+","+String(currentMode)
          +","+ind+","+String(headLightOn?1:0)+","+String(isReturning?1:0)
          +","+String(safetyStop?1:0)+","+String(motorSpeed);
  ws.broadcastTXT(j.c_str());
}

void handleCommand(uint8_t num, String c){
  // Speed slider: "S:200"
  if(c.startsWith("S:")){
    if(currentMode==0){
      motorSpeed=constrain(c.substring(2).toInt(),155,255);
      if(forward_toggle && !safetyStop)setMotors(1,0,1,0,motorSpeed);
    }
    return;
  }

  // Mode: "M:1"
  if(c.startsWith("M:")){
    int n=c.substring(2).toInt();
    changeMode(currentMode==n?0:n);
    return;
  }

  if(c=="HL"){
    manualLight=!manualLight;
    headLightOn=manualLight;
    updateHeadlight();
    return;
  }

  if(c=="RETURN"){
    if(currentMode!=0||pathIndex<=0||isReturning){
      ws.sendTXT(num,"ERR:RETURN");
      return;
    }
    isReturning=true;
    isRecording=false;
    returnState=TURNING_AROUND;
    returnStateStartTime=0;
    returnSubState=RETURN_MOVING;
    currentDirection='S';
    return;
  }

  if(currentMode!=0)return;

  if(c=="F"){
    fHeld=true;
    if(safetyStop)return;
    setMotors(1,0,1,0,motorSpeed);
    forward_toggle=true;
    currentDirection='F';
    directionStartTime=millis();
    if(!manualIndicatorLocked){
      indL_toggle=false;
      indR_toggle=false;
    }
  }
  else if(c=="L"){
    setMotors(0,1,1,0,motorSpeed);
    currentDirection='L';
    directionStartTime=millis();
    manualArrowPressed=true;
    if(!manualIndicatorLocked){
      indL_toggle=true;
      indR_toggle=false;
      manualTurnActive=false;
    }
  }
  else if(c=="R"){
    setMotors(1,0,0,1,motorSpeed);
    currentDirection='R';
    directionStartTime=millis();
    manualArrowPressed=true;
    if(!manualIndicatorLocked){
      indR_toggle=true;
      indL_toggle=false;
      manualTurnActive=false;
    }
  }
  else if(c=="B"){
    setMotors(0,1,0,1,motorSpeed);
    currentDirection='B';
    directionStartTime=millis();
    if(!manualIndicatorLocked){
      indL_toggle=false;
      indR_toggle=false;
    }
  }
  else if(c=="L_RELEASE"||c=="R_RELEASE"){
    setMotors(0,0,0,0,0);
    manualArrowPressed=false;
    currentDirection='S';
    if(!manualIndicatorLocked){
      manualTurnActive=true;
      manualIndicatorStartTime=millis();
    }
  }
  else if(c=="F_RELEASE"){
    fHeld=false;
    setMotors(0,0,0,0,0);
    forward_toggle=false;
    currentDirection='S';
  }
  else if(c=="B_RELEASE"){
    setMotors(0,0,0,0,0);
    currentDirection='S';
  }
  else if(c=="STOP_ALL"){
    fHeld=false;
    hardBrake();
    currentDirection='S';
  }
  else if(c=="STOP_PRESS"){
    fHeld=false;
    hardBrake();
    currentDirection='S';
    stopButtonPressed=true;
  }
  else if(c=="STOP_RELEASE"){
    stopButtonPressed=false;
    digitalWrite(leftInd,LOW);
    digitalWrite(rightInd,LOW);
  }
  else if(c=="IL"){
    if(indL_toggle&&manualIndicatorLocked){
      indL_toggle=false;
      manualIndicatorLocked=false;
      digitalWrite(leftInd,LOW);
    }else{
      indL_toggle=true;
      manualIndicatorLocked=true;
      manualTurnActive=false;
    }
  }
  else if(c=="IR"){
    if(indR_toggle&&manualIndicatorLocked){
      indR_toggle=false;
      manualIndicatorLocked=false;
      digitalWrite(rightInd,LOW);
    }else{
      indR_toggle=true;
      manualIndicatorLocked=true;
      manualTurnActive=false;
    }
  }
  else if(c=="PASS"){
    if(!isPassing){
      headLightBeforeFlash=headLightOn;
      isPassing=true;
      flashCount=0;
      lastPassM=millis();
      headLightOn=true;
      updateHeadlight();
    }
  }
}

void onWsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t length){
  if(type==WStype_CONNECTED){
    lastMsg=millis();
  }
  else if(type==WStype_TEXT){
    lastMsg=millis();                       // "P" heartbeat o ekhane count hoy
    handleCommand(num, String((char*)payload));
  }
  else if(type==WStype_DISCONNECTED){
    // Failsafe: shob client disconnect hole manual e car thamo
    if(ws.connectedClients()==0 && currentMode==0 && !isReturning){
      hardBrake();
      fHeld=false;
      forward_toggle=false;
      manualArrowPressed=false;
      stopButtonPressed=false;
      currentDirection='S';
    }
  }
}

void handleRoot();

// ---------- Non-blocking WiFi (STA) ----------
void startWiFiConnect(int index){
  Serial.print("\nTrying: ");
  Serial.println(networks[index][0]);
  WiFi.disconnect();
  WiFi.begin(networks[index][0], networks[index][1]);
  wfTry=index;
  wfStart=millis();
  wfConnecting=true;
}

void checkWiFiConnection(){
  // 1) Connected
  if(WiFi.status()==WL_CONNECTED){
    if(wfConnecting){
      wfConnecting=false;
      wfFails=0;
      activeNetwork=wfTry;
      Serial.print("Connected to ");
      Serial.println(networks[activeNetwork][0]);
      Serial.print("ESP32 IP: ");
      Serial.println(WiFi.localIP());
    }
    return;
  }

  // 2) Connected nai, kono chesta cholche na -> notun chesta shuru
  if(!wfConnecting){
    unsigned long gap=(wfFails>=2)?30000:5000;   // duita-i fail hole 30s por por
    if(millis()-lastWiFiCheck<gap)return;
    lastWiFiCheck=millis();
    int idx=(wfFails==0&&activeNetwork>=0)?activeNetwork:(wfTry+1)%2;
    startWiFiConnect(idx);
    return;
  }

  // 3) Chesta cholche, 10s e hoy nai -> timeout
  if(millis()-wfStart>10000){
    wfConnecting=false;
    wfFails++;
    lastWiFiCheck=millis();
    if(wfFails%2!=0)startWiFiConnect((wfTry+1)%2);  // arekta network try
    else WiFi.disconnect();                         // duita-i fail, kichukkhon opekkha
  }
}

void setup(){
  pinMode(IN1,OUTPUT);
  pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT);
  pinMode(IN4,OUTPUT);
  pinMode(trig,OUTPUT);
  pinMode(echo,INPUT);
  pinMode(headL,OUTPUT);
  pinMode(leftInd,OUTPUT);
  pinMode(rightInd,OUTPUT);
  pinMode(modeButton,INPUT_PULLUP);
  pinMode(statusLed,OUTPUT);

  digitalWrite(headL,LOW);
  digitalWrite(leftInd,LOW);
  digitalWrite(rightInd,LOW);

  pinMode(ENA,OUTPUT);
  pinMode(ENB,OUTPUT);

  myServo.attach(servoPin);
  myServo.write(83);
  servoAngle=83;
WiFi.mode(WIFI_AP_STA);
  Serial.begin(115200);

  WiFi.softAP("Multi_Functional_Robot_Car", "YOUR_PASSWORD");
  WiFi.setSleep(false);
  startWiFiConnect(0);          // background e connect hobe, setup atkabe na

  server.on("/",handleRoot);
  server.on("/wifi",[](){
    String t;
    if(WiFi.status()==WL_CONNECTED){
      t="Connected: "+WiFi.SSID()+"\nIP: "+WiFi.localIP().toString()+"\nSignal: "+String(WiFi.RSSI())+" dBm\nName: http://robot-car.local";
    }else{
      t="Home WiFi: NOT connected (AP only)";
    }
    server.send(200,"text/plain",t);
  });
  server.begin();

  ws.begin();
  ws.onEvent(onWsEvent);

  ArduinoOTA.setHostname("robot-car");
  ArduinoOTA.setPassword("YOUR_WIFI_PASSWORD");        // nijer moto password dao
  ArduinoOTA.onStart([](){ hardBrake(); });
  ArduinoOTA.begin();
}

void loop(){
  updateMotorRamp();
  ArduinoOTA.handle();

  // Heartbeat failsafe: manual mode e 1000ms kono message na ele car thamo
  if(ws.connectedClients()>0 && currentMode==0 && !isReturning
     && (currentDirection!='S'||forward_toggle) && millis()-lastMsg>1000){
    hardBrake();
    forward_toggle=false;
    fHeld=false;
    manualArrowPressed=false;
    currentDirection='S';
  }

  // Board LED (250ms por por update, driver call kom)
  static unsigned long lastLed=0;
  static bool ledBlink=false;
  if(millis()-lastLed>=250){
    lastLed=millis();
    if(WiFi.status()==WL_CONNECTED)digitalWrite(statusLed,HIGH);        // connected: solid
    else if(WiFi.softAPgetStationNum()>0)digitalWrite(statusLed,LOW);   // shudhu AP: off
    else{ledBlink=!ledBlink;digitalWrite(statusLed,ledBlink);}          // kichu na: blink
  }

  checkWiFiConnection();
  server.handleClient();
  ws.loop();
  handleModeButton();

  // Status push (10 Hz)
  static unsigned long lastStatus=0;
  if(millis()-lastStatus>=100){
    lastStatus=millis();
    if(ws.connectedClients()>0)sendStatus();
  }

  if(isReturning){
    returnToStart();
    updateHeadlight();
    handleBlinkIndicators();
    return;
  }

  if(currentMode==0){
    if(!isRecording&&currentDirection!='S'){
      isRecording=true;
      pathIndex=0;
    }
    recordPath();

    // Distance measurement (manual mode e)
    static unsigned long lastDistCheck=0;
    if(millis()-lastDistCheck>60){
      lastDistCheck=millis();
      if(servoAngle!=83)setServoAngle(83);
      globalDist=getDistanceNewPing();
      distCenter=globalDist;
    }
    checkSafetyDistance();
  }

  // Headlight control - manual only (unless flashing)
  if(!isPassing){
    headLightOn=manualLight;
  }

  updateHeadlight();
  handleFlashPass();
  handleBlinkIndicators();

  if(currentMode==1)runSmartObstacleAvoidance();
  else if(currentMode==2)runObjectFollower();
}

// ESP32 SMART CAR - FINAL VERSION (PART 3 of 3)

void handleRoot(){
  String s="<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width,initial-scale=1.0,user-scalable=no'>";
  s+="<script src='https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js'></script><style>";
  s+="body{background:#111;color:white;text-align:center;font-family:sans-serif;user-select:none;padding:10px;margin:0;}";
  s+=".btn{border:none;border-radius:12px;color:white;background:#333;cursor:pointer;min-height:60px;display:flex;align-items:center;justify-content:center;transition:0.2s;}";
  s+=".inactive{opacity:0.3!important;cursor:not-allowed!important;pointer-events:none;}";
  s+=".active{background:#00b0ff!important;box-shadow:0 0 15px #00b0ff;}";
  s+=".stop{background:#f44336!important;font-weight:bold;width:90px;}";
  s+=".nav-grid{display:inline-grid;grid-template-columns:repeat(3,90px);gap:12px;margin-top:15px;}";
  s+=".arrow{width:0;height:0;border-style:solid;display:inline-block;}";
  s+=".up{border-width:0 15px 25px 15px;border-color:transparent transparent #fff transparent;}";
  s+=".down{border-width:25px 15px 0 15px;border-color:#fff transparent transparent transparent;}";
  s+=".left{border-width:15px 25px 15px 0;border-color:transparent #fff transparent transparent;}";
  s+=".right{border-width:15px 0 15px 25px;border-color:transparent transparent transparent #fff;}";
  s+=".dist-box{margin:5px auto;padding:10px;border-radius:10px;background:#222;border:1px solid #444;width:180px;font-size:18px;color:#00e676;}";
  s+=".safety-alert{margin:10px auto;padding:8px;border-radius:10px;background:#ff1744;border:2px solid #ff5252;width:185px;font-size:14px;color:#fff;font-weight:bold;display:none;}";
  s+=".safety-alert.alert{animation:pulse 1s infinite;}";
  s+="@keyframes pulse{0%,100%{opacity:1;}50%{opacity:0.6;}}";
  s+=".icon-row{display:flex;justify-content:center;gap:8px;margin-top:20px;}";
  s+=".icon-btn-wrapper{display:flex;flex-direction:column;align-items:center;}";
  s+=".icon-btn{width:55px;height:55px;background:#222;border:2px solid #555;border-radius:10px;cursor:pointer;display:flex;align-items:center;justify-content:center;font-size:22px;transition:0.2s;}";
  s+=".icon-btn:active{transform:scale(0.95);}";
  s+=".icon-btn.active{background:#ff9800!important;border-color:#ff9800!important;box-shadow:0 0 15px #ff9800;}";
  s+=".icon-btn.inactive{opacity:0.3;pointer-events:none;}";
  s+=".icon-label{font-size:8px;color:#fff;margin-top:3px;text-align:center;white-space:nowrap;letter-spacing:0.5px;font-weight:500;text-transform:uppercase;}";
  s+=".gauge-box{position:relative;width:100px;height:100px;margin:5px auto 0 auto;}";
  s+="canvas{width:100px;height:100px;}";
  s+=".gauge-val{position:absolute;top:40%;left:50%;transform:translateX(-50%);font-size:16px;color:#00b0ff;font-weight:bold;}";
  s+=".gauge-label{position:absolute;top:65%;left:50%;transform:translateX(-50%);font-size:10px;color:#aaa;font-weight:bold;letter-spacing:1px;}";
  s+=".slider-container{margin:35px auto;width:100%;max-width:340px;display:block;padding:0 24px;}";
  s+=".slider-container.inactive{opacity:0.3;pointer-events:none;}";
  s+="input[type=range]{-webkit-appearance:none;width:100%;height:6px;background:rgba(255,255,255,0.1);border-radius:5px;outline:none;border:1px solid #333;}";
  s+="input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:18px;height:18px;background:#00b0ff;border:2px solid #fff;border-radius:50%;cursor:pointer;box-shadow:0 0 10px #00b0ff;}";
  s+=".m-footer{position:fixed;bottom:0;left:0;width:100%;display:flex;justify-content:space-evenly;padding:15px 0;background:#1a1a1a;border-top:1px solid #444;z-index:100;}";
  s+=".m-btn{width:30%;padding:12px 0;background:#333;border:1px solid #555;border-radius:8px;font-size:11px;color:#fff;}";
  s+=".viz-container{display:flex;gap:10px;justify-content:center;margin:15px auto;max-width:340px;padding:0 10px;}";
  s+=".viz-box{flex:1;background:linear-gradient(135deg,#16213e,#0f3460);border:2px solid #00b0ff;border-radius:12px;padding:10px;min-height:180px;position:relative;box-shadow:0 8px 25px rgba(0,176,255,0.4);}";
  s+=".viz-title{font-size:9px;color:#00b0ff;text-align:center;margin-bottom:8px;text-transform:uppercase;letter-spacing:1.2px;font-weight:700;}";
  s+="#map2d{width:100%;height:150px;background:radial-gradient(circle at 50% 50%,#0f0f1e,#000);border-radius:8px;position:relative;overflow:hidden;border:1px solid rgba(0,176,255,0.4);box-shadow:inset 0 0 30px rgba(0,176,255,0.1);}";
  s+=".grid-line{stroke:rgba(0,176,255,0.15);stroke-width:1;}";
  s+=".grid-major{stroke:rgba(0,176,255,0.3);stroke-width:1.5;}";
  s+=".path-line{stroke:#00e676;stroke-width:3;fill:none;filter:drop-shadow(0 0 5px #00e676);}";
  s+=".car-icon{filter:drop-shadow(0 0 10px #00b0ff);}";
  s+=".car-body{fill:#00b0ff;stroke:#fff;stroke-width:1.5;}";
  s+=".car-window{fill:rgba(255,255,255,0.3);}";
  s+=".headlight{fill:#ffeb3b;filter:drop-shadow(0 0 5px #ffeb3b);}";
  s+=".speed-indicator{position:absolute;top:5px;left:5px;background:rgba(0,176,255,0.2);padding:4px 6px;border-radius:5px;font-size:7px;font-weight:bold;color:#00b0ff;border:1.3px solid rgba(0,176,255,0.5);backdrop-filter:blur(10px);}";
  s+=".distance-indicator{position:absolute;top:5px;right:5px;background:rgba(255,235,59,0.2);padding:3.5px 5px;border-radius:5px;font-size:7px;font-weight:bold;color:#ffeb3b;border:1.3px solid rgba(255,235,59,0.5);backdrop-filter:blur(10px);}";
  s+=".mode-badge{position:absolute;bottom:5px;left:5px;background:rgba(255,64,129,0.2);padding:3px 5px;border-radius:5px;font-size:6px;font-weight:bold;color:#ff4081;border:1.2px solid rgba(255,64,129,0.5);backdrop-filter:blur(10px);text-transform:uppercase;letter-spacing:1px;}";
  s+=".compass{position:absolute;bottom:5px;right:6px;width:40px;height:40px;background:rgba(0,0,0,0.5);border-radius:50%;border:2px solid #00b0ff;display:flex;align-items:center;justify-content:center;font-size:10px;font-weight:bold;box-shadow:0 0 10px rgba(0,176,255,0.4);overflow:hidden;}";
  s+=".compass-arrow{width:0;height:0;border-left:6px solid transparent;border-right:6px solid transparent;border-bottom:15px solid #ff1744;position:absolute;top:7px;transition:transform 0.3s ease;}";
  s+="#viz3d{width:100%;height:150px;border-radius:8px;border:1px solid rgba(0,176,255,0.4);background:#0a0a0a;}";
  s+="</style></head><body><h2>ROBO DASHBOARD</h2>";
  s+="<div class='gauge-box'><canvas id='gauge' width='100' height='100'></canvas><div class='gauge-val' id='gv'>0%</div><div class='gauge-label'>SPEED</div></div>";
  s+="<div class='dist-box'>Distance: <span id='dist'>0</span> cm</div>";
  s+="<div class='safety-alert' id='safetyAlert'>OBSTACLE DETECTED!</div>";
  s+="<div class='nav-grid'><div></div><button id='btnF' class='btn' onmousedown=\"fM('F',this)\" onmouseup=\"fR()\" ontouchstart=\"fM('F',this)\" ontouchend=\"fR()\"><i class='arrow up'></i></button><div></div>";
  s+="<button class='btn' onmousedown=\"fM('L',this)\" onmouseup=\"rsM()\" ontouchstart=\"fM('L',this)\" ontouchend=\"rsM()\"><i class='arrow left'></i></button>";
  s+="<button class='btn stop' onmousedown=\"stopPress()\" onmouseup=\"stopRelease()\" ontouchstart=\"stopPress()\" ontouchend=\"stopRelease()\">STOP</button>";
  s+="<button class='btn' onmousedown=\"fM('R',this)\" onmouseup=\"rsM()\" ontouchstart=\"fM('R',this)\" ontouchend=\"rsM()\"><i class='arrow right'></i></button>";
  s+="<div></div><button class='btn' onmousedown=\"fM('B',this)\" onmouseup=\"rsM()\" ontouchstart=\"fM('B',this)\" ontouchend=\"rsM()\"><i class='arrow down'></i></button><div></div></div>";
  s+="<div class='icon-row'>";
  s+="<div class='icon-btn-wrapper'><button id='il' class='icon-btn' onclick=\"tInd('IL',this)\"><span style='color:#00b0ff;font-size:24px;'>&#9668;</span></button><div class='icon-label'>L-IND</div></div>";
  s+="<div class='icon-btn-wrapper'><button id='hl' class='icon-btn' onclick=\"tHL(this)\">&#128161;</button><div class='icon-label'>LIGHT</div></div>";
  s+="<div class='icon-btn-wrapper'><button id='ir' class='icon-btn' onclick=\"tInd('IR',this)\"><span style='color:#00b0ff;font-size:24px;'>&#9658;</span></button><div class='icon-label'>R-IND</div></div>";
  s+="<div class='icon-btn-wrapper'><button id='ps' class='icon-btn' onclick=\"flash(this)\">&#9889;</button><div class='icon-label'>FLASH</div></div>";
  s+="<div class='icon-btn-wrapper'><button id='retBtn' class='icon-btn' onclick=\"returnHome(this)\">&#127968;</button><div class='icon-label'>RETURN</div></div>";
  s+="<div class='icon-btn-wrapper'><button id='hn' class='icon-btn' onmousedown=\"f('H_ON',this)\" onmouseup=\"f('H_OFF',this);rs(this)\" ontouchstart=\"f('H_ON',this)\" ontouchend=\"f('H_OFF',this);rs(this)\">&#128226;</button><div class='icon-label'>HORN</div></div>";
  s+="</div>";
  s+="<div class='viz-container'>";
  s+="<div class='viz-box'><div class='viz-title'>2D TACTICAL MAP</div><div id='map2d'>";
  s+="<svg width='100%' height='100%' id='mapSvg' viewBox='0 0 150 150'>";
  s+="<defs><filter id='glow'><feGaussianBlur stdDeviation='2' result='coloredBlur'/><feMerge><feMergeNode in='coloredBlur'/><feMergeNode in='SourceGraphic'/></feMerge></filter></defs>";
  s+="<g id='gridLines'></g>";
  s+="<path id='pathTrail' class='path-line' d='M75,75'/>";
  s+="<g id='carIcon' class='car-icon' transform='translate(75,75) rotate(0)'>";
  s+="<rect class='car-body' x='-7.5' y='-10' width='15' height='20' rx='2.5'/>";
  s+="<rect class='car-window' x='-6' y='-7.5' width='12' height='6' rx='1'/>";
  s+="<circle class='headlight' cx='-5' cy='10' r='1.5'/>";
  s+="<circle class='headlight' cx='5' cy='10' r='1.5'/>";
  s+="<circle cx='-6' cy='-9' r='2' fill='#333'/>";
  s+="<circle cx='6' cy='-9' r='2' fill='#333'/>";
  s+="<circle cx='-6' cy='9' r='2' fill='#333'/>";
  s+="<circle cx='6' cy='9' r='2' fill='#333'/>";
  s+="</g></svg>";
  s+="<div class='speed-indicator'><span id='speed2d'>0</span> PWM</div>";
  s+="<div class='distance-indicator'><span id='dist2d'>0</span> cm</div>";
  s+="<div class='mode-badge' id='modeBadge'>MANUAL</div>";
  s+="<div class='compass'><div class='compass-arrow' id='compassArrow'></div><div style='margin-top:25px;'>N</div></div>";
  s+="</div></div>";
  s+="<div class='viz-box'><div class='viz-title'>3D ENVIRONMENT VIEW</div><canvas id='viz3d'></canvas></div>";
  s+="</div>";
  s+="<div class='slider-container' id='sliderBox'><div style='display:flex;align-items:center;gap:8px;width:100%;'><span style='font-size:10px;color:#00b0ff;flex-shrink:0;font-weight:bold;'>PWM</span>";
  s+="<input type='range' id='spdRange' min='155' max='255' value='255' oninput=\"spd(this.value)\" style='flex:1;'><span id='pwmMax' style='font-size:10px;color:#00b0ff;flex-shrink:0;font-weight:bold;'>255</span></div>";
  s+="<p style='font-size:9px;color:#777;margin-top:8px;'>SPEED CONTROL</p></div>";
  s+="<div style='height:100px;'></div>";
  s+="<div class='m-footer'><button id='m0' class='m-btn active' onclick=\"m(0,this)\">MANUAL</button><button id='m1' class='m-btn' onclick=\"m(1,this)\">AVOID</button>";
  s+="<button id='m2' class='m-btn' onclick=\"m(2,this)\">FOLLOW</button></div>";

  // ---------- SCRIPT (fetch -> WebSocket, + clock box) ----------
  s+="<script>var curM=0,manualLight=false,curSpeed=255,lastMode=-1,curDir='S',sock,blocked=false;";
  s+="function connectWS(){sock=new WebSocket('ws://'+location.hostname+':81/');sock.onmessage=function(ev){onStatus(ev.data);};sock.onclose=function(){setTimeout(connectWS,1000);};}";
  s+="function snd(c){if(sock&&sock.readyState==1)sock.send(c);}";
  s+="function showClock(){var d=new Date();var a=document.getElementById('safetyAlert');a.style.display='block';a.classList.remove('alert');a.innerHTML='<span class=\\'clock\\'>'+d.toLocaleTimeString('en-US')+'</span><span class=\\'divider\\'>  |  </span><span class=\\'clock\\'>'+d.toLocaleDateString('en-GB',{day:'2-digit',month:'short',year:'numeric'})+'</span>';}";
  s+="function onStatus(d){if(d.indexOf('ERR:')==0){alert('Record path first!');return;}let p=d.split(',');document.getElementById('dist').innerHTML=p[0];document.getElementById('dist2d').textContent=p[0];curDir=p[1];let m=parseInt(p[2]);curM=m;document.querySelectorAll('.m-btn').forEach(b=>b.classList.remove('active'));if(m==1){document.getElementById('m1').classList.add('active');document.getElementById('modeBadge').textContent='AVOID';}else if(m==2){document.getElementById('m2').classList.add('active');document.getElementById('modeBadge').textContent='FOLLOW';}else{document.getElementById('m0').classList.add('active');document.getElementById('modeBadge').textContent='MANUAL';}if(m!=lastMode){lastMode=m;curSpeed=parseInt(p[7]);updateSpeedDisplay(m,curSpeed);}let il=document.getElementById('il'),ir=document.getElementById('ir');if(p[3]=='L'){il.classList.add('active');ir.classList.remove('active');}else if(p[3]=='R'){ir.classList.add('active');il.classList.remove('active');}else if(p[3]=='BOTH'){il.classList.add('active');ir.classList.add('active');}else{il.classList.remove('active');ir.classList.remove('active');}if(!manualLight){let h=document.getElementById('hl');if(p[4]=='1')h.classList.add('active');else h.classList.remove('active');}let rb=document.getElementById('retBtn');if(p[5]=='1')rb.classList.add('active');else rb.classList.remove('active');blocked=(p[6]=='1');if(blocked){let a=document.getElementById('safetyAlert');a.innerHTML='FRONT BLOCKED!';a.style.display='block';a.classList.add('alert');}else{showClock();}}";
  s+="function isManualDisabled(){return curM!=0;}";
  s+="function stopPress(){if(isManualDisabled())return;snd('STOP_PRESS');}";
  s+="function stopRelease(){if(isManualDisabled())return;snd('STOP_RELEASE');}";
  s+="function f(c,e){if(isManualDisabled())return;snd(c);if(e)e.classList.add('active');}";
  s+="function rs(e){if(isManualDisabled())return;if(e)e.classList.remove('active');}";
  s+="function fM(c,e){if(isManualDisabled())return;snd(c);e.classList.add('active');}";
  s+="function fR(){if(isManualDisabled())return;snd('F_RELEASE');document.getElementById('btnF').classList.remove('active');}";
  s+="function rsM(){if(isManualDisabled())return;var btn=event.target.closest('.btn');document.querySelectorAll('.nav-grid .btn:not(#btnF):not(.stop)').forEach(b=>b.classList.remove('active'));if(btn.querySelector('.left'))snd('L_RELEASE');else if(btn.querySelector('.right'))snd('R_RELEASE');else if(btn.querySelector('.down'))snd('B_RELEASE');}";
  s+="function tHL(e){manualLight=!manualLight;snd('HL');if(manualLight)e.classList.add('active');else e.classList.remove('active');}";
  s+="function flash(e){if(isManualDisabled())return;snd('PASS');}";
  s+="function m(v,e){let isA=e.classList.contains('active');document.querySelectorAll('.btn:not(.stop),.m-btn,.icon-btn:not(#hl)').forEach(b=>b.classList.remove('active'));document.getElementById('il').classList.remove('active');document.getElementById('ir').classList.remove('active');if(!isA){e.classList.add('active');curM=v;}else{curM=0;document.getElementById('m0').classList.add('active');}snd('M:'+v);}";
  s+="function updateSpeedDisplay(mode,speed){let slider=document.getElementById('spdRange'),sliderBox=document.getElementById('sliderBox');let navBtns=document.querySelectorAll('.nav-grid .btn,.icon-btn:not(#hl)');slider.value=speed;draw(speed);curSpeed=speed;document.getElementById('pwmMax').innerText=speed;document.getElementById('speed2d').textContent=speed;if(mode==0){slider.disabled=false;sliderBox.classList.remove('inactive');navBtns.forEach(b=>b.classList.remove('inactive'));}else{slider.disabled=true;sliderBox.classList.add('inactive');navBtns.forEach(b=>b.classList.add('inactive'));}}";
  s+="function tInd(c,e){if(isManualDisabled())return;snd(c);}";
  s+="function returnHome(e){if(curM!=0)return;snd('RETURN');}";
  s+="function draw(v){var c=document.getElementById('gauge'),ctx=c.getContext('2d'),p=((v-155)/100)*100;document.getElementById('gv').innerText=Math.round(p)+'%';ctx.clearRect(0,0,100,100);ctx.beginPath();ctx.arc(50,50,42,0.8*Math.PI,0.2*Math.PI);ctx.strokeStyle='#333';ctx.lineWidth=8;ctx.lineCap='round';ctx.stroke();ctx.beginPath();ctx.arc(50,50,42,0.8*Math.PI,(0.8+(1.4*(p/100)))*Math.PI);ctx.strokeStyle='#00b0ff';ctx.lineWidth=8;ctx.lineCap='round';ctx.stroke();}";
  s+="function spd(v){let newSpeed=parseInt(v);curSpeed=newSpeed;draw(newSpeed);document.getElementById('pwmMax').innerText=newSpeed;document.getElementById('speed2d').textContent=newSpeed;snd('S:'+newSpeed);}";
  s+="setInterval(function(){if(!blocked)showClock();},1000);showClock();";
  s+="draw(255);connectWS();";
  // Heartbeat: 200ms por por "P" pathay
  s+="setInterval(function(){snd('P');},200);";
  // Keyboard control: Arrow keys / WASD, Space = STOP
  s+="var kmap={'arrowup':'F','w':'F','arrowleft':'L','a':'L','arrowright':'R','d':'R','arrowdown':'B','s':'B'};";
  s+="function kbtn(c){if(c=='F')return document.getElementById('btnF');return document.querySelector('.nav-grid .arrow.'+{L:'left',R:'right',B:'down'}[c]).parentElement;}";
  s+="document.addEventListener('keydown',function(e){if(e.repeat||curM!=0)return;var k=e.key.toLowerCase();if(k==' '){e.preventDefault();snd('STOP_PRESS');return;}var c=kmap[k];if(!c)return;e.preventDefault();snd(c);kbtn(c).classList.add('active');});";
  s+="document.addEventListener('keyup',function(e){if(curM!=0)return;var k=e.key.toLowerCase();if(k==' '){snd('STOP_RELEASE');return;}var c=kmap[k];if(!c)return;snd(c+'_RELEASE');kbtn(c).classList.remove('active');});";
  s+="window.addEventListener('blur',function(){if(curM==0)snd('F_RELEASE');});";
  // ---------- ekhan theke niche original er moto, kono change nai ----------
  s+="const grid=document.getElementById('gridLines');for(let i=0;i<=150;i+=15){const l1=document.createElementNS('http://www.w3.org/2000/svg','line');l1.setAttribute('x1',i);l1.setAttribute('y1',0);l1.setAttribute('x2',i);l1.setAttribute('y2',150);l1.setAttribute('class',i%30==0?'grid-major':'grid-line');grid.appendChild(l1);const l2=document.createElementNS('http://www.w3.org/2000/svg','line');l2.setAttribute('x1',0);l2.setAttribute('y1',i);l2.setAttribute('x2',150);l2.setAttribute('y2',i);l2.setAttribute('class',i%30==0?'grid-major':'grid-line');grid.appendChild(l2);}";
  s+="var carX=75,carY=75,carRot=0,pathData='M75,75',lastDraw=0;";
  s+="function updateMap(dir){let car=document.getElementById('carIcon');if(!car)return;let now=Date.now();if(dir=='F'){let rad=(carRot-90)*Math.PI/180;carX+=Math.cos(rad)*2.5;carY+=Math.sin(rad)*2.5;if(now-lastDraw>40){pathData+=` L${Math.round(carX)},${Math.round(carY)}`;document.getElementById('pathTrail').setAttribute('d',pathData);lastDraw=now;}}else if(dir=='B'){let rad=(carRot-90)*Math.PI/180;carX-=Math.cos(rad)*2.5;carY-=Math.sin(rad)*2.5;if(now-lastDraw>40){pathData+=` L${Math.round(carX)},${Math.round(carY)}`;document.getElementById('pathTrail').setAttribute('d',pathData);lastDraw=now;}}else if(dir=='L')carRot-=15;else if(dir=='R')carRot+=15;if(carX<5||carX>145||carY<5||carY>145){carX=75;carY=75;carRot=0;pathData='M75,75';document.getElementById('pathTrail').setAttribute('d',pathData);}car.setAttribute('transform',`translate(${carX},${carY}) rotate(${carRot})`);document.getElementById('compassArrow').style.transform=`rotate(${carRot}deg)`;update3D(dir);}";
  s+="var scene,camera,renderer,carMesh,isInit=false;function init3D(){if(isInit)return;try{var canvas=document.getElementById('viz3d');if(!canvas)return;var w=canvas.clientWidth||150,h=canvas.clientHeight||150;scene=new THREE.Scene();scene.background=new THREE.Color(0x0a0a0a);scene.fog=new THREE.Fog(0x0a0a0a,15,30);camera=new THREE.PerspectiveCamera(45,w/h,0.1,1000);camera.position.set(8,8,12);camera.lookAt(0,0,0);renderer=new THREE.WebGLRenderer({canvas:canvas,antialias:true});renderer.setSize(w,h);renderer.shadowMap.enabled=true;var groundGeo=new THREE.PlaneGeometry(20,20);var groundMat=new THREE.MeshStandardMaterial({color:0x0f0f1e,roughness:0.8,metalness:0.2});var ground=new THREE.Mesh(groundGeo,groundMat);ground.rotation.x=-Math.PI/2;ground.receiveShadow=true;scene.add(ground);var gridHelper=new THREE.GridHelper(20,20,0x00b0ff,0x1a1a2e);gridHelper.material.opacity=0.3;gridHelper.material.transparent=true;scene.add(gridHelper);var carGroup=new THREE.Group();var bodyGeo=new THREE.BoxGeometry(0.6,0.3,1);var bodyMat=new THREE.MeshLambertMaterial({color:0x00b0ff,emissive:0x003366});var body=new THREE.Mesh(bodyGeo,bodyMat);body.position.y=0.15;body.castShadow=true;carGroup.add(body);var cabinGeo=new THREE.BoxGeometry(0.5,0.2,0.5);var cabinMat=new THREE.MeshLambertMaterial({color:0x1a1a2e});var cabin=new THREE.Mesh(cabinGeo,cabinMat);cabin.position.set(0,0.35,-0.1);cabin.castShadow=true;carGroup.add(cabin);var lightGeo=new THREE.SphereGeometry(0.08,8,8);var lightMat=new THREE.MeshBasicMaterial({color:0xffeb3b});var light1=new THREE.Mesh(lightGeo,lightMat);light1.position.set(-0.25,0.15,0.5);carGroup.add(light1);var light2=new THREE.Mesh(lightGeo,lightMat);light2.position.set(0.25,0.15,0.5);carGroup.add(light2);carMesh=carGroup;scene.add(carMesh);var ambientLight=new THREE.AmbientLight(0x404040,2);scene.add(ambientLight);var dirLight=new THREE.DirectionalLight(0xffffff,1);dirLight.position.set(10,10,5);dirLight.castShadow=true;scene.add(dirLight);var spotLight=new THREE.SpotLight(0x00b0ff,1);spotLight.position.set(0,10,0);spotLight.angle=Math.PI/4;scene.add(spotLight);isInit=true;animate3D();}catch(e){console.error('3D error:',e);}}";
  s+="var cameraAngle=0;function animate3D(){requestAnimationFrame(animate3D);cameraAngle+=0.005;camera.position.x=Math.cos(cameraAngle)*12;camera.position.z=Math.sin(cameraAngle)*12;camera.position.y=8;camera.lookAt(0,0,0);renderer.render(scene,camera);}";
  s+="function update3D(dir){if(!carMesh)return;const mv=0.2;if(dir=='F'){const angle=carMesh.rotation.y;carMesh.position.x+=Math.sin(angle)*mv;carMesh.position.z+=Math.cos(angle)*mv;}else if(dir=='B'){const angle=carMesh.rotation.y;carMesh.position.x-=Math.sin(angle)*mv;carMesh.position.z-=Math.cos(angle)*mv;}else if(dir=='L'){carMesh.rotation.y+=0.15;}else if(dir=='R'){carMesh.rotation.y-=0.15;}carMesh.position.x=Math.max(-8,Math.min(8,carMesh.position.x));carMesh.position.z=Math.max(-8,Math.min(8,carMesh.position.z));}";
  s+="setTimeout(()=>{init3D();},1000);";
  s+="setInterval(()=>{if(curDir!='S')updateMap(curDir);},50);";
  s+="</script></body></html>";
  server.send(200,"text/html",s);
}
