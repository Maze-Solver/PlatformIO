// =====================================================================================
// full_run.cpp - complete run: Section A (4x4) -> line following -> Section B (9x9)
// PlatformIO env "full_run". Arduino Mega 2560 / BTS7960 / HC-SR04 x3 / encoders /
// MPU6050 (gyro Z) / 8-channel IR array A0-A7.
//
// RUN 1 (no proven maps in EEPROM):
//   A: flood-fill exploration of the 4x4 from the start cell (any cell, any heading).
//      The exit cell is found with the IR (white band of the exit marker), the exit edge
//      is the open outer edge of that corner cell. Exploring stops as soon as the shortest
//      start->exit path is proven; the A map is saved, the robot drives to the exit cell.
//   Line: drive out of the exit cell, pick up the bridge line, follow it to the black
//      9x9 board, centre on the 9x9 start marker (white square outline, black centre).
//   B: flood-fill exploration of the 9x9 until the shortest start->finish path is proven
//      (finish = the only all-white cell). The B map is saved and the robot stops.
// RUN 2 / RUN 3 (both maps proven): A shortest path -> line -> B shortest path to the finish.
//   Place the robot in the same A start cell, facing the same way as in run 1.
//   A run that stopped half way keeps its partial map and continues after RESET.
// Double press RESET (2nd press within 3 s) wipes both maps (LED blinks fast 5x).
// LED after the gyro calibration: 1 blink = explore A, 2 = continue A, 3 = replay A.
//
// Source of the numbers: motion/solver from maze9.cpp. Section A IR thresholds, marker
// dimensions, line follower measurements and the bridge/9x9 entry limits from the
// adjustment file (main.cpp V59n). Section B IR thresholds from maze9.cpp.
// =====================================================================================
#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include <string.h>

// ============================== 1. SETTINGS ==============================
const bool WAIT_FOR_SERIAL_GO = false;        // true = wait for 'g' over serial (bench only)
const unsigned long START_DELAY_MS = 2000;    // after the gyro calibration, before moving

// Robot geometry
const float CELL_CM = 25.0f;
const float WALL_THICK_CM = 1.0f;
const float FRONT_SENSOR_TO_AXLE_CM = 6.2f;
// Front reading when the axle is at the cell centre: 12.5 - 0.5 - 6.2 = 5.8 cm
const float FRONT_CENTRE_CM = CELL_CM*0.5f - WALL_THICK_CM*0.5f - FRONT_SENSOR_TO_AXLE_CM;
const float IR_TO_AXLE_CM = 4.7f;             // IR array is 4.7 cm ahead of the axle
const float SIDE_CENTRE_CM = 5.0f;            // side gap when centred (sensors 14 cm apart)
const float LEFT_TICKS_PER_CM = 23.50f;
const float RIGHT_TICKS_PER_CM = 23.36f;

// Wall classification (stationary scan) and wall following (while driving)
const float FRONT_WALL_CM = 18.0f;
const float SIDE_WALL_CM = 18.0f;
const float SIDE_FOLLOW_CM = 10.0f;
const float FRONT_PRIORITY_CM = 8.0f;         // front wall may change the move length by this much
const float FRONT_STOP_EXTRA_CM = 1.5f;       // stop this much early (coasting)
const float FRONT_SAFETY_CM = 3.5f;

// Driving
const int EXPLORE_PWM = 120;
const int REPLAY_PWM = 150;
const int START_PWM = 70;
const int MIN_PWM = 55;
const float RAMP_PWM_PER_S = 350.0f;
const float DECEL_PWM_PER_CM = 5.0f;
const float HEAD_KP = 2.2f;
const float HEAD_KD = 0.10f;
const int TRIM_MAX = 30;
const float LAT_KP_DEG_PER_CM = 5.0f;
const float LAT_MAX_DEG = 12.0f;
const float SIDE_DANGER_CM = 3.0f;
const int DANGER_PWM = 70;
const float SENSOR_HALF_SPAN_CM = 7.0f;
const float SIDE_SENSOR_FORWARD_CM = 2.7f;
const float LAT_FIX_CM = 1.5f;
const float LAT_FIX_DEG = 30.0f;
const int SHIFT_PWM = 60;
const float LAT_HOLD_CM = 50.0f;
const float SIDE_CONTACT_CM = 2.2f;
const float CONTACT_YAW_DEG = 20.0f;
const float RECOVER_BACK_CM = 4.0f;
const unsigned long STALL_MS = 800;
const unsigned long CELL_TIME_MS = 4000;

// Turning (pivot in place on the axle)
const int TURN_PWM = 72, TURN_SLOW_PWM = 45;
const float TURN_SLOW_DEG = 25.0f;
const float TURN_TOL_DEG = 2.0f;
const unsigned long TURN_SETTLE_MS = 60;
const float HEADING_FIX_DEG = 3.0f;
const float ALONG_FIX_CM = 1.0f;
const uint8_t MAX_FAILS = 8;

// ---------- IR ----------
// Section A (adjustment file V59h): a sensor reads BLACK at or above its threshold.
// Used for the 4x4 exit marker and for line presence. Re-measure if the IR height changed.
const int IR_A_BLACK[8] = {640,650,676,692,622,950,645,668};
// Line follower scaling (adjustment file V59h): white marker / black floor per sensor.
const int IR_LINE_WHITE[8] = {417,445,496,526,490,898,477,466};
const int IR_LINE_BLACK[8] = {863,855,856,858,754,1003,814,871};
// Section B (maze9.cpp, measured 2026-12-09): a sensor reads WHITE below its threshold.
const int IR_B_WHITE_BELOW[8] = {440,595,690,715,715,665,715,740};
const uint8_t IR_WHITE_NEEDED = 7;            // B finish: 7 of 8 sensors white

// Exit / start marker along the track (measured): white 3.5, black 11.5, white 3.5 cm
const float MARKER_BOX_CM = 11.5f;
const float MARKER_MIN_BLACK_CM = 8.0f;       // box shorter than this = noise
const float MARKER_MAX_BLACK_CM = 16.0f;      // longer = floor / line, not the box
const float MARKER_MIN_WHITE_CM = 2.0f;       // far white band must last this long
const float BAND_MIN_CM = 1.5f;               // a crossed white band (3.5 cm) while exploring A
const float BAND_MAX_CM = 6.0f;

// ---------- Line follower (measurements from the adjustment file) ----------
const int LINE_BASE_PWM = 65, LINE_CURVE_PWM = 55, LINE_MAX_PWM = 130, LINE_MIN_PWM = 25;
const float LINE_KP = 0.018f, LINE_KD = 0.035f;
const float LINE_GYRO_KD = 0.05f;             // PWM per deg/s, damps over-steering
const int SHARP_TRIGGER = 2100, SHARP_EXIT = 1000;
const int SHARP_OUTER_PWM = 65, SHARP_INNER_REV = 30;
const unsigned long SHARP_MIN_MS = 70, SHARP_MAX_MS = 1300;
const float SHARP_MAX_DEG = 150.0f;
const int SEARCH_OUTER_PWM = 42, SEARCH_INNER_REV = 18;
const unsigned long LINE_LOST_MS = 2000;
const float LINE_FRONT_STOP_CM = 4.0f;
const uint8_t LINE_FRONT_CLOSE = 3;           // consecutive close front readings to stop
const unsigned long LINE_PERIOD_US = 6000;    // loop period of the tested follower (PD gains per loop)
const int16_t LINE_POS[8] = {-3500,-2500,-1500,-500,500,1500,2500,3500};
// A -> line hand-off and line -> 9x9 hand-off
const int ENTRY_PWM = 50;
const float ENTRY_MAX_CM = 24.0f;
const unsigned long ENTRY_TIMEOUT_MS = 6000;
const float B_MIN_LINE_CM = 20.0f;            // ignore the floor test for the first 20 cm of line
const uint8_t B_BLACK_SENSORS = 7;            // of 8
const uint8_t B_BLACK_SAMPLES = 4;
const float B_BLACK_CM = 7.0f;                // continuous black before it counts as the board
const float B_MAX_AXIS_DEG = 12.0f;
const float B_MAX_RATE_DPS = 40.0f;
const float B_MARKER_MAX_CM = 40.0f;          // marker must be found within this distance
const unsigned long B_ENTRY_TIMEOUT_MS = 8000;

// ============================== 2. PINS ==============================
const uint8_t LEFT_RPWM=2, LEFT_LPWM=3, RIGHT_RPWM=4, RIGHT_LPWM=5;
const uint8_t LEFT_REN=22, LEFT_LEN=23, RIGHT_REN=24, RIGHT_LEN=25;
const bool LEFT_REVERSED=false, RIGHT_REVERSED=true;
const uint8_t FRONT_TRIG=30, FRONT_ECHO=31, LEFT_TRIG=32, LEFT_ECHO=33, RIGHT_TRIG=34, RIGHT_ECHO=35;
const uint8_t LEFT_ENC_A=18, RIGHT_ENC_A=19;
const uint8_t IR_PINS[8]={A0,A1,A2,A3,A4,A5,A6,A7};
const uint8_t LED_PIN=LED_BUILTIN;

// ============================== 3. MOTORS ==============================
void setMotor(uint8_t rpwm,uint8_t lpwm,int pwm,bool reverse){
  pwm=constrain(pwm,-255,255);
  if(reverse)pwm=-pwm;
  if(pwm>0){analogWrite(lpwm,0);analogWrite(rpwm,pwm);}
  else if(pwm<0){analogWrite(rpwm,0);analogWrite(lpwm,-pwm);}
  else{analogWrite(rpwm,0);analogWrite(lpwm,0);}
}
// drive(l,r) with l > r turns clockwise (right, +yaw)
void drive(int l,int r){
  setMotor(LEFT_RPWM,LEFT_LPWM,l,LEFT_REVERSED);
  setMotor(RIGHT_RPWM,RIGHT_LPWM,r,RIGHT_REVERSED);
}
void haltMotors(){drive(0,0);}

// ============================== 4. ENCODERS ==============================
volatile uint32_t leftTicks=0,rightTicks=0;
void onLeftTick(){++leftTicks;}
void onRightTick(){++rightTicks;}
void takeTicks(uint32_t &l,uint32_t &r){noInterrupts();l=leftTicks;r=rightTicks;interrupts();}
float travelledCm(uint32_t l0,uint32_t r0){
  uint32_t l,r;takeTicks(l,r);
  return ((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
}

// ============================== 5. GYRO (MPU6050 Z) ==============================
const uint8_t MPU_ADDR=0x68;
const float YAW_SIGN=-1.0f, GYRO_LSB=131.0f;
float gyroBias=0,yawDeg=0,gyroRate=0;
uint32_t lastGyroUs=0;
bool gyroGood=false;
bool gyroWrite(uint8_t reg,uint8_t val){
  Wire.beginTransmission(MPU_ADDR);Wire.write(reg);Wire.write(val);
  return Wire.endTransmission()==0;
}
bool gyroRead(int16_t &z){
  Wire.beginTransmission(MPU_ADDR);Wire.write((uint8_t)0x47);
  if(Wire.endTransmission(false)!=0)return false;
  if(Wire.requestFrom((int)MPU_ADDR,2)!=2)return false;
  uint8_t hi=Wire.read(),lo=Wire.read();
  z=(int16_t)((uint16_t(hi)<<8)|lo);
  return true;
}
bool gyroInit(){
  Wire.begin();Wire.setClock(400000UL);delay(100);
  if(!gyroWrite(0x6B,0x00)||!gyroWrite(0x1B,0x00))return false;
  delay(100);
  int32_t sum=0;
  for(int i=0;i<400;i++){int16_t z;if(!gyroRead(z))return false;sum+=z;delay(3);}
  gyroBias=sum/400.0f;yawDeg=0;gyroRate=0;lastGyroUs=micros();gyroGood=true;
  return true;
}
void updateGyro(){
  if(!gyroGood)return;
  int16_t z;
  if(!gyroRead(z)){gyroGood=false;return;}
  uint32_t t=micros();float dt=(t-lastGyroUs)*1e-6f;lastGyroUs=t;
  float rate=YAW_SIGN*(z-gyroBias)/GYRO_LSB;
  if(dt>0 && dt<0.1f){yawDeg+=rate*dt;gyroRate+=(rate-gyroRate)*(dt/(0.055f+dt));}
  else gyroRate=rate;
}
void waitMs(unsigned long ms){unsigned long t=millis();while(millis()-t<ms){updateGyro();delay(2);}}

// ============================== 6. ULTRASONIC ==============================
float ping(uint8_t trig,uint8_t echo,unsigned long timeoutUs){
  digitalWrite(trig,LOW);delayMicroseconds(3);
  digitalWrite(trig,HIGH);delayMicroseconds(10);digitalWrite(trig,LOW);
  unsigned long us=pulseIn(echo,HIGH,timeoutUs);
  if(us==0)return -1.0f;
  float d=us*0.01715f;
  return d>1.0f?d:-1.0f;
}
float pingMedian(uint8_t trig,uint8_t echo){
  float a[3];uint8_t n=0;
  for(uint8_t k=0;k<3;k++){
    float d=ping(trig,echo,16000UL);
    if(d>0 && d<300.0f)a[n++]=d;
    waitMs(30);
  }
  if(n==0)return -1.0f;
  if(n==1)return a[0];
  if(n==2)return min(a[0],a[1]);
  if(a[0]>a[1]){float t=a[0];a[0]=a[1];a[1]=t;}
  if(a[1]>a[2]){float t=a[1];a[1]=a[2];a[2]=t;}
  if(a[0]>a[1]){float t=a[0];a[0]=a[1];a[1]=t;}
  return a[1];
}
float sideGapAtAxle(float d,bool left,float yawErr){
  if(d<=0)return d;
  const float a=constrain(yawErr,-20.0f,20.0f)*0.01745329f;
  const float s=(left?-1.0f:1.0f)*SIDE_SENSOR_FORWARD_CM*sinf(a);
  return (d+SENSOR_HALF_SPAN_CM)*cosf(a)+s-SENSOR_HALF_SPAN_CM;
}
// Lateral offset from the corridor centre line, + = right of centre.
bool lateralOffset(float l,float r,float limit,float &lat,float yawErr=0.0f){
  bool lw=l>0 && l<limit, rw=r>0 && r<limit;
  l=sideGapAtAxle(l,true,yawErr);r=sideGapAtAxle(r,false,yawErr);
  if(lw && rw){lat=(l-r)*0.5f;return true;}
  if(lw){lat=l-SIDE_CENTRE_CM;return true;}
  if(rw){lat=SIDE_CENTRE_CM-r;return true;}
  lat=0;return false;
}

// ============================== 7. IR ==============================
bool irBlackA(uint8_t i){return analogRead(IR_PINS[i])>=IR_A_BLACK[i];}
bool irWhiteA(uint8_t i){return analogRead(IR_PINS[i])<IR_A_BLACK[i];}
bool irWhiteB(uint8_t i){return analogRead(IR_PINS[i])<IR_B_WHITE_BELOW[i];}
uint8_t irWhiteCountB(){uint8_t n=0;for(uint8_t i=0;i<8;i++)if(irWhiteB(i))++n;return n;}
bool irOnFinishB(){ // 3 samples, 15 ms apart, mostly white
  for(uint8_t k=0;k<3;k++){if(irWhiteCountB()<IR_WHITE_NEEDED)return false;delay(15);}
  return true;
}
void printIR(){
  Serial.print(F("IR RAW (A:B/W  B:B/W):"));
  for(uint8_t i=0;i<8;i++){
    int v=analogRead(IR_PINS[i]);
    Serial.print(' ');Serial.print(v);Serial.print('(');
    Serial.print(v>=IR_A_BLACK[i]?'B':'W');Serial.print(v<IR_B_WHITE_BELOW[i]?'W':'B');Serial.print(')');
  }
  Serial.println();
}
// Line reading: each sensor scaled 0 (white) .. 1 (black) with its own calibration.
struct LineRead { bool found; int pos; uint8_t dark; bool d[8]; };
LineRead readLine(){
  LineRead lr;lr.found=false;lr.pos=0;lr.dark=0;
  long sw=0,sp=0;
  for(uint8_t i=0;i<8;i++){
    const int v=analogRead(IR_PINS[i]);
    float n=float(v-IR_LINE_WHITE[i])/float(IR_LINE_BLACK[i]-IR_LINE_WHITE[i]);
    n=constrain(n,0.0f,1.0f);
    lr.d[i]=n>=0.5f;
    if(lr.d[i])++lr.dark;
    if(n>0.25f){const int w=int(n*100.0f);sw+=w;sp+=long(w)*LINE_POS[i];}
  }
  lr.found=lr.dark>0 && sw>0;
  if(lr.found)lr.pos=int(sp/sw);
  return lr;
}

// ============================== 8. MAP ==============================
// Section A: 7x7 relative frame, start (3,3), heading 0 = the start heading. The 4x4
// can lie anywhere around the start; its extent is learnt from the visited cells.
// Section B: 9x9 frame, start = bottom-left corner (8,0), heading 0 = into the maze.
const uint8_t MAX_CELLS=81;
uint8_t ROWS=7,COLS=7,START_ROW=3,START_COL=3,START_ID=24,nCell=49;
bool secB=false;
const int8_t DR[4]={-1,0,1,0}, DC[4]={0,1,0,-1}; // N E S W
const char DIR_CH[5]="NESW";
uint8_t known[MAX_CELLS], wall[MAX_CELLS];     // bit d: edge d measured / is a wall
uint8_t info[MAX_CELLS];                       // bit0 visited, bit(4+d) edge d driven through
uint8_t openSeen[MAX_CELLS];                   // bit d: last reading on edge d was open (A exit search)
uint8_t rangeCm[MAX_CELLS][4];                 // A: last reading per edge, 255 = no echo
int goalRow=-1,goalCol=-1;                     // A: exit cell (marker). B: finish cell
int8_t exitDir=-1;                             // A: exit edge of the exit cell
bool proven=false;
uint8_t shortestLen=0, runCount=0, visitedCount=0;
int minR=3,maxR=3,minC=3,maxC=3;               // A: extent of the visited cells

uint8_t row=3,col=3,heading=0;
float gridYaw=0;            // gyro angle of the current grid heading
float alongCm=0;            // axle position ahead (+) / behind (-) the cell centre
uint16_t completedMoves=0;

void configureSection(bool b){
  secB=b;
  if(b){ROWS=9;COLS=9;START_ROW=8;START_COL=0;}
  else {ROWS=7;COLS=7;START_ROW=3;START_COL=3;}
  nCell=ROWS*COLS;START_ID=START_ROW*COLS+START_COL;
}
uint8_t idAt(int r,int c){return uint8_t(r*COLS+c);}
bool inFrame(int r,int c){return r>=0&&r<ROWS&&c>=0&&c<COLS;}
uint8_t goalId(){return idAt(goalRow,goalCol);}
bool visited(uint8_t id){return info[id]&1;}
bool extentFull(){return maxR-minR==3 && maxC-minC==3;}
bool isCorner(int r,int c){return (r==minR||r==maxR)&&(c==minC||c==maxC);}
// A: the physical maze is 4x4, so every cell must fit in a 4x4 box with the visited
// cells; the exit edge is on the outside of that box.
bool possibleCell(int r,int c){
  if(!inFrame(r,c))return false;
  if(secB)return true;
  if(exitDir>=0){
    if(exitDir==0&&(r<goalRow||r>goalRow+3))return false;
    if(exitDir==2&&(r>goalRow||r<goalRow-3))return false;
    if(exitDir==3&&(c<goalCol||c>goalCol+3))return false;
    if(exitDir==1&&(c>goalCol||c<goalCol-3))return false;
  }
  return max(maxR,r)-min(minR,r)<4 && max(maxC,c)-min(minC,c)<4;
}
void setEdge(int r,int c,uint8_t d,bool isWall){
  int nr=r+DR[d],nc=c+DC[d];
  if(!possibleCell(nr,nc))isWall=true;
  uint8_t id=idAt(r,c),b=1<<d;
  if(isWall && (info[id]&(0x10<<d))){
    Serial.print(F("MAP: ignore wall reading on a driven edge "));Serial.println(DIR_CH[d]);
    return;
  }
  known[id]|=b;
  if(isWall)wall[id]|=b; else wall[id]&=~b;
  if(!inFrame(nr,nc))return;
  uint8_t n=idAt(nr,nc),o=1<<((d+2)&3);
  known[n]|=o;
  if(isWall)wall[n]|=o; else wall[n]&=~o;
}
// A, exit edge not yet known: from the exit cell, an open edge to a cell that has not
// been visited may be the bridge exit. Do not drive through it until that is resolved.
bool blockedEdge(uint8_t id,uint8_t d){
  if(secB||exitDir>=0||goalRow<0)return false;
  const uint8_t m=goalId();
  const int r=id/COLS,c=id%COLS,nr=r+DR[d],nc=c+DC[d];
  int ar,ac;uint8_t dm;
  if(id==m){dm=d;ar=nr;ac=nc;}
  else if(inFrame(nr,nc) && idAt(nr,nc)==m){dm=(d+2)&3;ar=r;ac=c;}
  else return false;
  return (openSeen[m]&(1<<dm)) && possibleCell(ar,ac) && !visited(idAt(ar,ac));
}
bool edgeOpen(int r,int c,uint8_t d){
  uint8_t id=idAt(r,c),b=1<<d;
  return possibleCell(r+DR[d],c+DC[d]) && (known[id]&b) && !(wall[id]&b) && !blockedEdge(id,d);
}
void markVisited(uint8_t id){
  if(visited(id))return;
  info[id]|=1;++visitedCount;
  const int r=id/COLS,c=id%COLS;
  minR=min(minR,r);maxR=max(maxR,r);minC=min(minC,c);maxC=max(maxC,c);
}
void resetMap(){
  memset(known,0,sizeof(known));memset(wall,0,sizeof(wall));memset(info,0,sizeof(info));
  memset(openSeen,0,sizeof(openSeen));memset(rangeCm,0,sizeof(rangeCm));
  goalRow=goalCol=-1;exitDir=-1;proven=false;shortestLen=0;visitedCount=0;
  minR=maxR=START_ROW;minC=maxC=START_COL;
  if(secB)setEdge(START_ROW,START_COL,2,true); // B: entered from the bridge, never go back
}

// ---------- EEPROM: one record per section ----------
// [0]magic [1]version [2]proven [3]goalRow [4]goalCol [5]exitDir [6]length [7]runCount
// [8]rows [9]cols [10..] known|wall<<4, then info, then openSeen (one byte per cell), crc
const int EE_A=0, EE_B=512, DOUBLE_RESET_ADDR=4000;
const uint8_t EE_MAGIC_A=0xA4, EE_MAGIC_B=0xB9, EE_VERSION=1;
int eeBase(){return secB?EE_B:EE_A;}
uint8_t eeMagic(){return secB?EE_MAGIC_B:EE_MAGIC_A;}
int eeCrcAddr(){return eeBase()+10+3*nCell;}
uint8_t eeCrc(){
  uint8_t c=0;
  for(int a=eeBase()+1;a<eeCrcAddr();a++){c^=EEPROM.read(a);c=uint8_t((c<<1)|(c>>7));}
  return c;
}
void saveMap(){
  const int b=eeBase();
  EEPROM.update(b,0);
  EEPROM.update(b+1,EE_VERSION);EEPROM.update(b+2,proven?1:0);
  EEPROM.update(b+3,goalRow<0?255:goalRow);EEPROM.update(b+4,goalCol<0?255:goalCol);
  EEPROM.update(b+5,exitDir<0?255:exitDir);EEPROM.update(b+6,shortestLen);
  EEPROM.update(b+7,runCount);EEPROM.update(b+8,ROWS);EEPROM.update(b+9,COLS);
  for(uint8_t i=0;i<nCell;i++){
    EEPROM.update(b+10+i,uint8_t((known[i]&0x0F)|((wall[i]&0x0F)<<4)));
    EEPROM.update(b+10+nCell+i,info[i]);
    EEPROM.update(b+10+2*nCell+i,openSeen[i]);
  }
  EEPROM.update(eeCrcAddr(),eeCrc());
  EEPROM.update(b,eeMagic());
}
bool loadMap(){
  const int b=eeBase();
  if(EEPROM.read(b)!=eeMagic()||EEPROM.read(b+1)!=EE_VERSION||EEPROM.read(b+8)!=ROWS||
     EEPROM.read(b+9)!=COLS||EEPROM.read(eeCrcAddr())!=eeCrc())return false;
  resetMap();
  proven=EEPROM.read(b+2)==1;
  const uint8_t gr=EEPROM.read(b+3),gc=EEPROM.read(b+4),ed=EEPROM.read(b+5);
  if(gr<ROWS && gc<COLS){goalRow=gr;goalCol=gc;}
  exitDir=ed<4?int8_t(ed):-1;
  shortestLen=EEPROM.read(b+6);
  if(!secB)runCount=EEPROM.read(b+7);
  for(uint8_t i=0;i<nCell;i++){
    const uint8_t v=EEPROM.read(b+10+i);
    known[i]=v&0x0F;wall[i]=v>>4;openSeen[i]=EEPROM.read(b+10+2*nCell+i);
    const uint8_t inf=EEPROM.read(b+10+nCell+i);
    if(inf&1)markVisited(i);
    info[i]=inf;
  }
  return true;
}
void wipeMaps(){EEPROM.update(EE_A,0);EEPROM.update(EE_B,0);runCount=0;resetMap();}

// ============================== 9. FLOOD FILL ==============================
// Every target cell gets 0, the wave spreads through passable edges (1, 2, 3 ...).
// OPTIMISTIC: unknown edges count as open (lower bound). CONFIRMED: only edges measured
// open with both cells visited (a route the robot can really drive).
const uint8_t INF=255;
enum FloodMode : uint8_t {OPTIMISTIC, CONFIRMED};
uint8_t dist[MAX_CELLS], fromStart[MAX_CELLS], queueArr[MAX_CELLS];
bool target[MAX_CELLS];
bool blockStart=false;      // keep routes out of the start cell (re-entering START aborts)

bool passable(uint8_t id,uint8_t d,FloodMode mode,bool strictAtRobot){
  int r=id/COLS,c=id%COLS,nr=r+DR[d],nc=c+DC[d];
  if(!possibleCell(r,c)||!possibleCell(nr,nc))return false;
  uint8_t n=idAt(nr,nc),b=1<<d;
  if(blockStart && (id==START_ID||n==START_ID))return false;
  if(blockedEdge(id,d))return false;
  if(known[id]&b){
    if(wall[id]&b)return false;
    return mode==OPTIMISTIC || (visited(id)&&visited(n));
  }
  if(mode==CONFIRMED)return false;
  uint8_t robot=idAt(row,col);
  return !(strictAtRobot && (id==robot||n==robot));
}
void flood(FloodMode mode,bool strictAtRobot){
  memset(dist,INF,sizeof(dist));
  uint8_t h=0,t=0;
  for(uint8_t i=0;i<nCell;i++)if(target[i]){dist[i]=0;queueArr[t++]=i;}
  while(h<t){
    uint8_t id=queueArr[h++];
    for(uint8_t d=0;d<4;d++){
      if(!passable(id,d,mode,strictAtRobot))continue;
      uint8_t n=idAt(id/COLS+DR[d],id%COLS+DC[d]);
      if(dist[n]!=INF)continue;
      dist[n]=dist[id]+1;queueArr[t++]=n;
    }
  }
}
void floodFromCell(uint8_t id,FloodMode mode){
  memset(target,0,sizeof(target));target[id]=true;flood(mode,false);
}
// Exploration targets. Goal unknown: unvisited cells (A: unvisited corners first once the
// 4x4 extent is known, the exit is a corner tile). Goal known: only the unvisited cells on
// an optimistic shortest start->goal path (they could still make it shorter).
uint8_t chooseTargets(){
  uint8_t count=0,robot=idAt(row,col);
  memset(target,0,sizeof(target));
  if(goalRow<0){
    if(!secB && extentFull()){
      const int rr[2]={minR,maxR},cc[2]={minC,maxC};
      for(uint8_t i=0;i<2;i++)for(uint8_t j=0;j<2;j++){
        uint8_t id=idAt(rr[i],cc[j]);
        if(id!=robot && !visited(id)){target[id]=true;++count;}
      }
      if(count)return count;
    }
    for(uint8_t i=0;i<nCell;i++)
      if(i!=robot && !visited(i) && possibleCell(i/COLS,i%COLS)){target[i]=true;++count;}
    return count;
  }
  floodFromCell(START_ID,OPTIMISTIC);memcpy(fromStart,dist,sizeof(dist));
  floodFromCell(goalId(),OPTIMISTIC);
  uint8_t bound=dist[START_ID];
  memset(target,0,sizeof(target));
  if(bound==INF)return 0;
  for(uint8_t i=0;i<nCell;i++){
    if(i==robot||visited(i)||fromStart[i]==INF||dist[i]==INF)continue;
    if(fromStart[i]+dist[i]==bound){target[i]=true;++count;}
  }
  return count;
}
bool shortestProven(){
  if(goalRow<0 || (!secB && exitDir<0))return false;
  floodFromCell(goalId(),CONFIRMED);uint8_t hi=dist[START_ID];
  floodFromCell(goalId(),OPTIMISTIC);uint8_t lo=dist[START_ID];
  if(hi==INF)return false;
  if(hi!=lo && chooseTargets()!=0)return false;
  shortestLen=hi;
  return true;
}
// Next direction while exploring, -1 = nothing to explore. Tie-break: left, straight, right, back.
int exploreDirection(){
  if(!chooseTargets())return -1;
  uint8_t robot=idAt(row,col);
  blockStart=completedMoves>0 && robot!=START_ID;
  flood(OPTIMISTIC,true);
  if(dist[robot]==INF && blockStart){blockStart=false;flood(OPTIMISTIC,true);}
  blockStart=false;
  if(dist[robot]==INF||dist[robot]==0)return -1;
  const uint8_t order[4]={uint8_t((heading+3)&3),heading,uint8_t((heading+1)&3),uint8_t((heading+2)&3)};
  int best=-1;uint8_t bestDist=dist[robot];
  for(uint8_t k=0;k<4;k++){
    uint8_t d=order[k];
    if(!edgeOpen(row,col,d))continue;
    uint8_t n=idAt(row+DR[d],col+DC[d]);
    if(dist[n]<bestDist){bestDist=dist[n];best=d;}
  }
  return best;
}
// Confirmed distances to the goal, avoiding the start cell when the robot is not on it.
void floodRoute(){
  memset(target,0,sizeof(target));target[goalId()]=true;
  blockStart=idAt(row,col)!=START_ID;
  flood(CONFIRMED,false);
  if(dist[idAt(row,col)]==INF && blockStart){blockStart=false;flood(CONFIRMED,false);}
  blockStart=false;
}
void printRoute(){
  floodFromCell(goalId(),CONFIRMED);
  Serial.print(secB?F("9x9"):F("4x4"));Serial.print(F(" SHORTEST ROUTE ("));
  Serial.print(dist[START_ID]);Serial.print(F(" cells): "));
  int r=START_ROW,c=START_COL;
  for(uint8_t s=0;s<90 && dist[idAt(r,c)]!=0 && dist[idAt(r,c)]!=INF;s++){
    for(uint8_t d=0;d<4;d++){
      if(!passable(idAt(r,c),d,CONFIRMED,false))continue;
      if(dist[idAt(r+DR[d],c+DC[d])]==dist[idAt(r,c)]-1){Serial.print(DIR_CH[d]);r+=DR[d];c+=DC[d];break;}
    }
  }
  if(!secB && exitDir>=0){Serial.print(F(" + exit "));Serial.print(DIR_CH[exitDir]);}
  Serial.println();
}
void printMap(){
  int r0=0,r1=ROWS-1,c0=0,c1=COLS-1;
  if(!secB){r0=max(0,maxR-3);r1=min(ROWS-1,minR+3);c0=max(0,maxC-3);c1=min(COLS-1,minC+3);}
  Serial.print(secB?F("9x9"):F("4x4"));
  Serial.println(F(" MAP (S start, R robot, G goal, . visited, ? unknown edge):"));
  for(int r=r0;r<=r1;r++){
    for(int c=c0;c<=c1;c++){uint8_t i=idAt(r,c);Serial.print('+');Serial.print((known[i]&1)?((wall[i]&1)?F("---"):F("   ")):F("???"));}
    Serial.println('+');
    for(int c=c0;c<=c1;c++){
      uint8_t i=idAt(r,c);
      Serial.print((known[i]&8)?((wall[i]&8)?'|':' '):'?');
      if(r==row&&c==col)Serial.print(F(" R "));
      else if(i==START_ID)Serial.print(F(" S "));
      else if(r==goalRow&&c==goalCol)Serial.print(F(" G "));
      else Serial.print(visited(i)?F(" . "):F("   "));
    }
    uint8_t i=idAt(r,c1);Serial.println((known[i]&2)?((wall[i]&2)?'|':' '):'?');
  }
  for(int c=c0;c<=c1;c++){uint8_t i=idAt(r1,c);Serial.print('+');Serial.print((known[i]&4)?((wall[i]&4)?F("---"):F("   ")):F("???"));}
  Serial.println('+');
}

// ============================== 10. A EXIT MARKER ==============================
// The exit marker (white 3.5 / black 11.5 / white 3.5 cm) is the only place on the black
// 4x4 floor with a short white band. While driving, the centre sensors A3+A4 are watched:
// black -> white (1.5..6 cm) -> black = a band, and the cell under the band is the exit cell.
struct BandDetector { uint8_t st,deb; float wStart; };
BandDetector band={0,0,0};
bool bandWatch=false;                         // set while exploring A
void bandReset(){band.st=0;band.deb=0;band.wStart=0;}
void markerHit(int r,int c,float len){
  Serial.print(F("IR BAND len cm="));Serial.print(len,1);Serial.print(F(" in cell "));
  Serial.print(r-START_ROW);Serial.print(',');Serial.println(c-START_COL);
  if(!possibleCell(r,c))return;
  if(idAt(r,c)==START_ID){Serial.println(F("  (start cell: ignored)"));return;}
  if(goalRow<0){
    if(extentFull() && !isCorner(r,c)){Serial.println(F("  (not a corner of the 4x4: ignored)"));return;}
    goalRow=r;goalCol=c;
    Serial.print(F("EXIT MARKER FOUND: cell "));Serial.print(r-START_ROW);Serial.print(',');Serial.println(c-START_COL);
  }else if(r!=goalRow||c!=goalCol)Serial.println(F("  (exit cell already known: ignored)"));
}
// pos = IR position ahead of the centre of the cell where the move started (cm).
void bandSample(float pos){
  const bool w=irWhiteA(3)&&irWhiteA(4), b=irBlackA(3)&&irBlackA(4);
  if(band.st!=2){
    if(b){band.st=1;band.deb=0;}
    else if(w && band.st==1){if(++band.deb>=2){band.st=2;band.deb=0;band.wStart=pos;}}
    else band.deb=0;
  }else{
    if(b){
      if(++band.deb>=2){
        const float len=pos-band.wStart;band.st=1;band.deb=0;
        if(len>=BAND_MIN_CM && len<=BAND_MAX_CM){
          const float mid=band.wStart+len*0.5f;
          const int k=(int)floorf((mid+CELL_CM*0.5f)/CELL_CM);
          markerHit(row+k*DR[heading],col+k*DC[heading],len);
        }
      }
    }else band.deb=0;
  }
}
void setExit(uint8_t d,const __FlashStringHelper *why){
  exitDir=d;
  const uint8_t m=goalId();known[m]|=1<<d;wall[m]|=1<<d; // never drive through it in the maze
  Serial.print(F("EXIT EDGE: "));Serial.print(DIR_CH[d]);Serial.print(F(" of cell "));
  Serial.print(goalRow-START_ROW);Serial.print(',');Serial.print(goalCol-START_COL);
  Serial.print(F(" ("));Serial.print(why);Serial.println(')');
}
// Find the exit edge: an open edge of the exit cell that leads out of the 4x4.
// forced = nothing left to explore: take the candidate with the longest reading.
void resolveExit(bool forced){
  if(secB||exitDir>=0)return;
  if(goalRow>=0 && extentFull() && !isCorner(goalRow,goalCol)){
    Serial.println(F("EXIT MARKER cell is not a corner of the 4x4: discarded"));goalRow=goalCol=-1;
  }
  if(goalRow<0){
    if(!forced || !extentFull())return;
    // No marker seen: the 4x4 is closed except the bridge exit, so a unique open outer
    // edge of a visited corner cell is the exit.
    int fid=-1,fd=-1;uint8_t n=0;
    for(uint8_t i=0;i<nCell;i++){
      if(!visited(i)||!isCorner(i/COLS,i%COLS))continue;
      for(uint8_t d=0;d<4;d++)
        if((openSeen[i]&(1<<d)) && !possibleCell(i/COLS+DR[d],i%COLS+DC[d])){fid=i;fd=d;++n;}
    }
    if(n==1){goalRow=fid/COLS;goalCol=fid%COLS;setExit(fd,F("marker NOT seen: only open outer edge"));}
    return;
  }
  const uint8_t m=goalId();
  int outD=-1,anyD=-1,bestD=-1;uint8_t nOut=0,nAny=0,best=0;
  for(uint8_t d=0;d<4;d++){
    if(!(openSeen[m]&(1<<d)))continue;
    const int nr=goalRow+DR[d],nc=goalCol+DC[d];
    const bool outside=!possibleCell(nr,nc);
    if(!outside && visited(idAt(nr,nc)))continue;  // driven / visited neighbour: inside
    if(outside){outD=d;++nOut;}
    anyD=d;++nAny;
    if(bestD<0||rangeCm[m][d]>=best){bestD=d;best=rangeCm[m][d];}
  }
  if(nOut==1)setExit(outD,F("open edge outside the 4x4"));
  else if(nAny==1)setExit(anyD,F("only open edge to an unvisited cell"));
  else if(forced && bestD>=0)setExit(bestD,F("longest reading"));
}

// ============================== 11. MOTION ==============================
bool aborted=false;
bool serialAbort(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='x'||ch=='X'){haltMotors();aborted=true;Serial.println(F("ABORT (x)"));}
  }
  return aborted;
}
bool rotateTo(float targetYaw){
  unsigned long t0=millis(),settle=0;
  while(!serialAbort()){
    updateGyro();
    if(!gyroGood){haltMotors();return false;}
    float e=targetYaw-yawDeg;
    if(fabs(e)<TURN_TOL_DEG){
      haltMotors();
      if(!settle)settle=millis();
      if(millis()-settle>=TURN_SETTLE_MS)return true;
    }else{
      settle=0;
      int p=fabs(e)>TURN_SLOW_DEG?TURN_PWM:TURN_SLOW_PWM;
      if(e>0)drive(p,-p);else drive(-p,p);
    }
    if(millis()-t0>4000UL){haltMotors();Serial.println(F("TURN TIMEOUT"));return false;}
    delay(2);
  }
  haltMotors();return false;
}
void snapHeadingToGyro(){
  float g=90.0f*roundf(yawDeg/90.0f);
  gridYaw=g;heading=uint8_t((((int)lroundf(g/90.0f))%4+4)%4);
}
void fixHeading(){
  if(fabs(yawDeg-gridYaw)>HEADING_FIX_DEG){
    Serial.print(F("HEADING FIX deg="));Serial.println(yawDeg-gridYaw,1);
    if(!rotateTo(gridYaw))snapHeadingToGyro();
  }
}
float driveShort(float cm,float holdYaw){
  if(fabs(cm)<0.3f)return 0;
  const int sgn=cm>0?1:-1;const float goal=fabs(cm);
  uint32_t l0,r0;takeTicks(l0,r0);
  unsigned long t0=millis();
  while(millis()-t0<2000UL && !serialAbort()){
    updateGyro();
    if(travelledCm(l0,r0)>=goal)break;
    if(sgn>0){float f=ping(FRONT_TRIG,FRONT_ECHO,3000UL);if(f>0 && f<FRONT_CENTRE_CM-0.5f)break;}
    int t=constrain((int)roundf(HEAD_KP*(holdYaw-yawDeg)),-10,10);
    drive(sgn*SHIFT_PWM+t,sgn*SHIFT_PWM-t);
    delay(5);
  }
  haltMotors();waitMs(80);
  return travelledCm(l0,r0);
}
void shiftAlong(float cm){alongCm+=(cm>0?1.0f:-1.0f)*driveShort(cm,gridYaw);}
// Sideways correction while stopped: turn 30 deg toward the centre line, drive the
// diagonal, turn back. No reverse; the robot ends further ahead (alongCm grows).
bool fixLateral(float lat,float front){
  if(fabs(lat)<LAT_FIX_CM)return false;
  const float a=LAT_FIX_DEG*0.01745329f;
  const float diag=fabs(lat)/sinf(a), gain=diag*cosf(a);
  if(front>0 && front-gain<FRONT_CENTRE_CM+3.0f){Serial.println(F("SIDE FIX skipped: no room ahead"));return false;}
  Serial.print(F("SIDE FIX: off centre cm="));Serial.println(lat,1);
  const float toward=gridYaw+(lat>0?-LAT_FIX_DEG:LAT_FIX_DEG);
  if(!rotateTo(toward)){rotateTo(gridYaw);return true;}
  const float moved=driveShort(diag,toward);
  rotateTo(gridYaw);
  alongCm+=moved*cosf(a);
  return true;
}
float measureLateral(){
  float l=pingMedian(LEFT_TRIG,LEFT_ECHO),r=pingMedian(RIGHT_TRIG,RIGHT_ECHO),lat;
  lateralOffset(l,r,12.0f,lat,yawDeg-gridYaw);
  return lat;
}
bool turnTo(uint8_t newHeading,float lat){
  uint8_t diff=(newHeading-heading)&3;
  if(diff==0)return true;
  if(fabs(alongCm)>ALONG_FIX_CM){
    Serial.print(F("CENTRE BEFORE TURN cm="));Serial.println(-alongCm,1);
    shiftAlong(-alongCm);
  }
  float delta=diff==1?90.0f:diff==3?-90.0f:180.0f;
  Serial.print(F("TURN "));Serial.print(DIR_CH[heading]);Serial.print(F("->"));Serial.println(DIR_CH[newHeading]);
  gridYaw+=delta;
  bool ok=rotateTo(gridYaw);
  if(!ok){snapHeadingToGyro();rotateTo(gridYaw);}
  else heading=newHeading;
  if(diff==1)alongCm=lat; else if(diff==3)alongCm=-lat; else alongCm=-alongCm;
  return ok && heading==newHeading;
}
// Drive up to n cells straight. Returns the number of cells advanced.
// frontHint: a fresh front reading (cm, -1 = no echo) or -2 to measure here.
bool lastMoveFault=false, lastMoveContact=false;
uint8_t moveForward(uint8_t n,int maxPwm,float frontHint){
  haltMotors();lastMoveFault=false;lastMoveContact=false;
  float f0=frontHint<-1.5f?pingMedian(FRONT_TRIG,FRONT_ECHO):frontHint;
  const float nominal=n*CELL_CM-alongCm;
  float encTarget=nominal;
  if(f0>0 && fabs((f0-FRONT_CENTRE_CM)-nominal)<=FRONT_PRIORITY_CM){
    encTarget=f0-FRONT_CENTRE_CM+2.0f;
    Serial.print(F("MOVE front wall at cm="));Serial.println(f0,1);
  }
  if(encTarget<1.0f)return 0;
  Serial.print(F("MOVE cells="));Serial.print(n);Serial.print(F(" cm="));Serial.println(encTarget,1);
  const float along0=alongCm;
  bandReset();
  uint32_t l0,r0;takeTicks(l0,r0);
  uint32_t pl=l0,pr=r0;
  const unsigned long t0=millis();
  unsigned long movedL=t0,movedR=t0,lastPing=0,lastRamp=t0,tF=t0,tL=0,tR=0;
  float fNow=f0,lNow=-1,rNow=-1,base=START_PWM;
  uint8_t slot=0,closeCount=0,reason=0; // 1 stall, 2 timeout, 3 gyro, 4 abort, 5 wall contact
  uint8_t contactL=0,contactR=0;
  float latEst=0,latAge=1000.0f,lastProg=0;
  while(true){
    if(serialAbort()){reason=4;break;}
    updateGyro();
    if(!gyroGood){reason=3;break;}
    const unsigned long now=millis();
    uint32_t l,r;takeTicks(l,r);
    const float prog=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
    if(bandWatch)bandSample(along0+prog+IR_TO_AXLE_CM);
    if(prog>=encTarget)break;
    const float yawErr=yawDeg-gridYaw;
    latEst+=sinf(yawErr*0.01745329f)*(prog-lastProg);latAge+=prog-lastProg;lastProg=prog;
    if(l!=pl){pl=l;movedL=now;}
    if(r!=pr){pr=r;movedR=now;}
    if(now-movedL>STALL_MS||now-movedR>STALL_MS){reason=1;break;}
    if(now-t0>CELL_TIME_MS*n+2000UL){reason=2;break;}
    if(fabs(yawErr)>CONTACT_YAW_DEG){reason=5;break;}
    bool freshSide=false;
    if(now-lastPing>=15UL){
      lastPing=now;
      if(slot%2==0){
        float d=ping(FRONT_TRIG,FRONT_ECHO,6000UL);
        fNow=d;tF=now;
        if(d>0 && d<=FRONT_CENTRE_CM+FRONT_STOP_EXTRA_CM)++closeCount; else closeCount=0;
        if(closeCount>=2 || (d>0 && d<FRONT_SAFETY_CM))break;
      }else if(slot==1){
        lNow=ping(LEFT_TRIG,LEFT_ECHO,3000UL);tL=now;freshSide=true;
        contactL=(lNow>0 && lNow<SIDE_CONTACT_CM)?contactL+1:0;
      }else{
        rNow=ping(RIGHT_TRIG,RIGHT_ECHO,3000UL);tR=now;freshSide=true;
        contactR=(rNow>0 && rNow<SIDE_CONTACT_CM)?contactR+1:0;
      }
      slot=(slot+1)&3;
      if(contactL>=2||contactR>=2){reason=5;break;}
    }
    float remaining=encTarget-prog;
    float yawOffset=0,lat;
    float l1=(now-tL<200UL)?lNow:-1, r1=(now-tR<200UL)?rNow:-1;
    if(freshSide && lateralOffset(l1,r1,SIDE_FOLLOW_CM,lat,yawErr)){latEst=lat;latAge=0;}
    if(latAge<LAT_HOLD_CM){
      yawOffset=-constrain(LAT_KP_DEG_PER_CM*latEst,-LAT_MAX_DEG,LAT_MAX_DEG);
      if(remaining<6.0f)yawOffset*=max(0.3f,remaining/6.0f);
    }
    const bool dangerL=l1>0 && l1<SIDE_DANGER_CM, dangerR=r1>0 && r1<SIDE_DANGER_CM;
    if(dangerL!=dangerR)yawOffset=dangerL?LAT_MAX_DEG:-LAT_MAX_DEG;
    if(fNow>0 && now-tF<150UL)remaining=min(remaining,fNow-FRONT_CENTRE_CM);
    float want=min((float)maxPwm,MIN_PWM+DECEL_PWM_PER_CM*max(0.0f,remaining));
    if(fabs(yawDeg-gridYaw)>8.0f)want=min(want,80.0f);
    if(dangerL||dangerR)want=min(want,(float)DANGER_PWM);
    float dt=(now-lastRamp)*0.001f;lastRamp=now;
    base=(want>base)?min(want,base+RAMP_PWM_PER_S*dt):want;
    float trim=HEAD_KP*(gridYaw+yawOffset-yawDeg)-HEAD_KD*gyroRate;
    trim=constrain(trim,-(float)TRIM_MAX,(float)TRIM_MAX);
    drive(constrain((int)roundf(base+trim),0,255),constrain((int)roundf(base-trim),0,255));
    delay(2);
  }
  haltMotors();waitMs(100);
  const float prog=travelledCm(l0,r0);
  if(reason){
    lastMoveFault=true;
    lastMoveContact=(reason==1||reason==5);
    Serial.print(F("MOVE FAULT: "));
    Serial.print(reason==1?F("encoder stall"):reason==2?F("timeout"):reason==3?F("gyro"):reason==4?F("abort"):F("wall contact"));
    Serial.print(F(" L/R="));Serial.print(lNow,1);Serial.print('/');Serial.print(rNow,1);
    Serial.print(F(" yawErr="));Serial.println(yawDeg-gridYaw,1);
  }
  const float total=alongCm+prog;
  int moved=(int)floorf((total+CELL_CM*0.5f)/CELL_CM);
  moved=constrain(moved,0,(int)n);
  alongCm=total-moved*CELL_CM;
  float f=pingMedian(FRONT_TRIG,FRONT_ECHO);
  if(f>0 && f<FRONT_WALL_CM){
    float a=FRONT_CENTRE_CM-f;
    if(fabs(a-alongCm)<=FRONT_PRIORITY_CM)alongCm=a;
  }
  alongCm=constrain(alongCm,-10.0f,10.0f);
  Serial.print(F("MOVE END cm="));Serial.print(prog,1);Serial.print(F(" cells="));Serial.print(moved);
  Serial.print(F(" offset cm="));Serial.println(alongCm,1);
  return (uint8_t)moved;
}
void advanceCells(uint8_t m){
  for(uint8_t k=0;k<m;k++){
    setEdge(row,col,heading,false);
    info[idAt(row,col)]|=0x10<<heading;
    row+=DR[heading];col+=DC[heading];
    info[idAt(row,col)]|=0x10<<((heading+2)&3);
    ++completedMoves;
  }
}

// ============================== 12. STATES ==============================
enum State : uint8_t {ST_A_EXPLORE, ST_A_ROUTE, ST_LINE, ST_B_EXPLORE, ST_B_ROUTE, ST_DONE, ST_STOPPED};
State state=ST_STOPPED;
uint8_t failCount=0;
unsigned long runStartMs=0;
float scanFront=-1,scanLat=0;
float secs(){return (millis()-runStartMs)/1000.0f;}

void stopRun(const __FlashStringHelper *why){
  haltMotors();state=ST_STOPPED;bandWatch=false;
  Serial.print(F("STOPPED: "));Serial.println(why);
  printIR();printMap();
}
void recordEdge(uint8_t d,float cm,float thr){
  const uint8_t id=idAt(row,col),b=1<<d;
  const bool isWall=cm>0 && cm<thr;
  if(isWall)openSeen[id]&=~b; else openSeen[id]|=b;
  rangeCm[id][d]=cm<=0?255:uint8_t(min(254.0f,cm));
  setEdge(row,col,d,isWall);
}
// Stationary scan of the current cell: walls, position and (B) the finish tile.
void scanCell(){
  haltMotors();waitMs(40);
  fixHeading();
  const float f=pingMedian(FRONT_TRIG,FRONT_ECHO);
  const float l=pingMedian(LEFT_TRIG,LEFT_ECHO);
  const float r=pingMedian(RIGHT_TRIG,RIGHT_ECHO);
  const uint8_t id=idAt(row,col);
  markVisited(id);                                   // extent first: outside cells become walls
  recordEdge(heading,f,FRONT_WALL_CM);
  recordEdge((heading+3)&3,l,SIDE_WALL_CM);
  recordEdge((heading+1)&3,r,SIDE_WALL_CM);
  if(f>0 && f<FRONT_WALL_CM)alongCm=constrain(FRONT_CENTRE_CM-f,-10.0f,10.0f);
  lateralOffset(l,r,12.0f,scanLat);
  scanFront=f;
  if(secB && goalRow<0 && id!=START_ID && irOnFinishB()){
    goalRow=row;goalCol=col;
    Serial.print(F("9x9 FINISH FOUND at "));Serial.print(row-START_ROW);Serial.print(',');Serial.println(col-START_COL);
    printIR();
  }
  Serial.print(secB?F("B CELL "):F("A CELL "));Serial.print(row-START_ROW);Serial.print(',');Serial.print(col-START_COL);
  Serial.print(F(" facing "));Serial.print(DIR_CH[heading]);
  Serial.print(F(" F/L/R="));Serial.print(f,1);Serial.print('/');Serial.print(l,1);Serial.print('/');Serial.print(r,1);
  Serial.print(F(" visited="));Serial.print(visitedCount);Serial.print(F(" t="));Serial.println(secs(),1);
}
void recoverFromContact(){
  Serial.print(F("WALL CONTACT RECOVERY: back cm="));Serial.println(RECOVER_BACK_CM,1);
  const float a=(yawDeg-gridYaw)*0.01745329f;
  alongCm-=driveShort(-RECOVER_BACK_CM,yawDeg)*cosf(a);
  if(alongCm<-CELL_CM*0.5f){row-=DR[heading];col-=DC[heading];alongCm+=CELL_CM;}
  if(!rotateTo(gridYaw))snapHeadingToGyro();
  fixLateral(measureLateral(),pingMedian(FRONT_TRIG,FRONT_ECHO));
}
void handleMoveResult(uint8_t m){
  advanceCells(m);
  if(lastMoveContact && !aborted)recoverFromContact();
  if(m>0 && !lastMoveContact){failCount=0;return;}
  if(++failCount>=MAX_FAILS){stopRun(F("too many failed moves"));return;}
  if(lastMoveFault && !lastMoveContact)shiftAlong(-1.5f);
}
// An edge of the robot's cell that was never measured (A: behind the start) -> face it.
int unknownEdgeHere(){
  const uint8_t id=idAt(row,col);
  for(uint8_t k=1;k<4;k++){
    const uint8_t d=(heading+k)&3;
    if(!(known[id]&(1<<d)) && possibleCell(row+DR[d],col+DC[d]))return d;
  }
  return -1;
}
void sectionDone(){
  proven=true;saveMap();
  Serial.print(secB?F("9x9"):F("4x4"));Serial.print(F(" SHORTEST PATH PROVEN AND SAVED, t s="));Serial.println(secs(),1);
  printRoute();printMap();
}
void exploreStep(){
  bandWatch=!secB;
  scanCell();
  if(aborted){stopRun(F("abort"));return;}
  resolveExit(false);
  if(shortestProven()){
    bandWatch=false;sectionDone();
    if(!secB){Serial.println(F("4x4: drive to the exit cell"));state=ST_A_ROUTE;failCount=0;}
    else{
      haltMotors();state=ST_DONE;digitalWrite(LED_PIN,HIGH);
      Serial.print(F("RUN 1 DONE (A + line + B explored), total s="));Serial.println(secs(),1);
      Serial.println(F("Put the robot back on the 4x4 start (same heading) and press RESET once for run 2."));
    }
    return;
  }
  saveMap();
  int d=exploreDirection();
  if(d<0){
    const int u=unknownEdgeHere();
    if(u>=0){Serial.println(F("UNKNOWN EDGE HERE: face it and scan"));turnTo((uint8_t)u,scanLat);return;}
    if(!secB && exitDir<0){
      resolveExit(true);
      if(exitDir>=0)return;
    }
    stopRun(goalRow<0?(secB?F("whole 9x9 explored, finish not found (check IR)"):F("4x4 explored, exit not found (check IR)"))
                     :F("no route to the goal"));
    return;
  }
  float front=scanFront;
  if(d!=heading){
    if(!turnTo((uint8_t)d,scanLat)){if(aborted)stopRun(F("abort"));return;}
    front=pingMedian(FRONT_TRIG,FRONT_ECHO);
    if(front>0 && front<FRONT_WALL_CM){
      Serial.println(F("AFTER TURN: wall ahead, rescan"));
      setEdge(row,col,heading,true);alongCm=constrain(FRONT_CENTRE_CM-front,-10.0f,10.0f);return;
    }
    if(fixLateral(measureLateral(),front))front=-2.0f;
  }else if(fixLateral(scanLat,scanFront))front=-2.0f;
  handleMoveResult(moveForward(1,EXPLORE_PWM,front));
  if(aborted)stopRun(F("abort"));
}

// ============================== 13. LINE (A exit -> bridge -> 9x9 start) ==============================
bool leaveA();
bool followLineToB(uint32_t &edgeL,uint32_t &edgeR);
bool enterB(uint32_t edgeL,uint32_t edgeR);
void startB(float along);

// Drive along the saved / proven route to the goal (A: exit cell, B: finish).
void routeStep(){
  if(row==goalRow && col==goalCol){
    if(!secB){
      if(leaveA())state=ST_LINE; else stopRun(F("could not face the 4x4 exit"));
    }else{
      haltMotors();state=ST_DONE;digitalWrite(LED_PIN,HIGH);
      Serial.print(F("RUN "));Serial.print(runCount+1);Serial.print(F(" 9x9 FINISH REACHED, total s="));Serial.println(secs(),2);
      if(!irOnFinishB())Serial.println(F("(IR does not see white here - check the position)"));
      printIR();
    }
    return;
  }
  fixHeading();
  floodRoute();
  const uint8_t here=idAt(row,col);
  if(dist[here]==INF){stopRun(F("robot is off the saved route"));return;}
  int d=-1;
  for(uint8_t k=0;k<4;k++){
    uint8_t c=(heading+k)&3;
    if(passable(here,c,CONFIRMED,false) && dist[idAt(row+DR[c],col+DC[c])]==dist[here]-1){d=c;break;}
  }
  if(d<0){stopRun(F("no next step on the saved route"));return;}
  uint8_t n=0;int r=row,c=col;
  while(n<8 && passable(idAt(r,c),d,CONFIRMED,false) && dist[idAt(r+DR[d],c+DC[d])]==dist[idAt(r,c)]-1){
    r+=DR[d];c+=DC[d];++n;
  }
  if(d!=heading){
    float l=pingMedian(LEFT_TRIG,LEFT_ECHO),rr=pingMedian(RIGHT_TRIG,RIGHT_ECHO),lat;
    lateralOffset(l,rr,12.0f,lat);
    if(!turnTo((uint8_t)d,lat)){if(aborted)stopRun(F("abort"));return;}
  }
  fixLateral(measureLateral(),pingMedian(FRONT_TRIG,FRONT_ECHO));
  handleMoveResult(moveForward(n,REPLAY_PWM,-2.0f));
  if(aborted)stopRun(F("abort"));
}
// At the exit cell: face the exit edge, straight on the grid heading.
bool leaveA(){
  haltMotors();
  Serial.print(F("4x4 EXIT CELL REACHED, t s="));Serial.println(secs(),1);
  float lat=measureLateral();
  if(heading!=(uint8_t)exitDir && !turnTo((uint8_t)exitDir,lat))return false;
  fixHeading();
  Serial.println(F("4x4 EXIT: facing out (IR should be on the black box of the marker)"));
  printIR();
  return true;
}
// Drive straight out of the exit cell until the bridge line is under the array.
// The search starts only once the IR is past the exit tile edge (not the marker box).
bool exitDrive(){
  const float minTravel=max(1.0f,CELL_CM*0.5f-(alongCm+IR_TO_AXLE_CM)+1.0f);
  Serial.print(F("A -> LINE: drive out, line search after cm="));Serial.println(minTravel,1);
  uint32_t l0,r0;takeTicks(l0,r0);
  const unsigned long t0=millis();
  uint8_t stable=0;bool sawWhite=false;
  while(!serialAbort()){
    updateGyro();if(!gyroGood)return false;
    const float cm=travelledCm(l0,r0);
    if(cm>=ENTRY_MAX_CM||millis()-t0>ENTRY_TIMEOUT_MS){haltMotors();Serial.print(F("LINE ACQUIRE failed at cm="));Serial.println(cm,1);printIR();return false;}
    if(irWhiteA(3)&&irWhiteA(4))sawWhite=true;      // far white band of the exit marker
    const LineRead lr=readLine();
    if(cm>=minTravel && lr.found && lr.dark>=1 && lr.dark<=5){
      if(++stable>=3){
        Serial.print(F("LINE ACQUIRED at cm="));Serial.print(cm,1);
        Serial.println(sawWhite?F(" (exit marker white band seen)"):F(" (WARNING: marker white band not seen)"));
        return true;
      }
    }else stable=0;
    const int t=constrain((int)roundf(HEAD_KP*(gridYaw-yawDeg)-HEAD_KD*gyroRate),-8,8);
    drive(ENTRY_PWM+t,ENTRY_PWM-t);
    delay(4);
  }
  haltMotors();return false;
}
// Line follower: per-sensor scaled readings -> weighted line position, PD steering with
// filtered derivative and gyro damping, speed lowered with the line error, pivot at
// sharp corners (gyro limited), timed search when the line is lost.
// Steering signs as on the tested robot: line toward A0 -> turn clockwise (A0 is on the right).
// Returns true when the black 9x9 board is under the array (edgeL/R = encoder counts at its edge).
bool followLineToB(uint32_t &edgeL,uint32_t &edgeR){
  enum Mode : uint8_t {NORMAL, SHARP, SEARCH};
  Mode mode=NORMAL;
  int lastErr=0,sharpDir=0,lastDir=0;     // dir +1 = line on the A0 side (turn clockwise)
  float dFilt=0,base=LINE_CURVE_PWM,axisAvg=0,turnYaw0=0;
  int lineAxis=1000;
  uint8_t blackSamples=0,frontClose=0,sharpVotes=0;
  unsigned long modeStart=0,lastPing=0,lostSince=0,tLoop=micros();
  uint32_t l0,r0;takeTicks(l0,r0);
  Serial.println(F("LINE FOLLOW: start"));
  while(!serialAbort()){
    while(micros()-tLoop<LINE_PERIOD_US){}
    tLoop=micros();
    updateGyro();if(!gyroGood){haltMotors();Serial.println(F("LINE STOP: gyro"));return false;}
    const unsigned long now=millis();
    if(now-lastPing>=30UL){
      lastPing=now;
      const float f=ping(FRONT_TRIG,FRONT_ECHO,3000UL);
      frontClose=(f>0 && f<LINE_FRONT_STOP_CM)?frontClose+1:0;
      if(frontClose>=LINE_FRONT_CLOSE){haltMotors();Serial.print(F("LINE STOP: front close cm="));Serial.println(f,1);return false;}
    }
    const LineRead lr=readLine();
    const int err=lr.pos;
    uint32_t l,r;takeTicks(l,r);
    const float lineCm=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
    // ---- 9x9 board: nearly the whole array black while driving straight along a grid axis
    const float axisErr=yawDeg-90.0f*roundf(yawDeg/90.0f);
    if(mode==NORMAL && lineCm>=B_MIN_LINE_CM && lr.dark>=B_BLACK_SENSORS &&
       fabs(axisErr)<=B_MAX_AXIS_DEG && fabs(gyroRate)<=B_MAX_RATE_DPS){
      if(blackSamples==0){edgeL=l;edgeR=r;}
      if(blackSamples<255)++blackSamples;
      const float blackCm=((l-edgeL)/LEFT_TICKS_PER_CM+(r-edgeR)/RIGHT_TICKS_PER_CM)*0.5f;
      if(blackSamples>=B_BLACK_SAMPLES && blackCm>=B_BLACK_CM){
        haltMotors();
        // North of the 9x9 = the averaged direction of the straight line just followed.
        const float north=(lineAxis!=1000)?lineAxis*90.0f+axisAvg:90.0f*roundf(yawDeg/90.0f);
        yawDeg-=north;
        Serial.print(F("9x9 BOARD DETECTED after line cm="));Serial.print(lineCm,1);
        Serial.print(F(", yaw reset by deg="));Serial.println(north,2);
        printIR();
        return true;
      }
    }else blackSamples=0;
    // ---- direction of the line (for the 9x9 north): average on calm, straight sections
    if(mode==NORMAL && lr.found && abs(err)<600 && fabs(gyroRate)<15.0f){
      const int ax=(int)lroundf(yawDeg/90.0f);
      if(ax!=lineAxis){lineAxis=ax;axisAvg=yawDeg-ax*90.0f;}
      else axisAvg+=0.02f*((yawDeg-ax*90.0f)-axisAvg);
    }
    if(lr.found){
      if(err<-300)lastDir=1; else if(err>300)lastDir=-1;
    }
    // ---- sharp corner / lost line
    if(mode==NORMAL){
      if(!lr.found){
        mode=SEARCH;modeStart=now;lostSince=now;turnYaw0=yawDeg;
        Serial.println(F("LINE LOST: search"));
      }else if(lr.dark<6){
        const bool a0=lr.d[0]||lr.d[1], a7=lr.d[6]||lr.d[7];
        int s=0;
        if(a0 && (err<-SHARP_TRIGGER || (lr.d[0]&&lr.d[1]&&!a7)))s=1;
        else if(a7 && (err>SHARP_TRIGGER || (lr.d[6]&&lr.d[7]&&!a0)))s=-1;
        if(s!=0 && s==sharpDir){if(++sharpVotes>=2){mode=SHARP;modeStart=now;turnYaw0=yawDeg;
          Serial.println(s>0?F("SHARP CORNER (A0 side)"):F("SHARP CORNER (A7 side)"));}}
        else {sharpDir=s;sharpVotes=s?1:0;}
      }
    }
    if(mode==SHARP){
      const bool centred=lr.found && (lr.d[3]||lr.d[4]) && !lr.d[0] && !lr.d[7] && abs(err)<SHARP_EXIT;
      if((now-modeStart>=SHARP_MIN_MS && centred) || now-modeStart>SHARP_MAX_MS || fabs(yawDeg-turnYaw0)>SHARP_MAX_DEG){
        mode=lr.found?NORMAL:SEARCH;lastErr=err;dFilt=0;sharpVotes=0;sharpDir=0;
        if(mode==SEARCH){lostSince=now;turnYaw0=yawDeg;}
      }else{
        if(sharpDir>0)drive(SHARP_OUTER_PWM,-SHARP_INNER_REV); else drive(-SHARP_INNER_REV,SHARP_OUTER_PWM);
        continue;
      }
    }
    if(mode==SEARCH){
      if(lr.found){mode=NORMAL;lastErr=err;dFilt=0;Serial.println(F("LINE FOUND again"));}
      else{
        if(now-lostSince>LINE_LOST_MS){haltMotors();Serial.println(F("LINE STOP: line lost"));printIR();return false;}
        if(lastDir>0)drive(SEARCH_OUTER_PWM,-SEARCH_INNER_REV);
        else if(lastDir<0)drive(-SEARCH_INNER_REV,SEARCH_OUTER_PWM);
        else drive(30,30);
        continue;
      }
    }
    // ---- NORMAL: PD steering
    const float de=float(err-lastErr);lastErr=err;
    dFilt=0.6f*dFilt+0.4f*de;
    float corr=-(LINE_KP*err+LINE_KD*dFilt)-LINE_GYRO_KD*gyroRate;
    const float e=min(1.0f,abs(err)/1500.0f);
    const float want=LINE_BASE_PWM-(LINE_BASE_PWM-LINE_CURVE_PWM)*e;
    base=(want>base)?min(want,base+0.5f):want;          // gentle speed-up, immediate slow-down
    int ls=constrain((int)roundf(base+corr),0,LINE_MAX_PWM);
    int rs=constrain((int)roundf(base-corr),0,LINE_MAX_PWM);
    if(ls>0&&ls<LINE_MIN_PWM)ls=LINE_MIN_PWM;
    if(rs>0&&rs<LINE_MIN_PWM)rs=LINE_MIN_PWM;
    drive(ls,rs);
  }
  haltMotors();return false;
}
// On the 9x9 board, heading 0 = along the line. The start tile has the same marker
// as the 4x4 exit: white 3.5 / black 11.5 / white 3.5 cm. Track the centre sensors
// (Section B thresholds) and stop with the axle at the marker centre.
bool enterB(uint32_t edgeL,uint32_t edgeR){
  gridYaw=0;heading=0;
  const unsigned long t0=millis();
  uint8_t st=0,deb=0,frontClose=0,bands=0;   // st: 0 black, 1 white band
  float wStart=0,lastBandStart=-100,lastBandEnd=-100;
  unsigned long lastPing=0;
  float boxStart=-100;
  Serial.println(F("9x9 ENTRY: looking for the start marker"));
  while(!serialAbort()){
    updateGyro();if(!gyroGood){haltMotors();return false;}
    const float cm=travelledCm(edgeL,edgeR);   // IR travel since the board edge
    if(millis()-t0>B_ENTRY_TIMEOUT_MS||cm>B_MARKER_MAX_CM){
      haltMotors();Serial.print(F("9x9 ENTRY: start marker not found, cm="));Serial.println(cm,1);printIR();return false;
    }
    if(millis()-lastPing>=30UL){
      lastPing=millis();
      const float f=ping(FRONT_TRIG,FRONT_ECHO,3000UL);
      frontClose=(f>0 && f<FRONT_CENTRE_CM)?frontClose+1:0;
      if(frontClose>=3){
        haltMotors();Serial.print(F("9x9 ENTRY: wall ahead cm="));Serial.println(f,1);
        startB(FRONT_CENTRE_CM-f);return true;
      }
    }
    const bool w=irWhiteB(3)&&irWhiteB(4), b=!irWhiteB(3)&&!irWhiteB(4);
    if(st==0){
      if(w){if(++deb>=2){st=1;deb=0;wStart=cm;}}else deb=0;
      // One band seen and then long black: it was the far band (box before it was missed).
      if(bands>=1 && cm-lastBandEnd>MARKER_MAX_BLACK_CM){
        haltMotors();const float centre=lastBandStart-MARKER_BOX_CM*0.5f;
        Serial.println(F("9x9 START MARKER: far band only"));
        startB(travelledCm(edgeL,edgeR)-centre-IR_TO_AXLE_CM);return true;
      }
    }else{
      // Far band: white held for MARKER_MIN_WHITE_CM after a box of the right length.
      if(w && cm-wStart>=MARKER_MIN_WHITE_CM && boxStart>-50){
        const float boxLen=wStart-boxStart;
        if(boxLen>=MARKER_MIN_BLACK_CM && boxLen<=MARKER_MAX_BLACK_CM){
          haltMotors();waitMs(120);
          const float centre=(boxStart+wStart)*0.5f;
          Serial.print(F("9x9 START MARKER: black box cm="));Serial.println(boxLen,1);
          startB(travelledCm(edgeL,edgeR)-centre-IR_TO_AXLE_CM);return true;
        }
      }
      if(b){if(++deb>=2){                       // band ended
        st=0;deb=0;++bands;lastBandStart=wStart;lastBandEnd=cm;boxStart=cm;
        Serial.print(F("9x9 START MARKER: white band at cm="));Serial.println(wStart,1);
      }}else deb=0;
    }
    const int t=constrain((int)roundf(HEAD_KP*(0.0f-yawDeg)-HEAD_KD*gyroRate),-8,8);
    drive(ENTRY_PWM+t,ENTRY_PWM-t);
    delay(4);
  }
  haltMotors();return false;
}
void lineStage(){
  Serial.print(F("LINE STAGE, t s="));Serial.println(secs(),1);
  uint32_t edgeL=0,edgeR=0;
  if(!exitDrive()){stopRun(F("bridge line not found after the 4x4 exit"));return;}
  if(!followLineToB(edgeL,edgeR)){stopRun(F("line following stopped"));return;}
  if(!enterB(edgeL,edgeR)){stopRun(F("9x9 start marker not found"));return;}
}
// Switch to Section B. along = axle position relative to the start cell centre.
void startB(float along){
  haltMotors();
  configureSection(true);
  resetMap();
  const bool have=loadMap();
  row=START_ROW;col=START_COL;heading=0;gridYaw=0;completedMoves=0;failCount=0;
  alongCm=constrain(along,-10.0f,10.0f);
  Serial.print(F("9x9 START: axle offset cm="));Serial.print(alongCm,1);Serial.print(F(" t s="));Serial.println(secs(),1);
  fixHeading();
  if(have && proven && goalRow>=0){state=ST_B_ROUTE;Serial.println(F("9x9: drive the saved shortest path"));printRoute();}
  else{state=ST_B_EXPLORE;Serial.println(have?F("9x9: continue exploring (partial map)"):F("9x9: explore"));}
}

// ============================== 14. RESET BUTTON / SERIAL ==============================
bool doubleResetPending=false;
void serviceDoubleReset(){
  if(doubleResetPending && millis()>=3000UL){EEPROM.update(DOUBLE_RESET_ADDR,0);doubleResetPending=false;}
}
bool checkDoubleReset(){
  if(EEPROM.read(DOUBLE_RESET_ADDR)==0xD5){
    EEPROM.update(DOUBLE_RESET_ADDR,0);
    wipeMaps();
    Serial.println(F("DOUBLE RESET: saved maps WIPED. Press RESET once to start run 1."));
    for(uint8_t i=0;i<10;i++){digitalWrite(LED_PIN,i%2==0);delay(80);}
    return true;
  }
  EEPROM.update(DOUBLE_RESET_ADDR,0xD5);doubleResetPending=true;
  Serial.println(F("Press RESET again within 3 s to wipe the saved maps"));
  return false;
}
void blinkLed(uint8_t times){
  for(uint8_t i=0;i<times;i++){
    digitalWrite(LED_PIN,HIGH);unsigned long t=millis();while(millis()-t<300){serviceDoubleReset();delay(5);}
    digitalWrite(LED_PIN,LOW);t=millis();while(millis()-t<300){serviceDoubleReset();delay(5);}
  }
}
void stoppedCommands(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='r'||ch=='R'){wipeMaps();Serial.println(F("Saved maps wiped. Press RESET to start run 1."));}
    else if(ch=='i'||ch=='I')printIR();
    else if(ch=='m'||ch=='M'){printMap();if(proven)printRoute();}
  }
}

// ============================== 15. SETUP / LOOP ==============================
void setup(){
  Serial.begin(500000);
  pinMode(LED_PIN,OUTPUT);digitalWrite(LED_PIN,LOW);
  pinMode(LEFT_RPWM,OUTPUT);pinMode(LEFT_LPWM,OUTPUT);pinMode(RIGHT_RPWM,OUTPUT);pinMode(RIGHT_LPWM,OUTPUT);
  pinMode(LEFT_REN,OUTPUT);pinMode(LEFT_LEN,OUTPUT);pinMode(RIGHT_REN,OUTPUT);pinMode(RIGHT_LEN,OUTPUT);
  digitalWrite(LEFT_REN,HIGH);digitalWrite(LEFT_LEN,HIGH);digitalWrite(RIGHT_REN,HIGH);digitalWrite(RIGHT_LEN,HIGH);
  haltMotors();
  pinMode(LEFT_ENC_A,INPUT_PULLUP);pinMode(RIGHT_ENC_A,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A),onLeftTick,CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A),onRightTick,CHANGE);
  const uint8_t trig[3]={FRONT_TRIG,LEFT_TRIG,RIGHT_TRIG},echo[3]={FRONT_ECHO,LEFT_ECHO,RIGHT_ECHO};
  for(uint8_t i=0;i<3;i++){pinMode(trig[i],OUTPUT);digitalWrite(trig[i],LOW);pinMode(echo[i],INPUT);}
  for(uint8_t i=0;i<8;i++)pinMode(IR_PINS[i],INPUT);
  Serial.println(F("FULL RUN: 4x4 -> line -> 9x9 (full_run.cpp)"));
  printIR();
  if(checkDoubleReset()){state=ST_STOPPED;return;}

  configureSection(false);
  resetMap();
  const bool haveA=loadMap();
  uint8_t mode;
  if(haveA && proven && goalRow>=0 && exitDir>=0){mode=3;state=ST_A_ROUTE;}
  else if(haveA){mode=2;state=ST_A_EXPLORE;}
  else{mode=1;resetMap();state=ST_A_EXPLORE;}
  if(mode==3){Serial.print(F("MODE: RUN "));Serial.print(runCount+2);Serial.println(F(" = saved 4x4 path -> line -> 9x9"));printRoute();}
  else Serial.println(mode==2?F("MODE: RUN 1 continued (partial 4x4 map)"):F("MODE: RUN 1 = explore 4x4 -> line -> explore 9x9"));

  Serial.println(F("Keep the robot STILL: gyro calibration"));
  if(!gyroInit()){Serial.println(F("FAULT: MPU6050 not found"));state=ST_STOPPED;return;}
  blinkLed(mode);
  unsigned long t=millis();
  while(millis()-t<START_DELAY_MS){serviceDoubleReset();updateGyro();delay(5);}
  if(WAIT_FOR_SERIAL_GO){
    Serial.println(F("WAITING FOR GO: send g"));
    while(true){serviceDoubleReset();updateGyro();if(Serial.available()&&(Serial.read()|0x20)=='g')break;delay(5);}
  }
  row=START_ROW;col=START_COL;heading=0;yawDeg=0;gridYaw=0;alongCm=0;completedMoves=0;
  if(mode==3){runCount++;saveMap();}
  runStartMs=millis();
  Serial.println(F("GO"));
}
void loop(){
  serviceDoubleReset();
  switch(state){
    case ST_A_EXPLORE: case ST_B_EXPLORE: exploreStep(); break;
    case ST_A_ROUTE: case ST_B_ROUTE: routeStep(); break;
    case ST_LINE: lineStage(); break;
    default: haltMotors();stoppedCommands();delay(10);
  }
}
