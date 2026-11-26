/*
  MAZE ROBOT / STANDALONE 4x4 TEST
  Arduino Mega 2560, two BTS7960, 3 x HC-SR04, 2 encoders, MPU6050, IR A0-A7.
  Four-neighbor unknown-maze exploration: scan walls, BFS to nearest UNVISITED cell.
  STOP MODE: Stop on possible 9cm-white/3cm-black bridge approach marker, otherwise explore.

  YOU MUST VERIFY CHASSIS MEASUREMENTS + START COORDINATES BEFORE RUNNING.
  The front-to-axle offset is provisional; never bypass the geometry check.
  Test sketches deliberately do NOT use EEPROM or automatic bridge transitions.
*/
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

// =============== TEST CONFIGURATION (EDIT) ===============
const uint8_t ROWS = 4;
const uint8_t COLS = 4;
// 0=N,1=E,2=S,3=W, in the physical maze grid from above.
const uint8_t START_ROW = 0;
const uint8_t START_COL = 0;
const uint8_t START_HEADING = 1;   // default: robot faces East from (0,0)
// Safety: send 'g' on Serial Monitor (115200 baud) to start.
const bool REQUIRE_SERIAL_START = true;
// Sensor-to-axle distance: MEASURE ON REBUILT CHASSIS (NOT verified!).
const float FRONT_SENSOR_TO_AXLE_CM = 7.0f;
const float IR_TO_AXLE_CM = 5.5f;
const float SIDE_CENTER_WALL_CM = 6.75f;
const float CELL_CM = 25.0f;
const float WALL_THICK_CM = 1.0f;
const float FRONT_SAFE_GAP_CM = 4.0f;
const float WALL_DETECT_CM = 16.0f;
const float LEFT_TICKS_PER_CM = 23.50f;   // verify with CHANGE interrupt
const float RIGHT_TICKS_PER_CM = 23.36f;
// Robot PWM (adjust only after testing straight and turns).
const int NAV_PWM = 65, NAV_SLOW_PWM = 45;
const int TURN_PWM = 63, TURN_SLOW_PWM = 40;
const float HEADING_KP = 1.25f, ENCODER_KP = 2.3f, WALL_KP = 5.0f;
const int MAX_TRIM = 17;
const unsigned long MOVE_TIMEOUT_MS = 9000UL;
const unsigned long STALL_TIMEOUT_MS = 1100UL;
const unsigned long TURN_TIMEOUT_MS = 6500UL;
const uint8_t SCAN_RETRIES = 3;

// =============== PINS (OUR TESTED WIRING) ===============
const uint8_t LEFT_RPWM=2, LEFT_LPWM=3, RIGHT_RPWM=4, RIGHT_LPWM=5;
const uint8_t LEFT_REN=22, LEFT_LEN=23, RIGHT_REN=24, RIGHT_LEN=25;
const bool LEFT_REVERSED=false, RIGHT_REVERSED=true;
const uint8_t FRONT_TRIG=30, FRONT_ECHO=31;
const uint8_t LEFT_TRIG=32, LEFT_ECHO=33, RIGHT_TRIG=34, RIGHT_ECHO=35;
const uint8_t LEFT_ENC_A=18, LEFT_ENC_B=10;
const uint8_t RIGHT_ENC_A=19, RIGHT_ENC_B=11;
const uint8_t IR_PINS[8]={A0,A1,A2,A3,A4,A5,A6,A7};
const int IR_THRESHOLD=800; // 'black' => reading > threshold (from successful test)

void setMotor(int rpwm,int lpwm,int pwm,bool reverse) {
  pwm=constrain(pwm,-255,255);
  if(reverse) pwm=-pwm;
  if(pwm>0) {analogWrite(lpwm,0); analogWrite(rpwm,pwm);}
  else if(pwm<0) {analogWrite(rpwm,0); analogWrite(lpwm,-pwm);}
  else {analogWrite(rpwm,0); analogWrite(lpwm,0);}
}
void drive(int l,int r) {
  setMotor(LEFT_RPWM,LEFT_LPWM,l,LEFT_REVERSED);
  setMotor(RIGHT_RPWM,RIGHT_LPWM,r,RIGHT_REVERSED);
}
void haltMotors() {drive(0,0);}

// =============== ENCODER: A CHANNEL CHANGE, B NOT USED ===============
volatile uint32_t leftTicks=0,rightTicks=0;
void onLeftTick(){++leftTicks;}
void onRightTick(){++rightTicks;}
void takeTicks(uint32_t &l,uint32_t &r) {
  noInterrupts();l=leftTicks;r=rightTicks;interrupts();
}

// =============== MPU6050 GYRO Z ===============
const uint8_t MPU_ADDR=0x68;
const float YAW_SIGN=-1.0f, GYRO_LSB=131.0f;
float gyroBias=0.0f, yawDeg=0.0f;
uint32_t lastGyroUs=0;
bool gyroGood=false;
bool gyroRegister(uint8_t reg,uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg);Wire.write(val);
  return Wire.endTransmission()==0;
}
bool gyroRead(int16_t &z) {
  Wire.beginTransmission(MPU_ADDR); Wire.write((uint8_t)0x47);
  if(Wire.endTransmission(false)!=0) return false;
  if(Wire.requestFrom((int)MPU_ADDR,2)!=2) return false;
  uint8_t hi=Wire.read(),lo=Wire.read();
  z=(int16_t)((uint16_t(hi)<<8)|lo);
  return true;
}
bool gyroInit() {
  Wire.begin(); Wire.setClock(400000UL);delay(100);
  if(!gyroRegister(0x6B,0x00))return false;
  if(!gyroRegister(0x1B,0x00))return false; // +/-250 dps
  delay(100);
  int32_t sum=0;
  for(int i=0;i<400;i++) {int16_t z;if(!gyroRead(z))return false;sum+=z;delay(3);}
  gyroBias=float(sum)/400.0f;
  yawDeg=0;lastGyroUs=micros();gyroGood=true;return true;
}
void updateGyro() {
  if(!gyroGood)return;
  int16_t z;
  if(!gyroRead(z)) {gyroGood=false;return;}
  uint32_t t=micros();float dt=float(uint32_t(t-lastGyroUs))*1e-6f;
  lastGyroUs=t;
  if(dt<0.10f)yawDeg+=YAW_SIGN*(z-gyroBias)*dt/GYRO_LSB;
}

// =============== ULTRASONIC: NO ECHO = UNKNOWN ===============
void usBegin(uint8_t t,uint8_t e) {pinMode(t,OUTPUT);pinMode(e,INPUT);digitalWrite(t,LOW);}
float singlePing(uint8_t trig,uint8_t echo) {
  digitalWrite(trig,LOW);delayMicroseconds(3);
  digitalWrite(trig,HIGH);delayMicroseconds(10);digitalWrite(trig,LOW);
  unsigned long us=pulseIn(echo,HIGH,16000UL);
  if(us==0)return -1.0f;
  return us*0.0343f*0.5f;
}
float filteredPing(uint8_t trig,uint8_t echo) {
  float a[3];int n=0;
  for(int k=0;k<3;k++) {float d=singlePing(trig,echo);if(d>1.0f&&d<250.0f)a[n++]=d;delay(12);}
  if(n==0)return -1.0f;
  if(n==1)return a[0];
  if(n==2)return (a[0]+a[1])*0.5f;
  if(a[0]>a[1]){float t=a[0];a[0]=a[1];a[1]=t;}
  if(a[1]>a[2]){float t=a[1];a[1]=a[2];a[2]=t;}
  if(a[0]>a[1]){float t=a[0];a[0]=a[1];a[1]=t;}
  return a[1];
}

// =============== FIXED GRID MAP (NO DYNAMIC MEMORY) ===============
const uint16_t N_CELLS=uint16_t(ROWS)*COLS;
const int8_t DR[4]={-1,0,1,0}, DC[4]={0,1,0,-1};
const char DIR_LABEL[5]="NESW";
uint8_t rowPos=START_ROW,colPos=START_COL,heading=START_HEADING;
struct Cell {
  uint8_t known;     // bit d = wall/passsage classified on edge d
  uint8_t wall;      // bit d = impassable wall
  uint8_t visited;   // has robot physically visited and scanned cell?
  uint8_t scans;
};
Cell grid[N_CELLS];
uint8_t queueArr[N_CELLS],seen[N_CELLS];
int8_t parentCell[N_CELLS],fromDirection[N_CELLS];
uint8_t route[N_CELLS];
uint8_t visitedCount=0;
bool started=false, done=false, failed=false;
// A serial 'x' abort is checked inside motion loops, not only between cells.
bool serialAbort(){
  while(Serial.available()) {
    char ch=Serial.read();
    if(ch=='x'||ch=='X') {
      haltMotors();failed=true;Serial.println(F("EMERGENCY STOP: motor motion aborted"));return true;
    }
  }
  return false;
}

uint8_t finalCell=255;

bool inBounds(int r,int c){return r>=0&&r<ROWS&&c>=0&&c<COLS;}
uint8_t idAt(int r,int c){return uint8_t(r*COLS+c);}
uint8_t dirBit(uint8_t d){return (uint8_t)(1u<<d);}
uint8_t opp(uint8_t d){return (d+2)&3;}
void die(const __FlashStringHelper *msg){haltMotors();failed=true;Serial.print(F("FAULT: "));Serial.println(msg);}
void setEdge(int r,int c,uint8_t d,bool wall) {
  if(!inBounds(r,c))return;
  int nr=r+DR[d],nc=c+DC[d];
  if(!inBounds(nr,nc))wall=true; // do not leave testing arena
  uint8_t id=idAt(r,c),bit=dirBit(d);
  if(grid[id].known&bit){
    if(bool(grid[id].wall&bit)!=wall)Serial.println(F("WARNING: conflicting wall measurement"));
    return;
  }
  grid[id].known|=bit;
  if(wall)grid[id].wall|=bit;
  if(!inBounds(nr,nc))return;
  uint8_t ni=idAt(nr,nc),ob=dirBit(opp(d));
  grid[ni].known|=ob;
  if(wall)grid[ni].wall|=ob;
}
bool isOpen(int r,int c,uint8_t d){
  int nr=r+DR[d],nc=c+DC[d];
  if(!inBounds(r,c)||!inBounds(nr,nc))return false;
  uint8_t id=idAt(r,c),bit=dirBit(d);
  return (grid[id].known&bit)&&!(grid[id].wall&bit);
}
void resetGrid(){
  memset(grid,0,sizeof(grid));rowPos=START_ROW;colPos=START_COL;heading=START_HEADING;
  visitedCount=0;done=false;failed=false;started=false;finalCell=255;
  for(uint8_t r=0;r<ROWS;r++)for(uint8_t c=0;c<COLS;c++){
    if(r==0)setEdge(r,c,0,true);
    if(c==COLS-1)setEdge(r,c,1,true);
    if(r==ROWS-1)setEdge(r,c,2,true);
    if(c==0)setEdge(r,c,3,true);
  }
}

// +yaw means RIGHT / clockwise based on gyro calibration sign.
bool turnBy(float degrees) {
  if(!gyroGood)return false;
  updateGyro();float goal=yawDeg+degrees;
  unsigned long t0=millis(),settling=0;
  while(millis()-t0<TURN_TIMEOUT_MS){
    if(serialAbort())return false;
    updateGyro();if(!gyroGood){haltMotors();return false;}
    float error=goal-yawDeg;
    if(fabs(error)<2.5f) {
      haltMotors();if(!settling)settling=millis();
      if(millis()-settling>90)return true;
    }else{
      settling=0;int pwm=(fabs(error)>22.0f)?TURN_PWM:TURN_SLOW_PWM;
      if(error>0)drive(pwm,-pwm);else drive(-pwm,pwm);
    }
    delay(3);
  }
  haltMotors();return false;
}
bool face(uint8_t wanted) {
  uint8_t diff=(wanted-heading)&3;
  if(diff==0)return true;
  float angle=(diff==1)?90.0f:(diff==3?-90.0f:180.0f);
  if(!turnBy(angle))return false;
  heading=wanted;delay(75);return true;
}
void recordObservation(uint8_t d,float cm) {
  if(cm>0) setEdge(rowPos,colPos,d,cm<WALL_DETECT_CM);
}
bool scanCell(){
  uint8_t id=idAt(rowPos,colPos);
  if(!grid[id].visited){grid[id].visited=1;visitedCount++;}
  if(grid[id].scans<255)grid[id].scans++;
  if(serialAbort())return false;
  float f=filteredPing(FRONT_TRIG,FRONT_ECHO);
  float l=filteredPing(LEFT_TRIG,LEFT_ECHO);
  float r=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
  recordObservation(heading,f);
  recordObservation((heading+3)&3,l);
  recordObservation((heading+1)&3,r);
  // Only the start cell can lack rear-edge knowledge. Rotate safely to scan it.
  uint8_t back=(heading+2)&3;
  if(grid[id].scans==1 && !(grid[id].known&dirBit(back))){
    uint8_t original=heading;
    if(!face(back))return false;
    recordObservation(heading,filteredPing(FRONT_TRIG,FRONT_ECHO));
    if(!face(original))return false;
  }
  Serial.print(F("CELL ("));Serial.print(rowPos);Serial.print(',');Serial.print(colPos);
  Serial.print(F(") face="));Serial.print(DIR_LABEL[heading]);
  Serial.print(F(" F/L/R(cm)="));Serial.print(f);Serial.print('/');Serial.print(l);
  Serial.print('/');Serial.println(r);
  return true;
}

// BFS over ONLY measured-open connections. Prefer unvisited, then cells needing re-scan.
// Returns: 0-3 direction, -2 re-scan current, -1 no actionable cells.
int nearestUnvisitedDirection(){
  memset(seen,0,sizeof(seen));
  for(uint8_t i=0;i<N_CELLS;i++)fromDirection[i]=-1;
  uint8_t head=0,tail=0,src=idAt(rowPos,colPos);
  queueArr[tail++]=src;seen[src]=1;
  int16_t nearest=-1,rescan=-1;
  while(head<tail){
    uint8_t id=queueArr[head++];int r=id/COLS,c=id%COLS;
    if(id!=src && !grid[id].visited && nearest<0)nearest=id;
    if(id!=src && grid[id].visited && grid[id].known!=15 && grid[id].scans<SCAN_RETRIES && rescan<0)rescan=id;
    uint8_t order[4]={heading,uint8_t((heading+1)&3),uint8_t((heading+3)&3),uint8_t((heading+2)&3)};
    for(uint8_t k=0;k<4;k++){
      uint8_t d=order[k];if(!isOpen(r,c,d))continue;
      uint8_t ni=idAt(r+DR[d],c+DC[d]);
      if(seen[ni])continue;
      seen[ni]=1;fromDirection[ni]=(id==src)?int8_t(d):fromDirection[id];
      queueArr[tail++]=ni;
    }
  }
  if(nearest>=0)return fromDirection[nearest];
  if(rescan>=0)return fromDirection[rescan];
  if(grid[src].known!=15 && grid[src].scans<SCAN_RETRIES)return -2;
  return -1;
}

// Print shortest known route from starting cell to a recorded destination.
void printRoute(uint8_t goal){
  if(goal>=N_CELLS)return;
  memset(seen,0,sizeof(seen));
  for(uint8_t i=0;i<N_CELLS;i++)parentCell[i]=-1;
  uint8_t start=idAt(START_ROW,START_COL),head=0,tail=0;
  queueArr[tail++]=start;seen[start]=1;
  while(head<tail&&!seen[goal]){
    uint8_t id=queueArr[head++],r=id/COLS,c=id%COLS;
    for(uint8_t d=0;d<4;d++){
      if(!isOpen(r,c,d))continue;
      uint8_t ni=idAt(r+DR[d],c+DC[d]);if(seen[ni])continue;
      seen[ni]=1;parentCell[ni]=id;fromDirection[ni]=d;
      queueArr[tail++]=ni;
    }
  }
  Serial.print(F("SHORTEST CONFIRMED ROUTE: "));
  if(!seen[goal]){Serial.println(F("not connected"));return;}
  uint8_t size=0;
  for(int p=goal;p!=start;p=parentCell[p]){
    if(p<0 || size>=N_CELLS){Serial.println(F("reconstruction error"));return;}
    route[size++]=uint8_t(fromDirection[p]);
  }
  Serial.print(size);Serial.print(F(" tiles; moves="));
  while(size)Serial.print(DIR_LABEL[route[--size]]);
  Serial.println();
}

// =============== FLOOR READINGS ===============
uint8_t irBlackCount() {
  uint8_t count=0;
  for(uint8_t i=0;i<8;i++)if(analogRead(IR_PINS[i])>IR_THRESHOLD)count++;
  return count;
}
bool irCenterBlackAndEdgesWhite(){
  uint8_t mask=0;
  for(uint8_t i=0;i<8;i++)if(analogRead(IR_PINS[i])>IR_THRESHOLD)mask|=(1u<<i);
  return (mask & 0x18u) && !(mask & 0x81u) && ((mask & 0xFFu)!=0xFFu);
}

// 4x4 marker candidate: white area -> 3 cm central black patch -> white area.
// It is a TEST signal, not competition-grade classification.
uint8_t markerPhase=0;
float markerBlackLength=0,markerWhiteBefore=0,markerWhiteAfter=0;
bool markerDetected=false;
void resetMarker(){markerPhase=0;markerBlackLength=0;markerWhiteBefore=0;markerWhiteAfter=0;}
void observeMarker(float deltaCm) {
  if(4!=4)return;
  uint8_t n=irBlackCount();
  bool center=irCenterBlackAndEdgesWhite();
  switch(markerPhase){
    case 0:
      if(n<=1){markerWhiteBefore+=deltaCm;if(markerWhiteBefore>=1.2f)markerPhase=1;}
      else markerWhiteBefore=0;
      break;
    case 1:
      if(center){markerPhase=2;markerBlackLength=deltaCm;}
      else if(n>=6)resetMarker();
      break;
    case 2:
      if(center){markerBlackLength+=deltaCm;if(markerBlackLength>7.0f)resetMarker();}
      else if(n<=1 && markerBlackLength>=0.9f){markerPhase=3;markerWhiteAfter=deltaCm;}
      else resetMarker();
      break;
    case 3:
      if(n<=1){markerWhiteAfter+=deltaCm;if(markerWhiteAfter>=1.2f && markerBlackLength<=7.0f){markerDetected=true;markerPhase=4;}}
      else if(n>=6 && !markerDetected)resetMarker();
      break;
  }
}

// =============== MOVEMENT: target axle-at-tile-center ===============
bool driveDistanceCm(float cm){
  uint32_t L0,R0;takeTicks(L0,R0);
  uint32_t recentL=L0,recentR=R0;
  unsigned long t0=millis(),lastMoved=t0,lastFront=0,lastSide=0;
  float targetYaw=yawDeg,sideTrim=0,previousProgress=0;
  uint8_t badFront=0;
  resetMarker();markerDetected=false;
  while(millis()-t0<MOVE_TIMEOUT_MS){
    if(serialAbort())return false;
    updateGyro();if(!gyroGood){haltMotors();return false;}
    uint32_t L,R;takeTicks(L,R);
    float dl=(L-L0)/LEFT_TICKS_PER_CM,dr=(R-R0)/RIGHT_TICKS_PER_CM;
    float progress=(dl+dr)*0.5f;
    if(progress>=cm){haltMotors();return true;}
    if(L!=recentL||R!=recentR){lastMoved=millis();recentL=L;recentR=R;}
    if(millis()-lastMoved>STALL_TIMEOUT_MS || fabs(dl-dr)>7.0f){haltMotors();return false;}
    if(4==4){
      float delta=progress-previousProgress;if(delta<0)delta=0;
      observeMarker(delta);previousProgress=progress;
    }
    if(millis()-lastFront>=85){
      float front=singlePing(FRONT_TRIG,FRONT_ECHO);lastFront=millis();
      if(front<=0) {if(++badFront>=5){haltMotors();return false;}}
      else {badFront=0;if(front<FRONT_SAFE_GAP_CM){haltMotors();return false;}}
    }
    if(millis()-lastSide>=140){
      float left=singlePing(LEFT_TRIG,LEFT_ECHO);delay(7);
      float right=singlePing(RIGHT_TRIG,RIGHT_ECHO);lastSide=millis();
      bool lw=left>1 && left<WALL_DETECT_CM;
      bool rw=right>1 && right<WALL_DETECT_CM;
      if(lw&&rw)sideTrim=WALL_KP*(right-left);
      else if(lw)sideTrim=WALL_KP*(SIDE_CENTER_WALL_CM-left);
      else if(rw)sideTrim=WALL_KP*(right-SIDE_CENTER_WALL_CM);
      else sideTrim=0;
      sideTrim=constrain(sideTrim,-12.0f,12.0f);
    }
    int base=(cm-progress<6.0f)?NAV_SLOW_PWM:NAV_PWM;
    float trim=sideTrim+HEADING_KP*(targetYaw-yawDeg)-ENCODER_KP*(dl-dr);
    trim=constrain(trim,-float(MAX_TRIM),float(MAX_TRIM));
    drive(constrain(int(base+trim),0,130),constrain(int(base-trim),0,130));
    delay(4);
  }
  haltMotors();return false;
}
bool goCell(uint8_t d){
  if(!isOpen(rowPos,colPos,d))return false;
  if(!face(d))return false;
  updateGyro();
  if(!driveDistanceCm(CELL_CM))return false;
  rowPos=uint8_t(int(rowPos)+DR[d]);colPos=uint8_t(int(colPos)+DC[d]);
  Serial.print(F("ARRIVE ("));Serial.print(rowPos);Serial.print(',');Serial.print(colPos);Serial.println(')');
  return true;
}

void printMap(){
  Serial.println(F("MAP: ? unknown edge, walls viewed from cell centers"));
  for(uint8_t r=0;r<ROWS;r++){
    for(uint8_t c=0;c<COLS;c++){
      uint8_t i=idAt(r,c);
      Serial.print('+');Serial.print((grid[i].known&1)?((grid[i].wall&1)?F("---"):F("   ")):F("???"));
    }
    Serial.println('+');
    for(uint8_t c=0;c<COLS;c++){
      uint8_t i=idAt(r,c);
      Serial.print((grid[i].known&8)?((grid[i].wall&8)?'|':' '):'?');
      if(rowPos==r&&colPos==c)Serial.print(F(" R "));
      else if(grid[i].visited)Serial.print(F(" . "));
      else Serial.print(F("   "));
    }
    uint8_t i=idAt(r,COLS-1);Serial.println((grid[i].known&2)?((grid[i].wall&2)?'|':' '):'?');
  }
  for(uint8_t c=0;c<COLS;c++){
    uint8_t i=idAt(ROWS-1,c);
    Serial.print('+');Serial.print((grid[i].known&4)?((grid[i].wall&4)?F("---"):F("   ")):F("???"));
  }
  Serial.println('+');
}

// =============== SKETCH STATE MACHINE ===============
void setup(){
  Serial.begin(115200);
  pinMode(LEFT_RPWM,OUTPUT);pinMode(LEFT_LPWM,OUTPUT);
  pinMode(RIGHT_RPWM,OUTPUT);pinMode(RIGHT_LPWM,OUTPUT);
  pinMode(LEFT_REN,OUTPUT);pinMode(LEFT_LEN,OUTPUT);
  pinMode(RIGHT_REN,OUTPUT);pinMode(RIGHT_LEN,OUTPUT);
  digitalWrite(LEFT_REN,HIGH);digitalWrite(LEFT_LEN,HIGH);
  digitalWrite(RIGHT_REN,HIGH);digitalWrite(RIGHT_LEN,HIGH);haltMotors();
  pinMode(LEFT_ENC_A,INPUT_PULLUP);pinMode(LEFT_ENC_B,INPUT_PULLUP);
  pinMode(RIGHT_ENC_A,INPUT_PULLUP);pinMode(RIGHT_ENC_B,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A),onLeftTick,CHANGE);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A),onRightTick,CHANGE);
  usBegin(FRONT_TRIG,FRONT_ECHO);usBegin(LEFT_TRIG,LEFT_ECHO);usBegin(RIGHT_TRIG,RIGHT_ECHO);
  for(uint8_t i=0;i<8;i++)pinMode(IR_PINS[i],INPUT);
  resetGrid();
  Serial.println(F("MAZE TEST: 4x4"));
  if(START_ROW>=ROWS||START_COL>=COLS||START_HEADING>3){die(F("INVALID START ROW/COL/HEADING"));return;}
  // The axle cannot reach cell center facing a wall if front bumper/sensor extends too far.
  if(FRONT_SENSOR_TO_AXLE_CM+FRONT_SAFE_GAP_CM >= CELL_CM*0.5f-WALL_THICK_CM*0.5f){
    die(F("MEASURE FRONT SENSOR TO AXLE - chassis geometry unsafe"));return;
  }
  Serial.println(F("Hold robot STILL for MPU6050 calibration"));
  if(!gyroInit()){die(F("MPU6050 initialisation failed"));return;}
  Serial.println(F("Test ready. Verify start tile and heading. Type g to GO; x to STOP."));
  if(!REQUIRE_SERIAL_START){delay(3000);started=true;}
}
void loop(){
  if(failed||done){haltMotors();delay(100);return;}
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='x'||ch=='X'){die(F("USER EMERGENCY STOP"));return;}
    if(ch=='g'||ch=='G'){started=true;Serial.println(F("STARTING"));}
    if(ch=='m'||ch=='M')printMap();
  }
  if(!started){delay(20);return;}
  if(!scanCell()){die(F("TURN / gyro failed during cell scan"));return;}
  // Goal checks at tile center (IR is 5.5 cm AHEAD of axle).
  if(4==9 && idAt(rowPos,colPos)!=idAt(START_ROW,START_COL)) {
    uint8_t whites=0;
    for(uint8_t k=0;k<5;k++){if(irBlackCount()==0)whites++;delay(20);}
    if(whites==5){
      finalCell=idAt(rowPos,colPos);
      Serial.println(F("WHITE FINISH TILE CANDIDATE at axle center"));
      printRoute(finalCell);printMap();done=true;return;
    }
  }
  if(4==4 && markerDetected){
    finalCell=idAt(rowPos,colPos);
    Serial.println(F("BRIDGE APPROACH MARKER CANDIDATE found: STOP for verification"));
    printRoute(finalCell);printMap();done=true;return;
  }
  Serial.print(F("VISITED "));Serial.print(visitedCount);Serial.print('/');Serial.println(N_CELLS);
  int next=nearestUnvisitedDirection();
  if(next==-2){Serial.println(F("Rescan unknown walls"));delay(100);return;}
  if(next<0){
    if(visitedCount==N_CELLS)Serial.println(F("SUCCESS: ALL CELLS VISITED"));
    else Serial.println(F("STOP: no confirmed route to any unvisited cell; check unknown/blocked edges"));
    printMap();done=true;return;
  }
  if(!goCell(uint8_t(next))){die(F("MOVEMENT FAILED: position may be between centers; manually re-center"));return;}
}
