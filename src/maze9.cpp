// =====================================================================================
// maze9.cpp - Section B (9x9) maze solver, standalone firmware (PlatformIO env "maze9")
// Arduino Mega 2560 / BTS7960 / HC-SR04 x3 / encoders / MPU6050 (gyro Z) / IR array A0-A7
//
// RUN SEQUENCE (controlled with the RESET button, the map is kept in EEPROM):
//   - No map saved          -> RUN 1: explore with flood fill, find the white finish cell,
//                              prove the shortest path, save it and STOP (no return to finish).
//   - Partial map saved     -> continue exploring from the start (run 1 was interrupted).
//   - Proven map saved      -> RUN 2 / RUN 3: drive the saved shortest path fast to the finish.
//   - Double press RESET (2nd press within 3 s) -> wipe the saved map (LED blinks fast 5x).
//   LED after the gyro calibration: 1 blink = new exploration, 2 = continue exploration,
//   3 = replay of the shortest path.
//
// Map: the robot starts in a CORNER cell facing the open path. That direction is "north",
// so the wall behind it is the outer wall and the start is on the bottom row (row 8).
// Whether the maze lies to the left or right of the start column is learnt on the way
// (sideLock), so the map frame is 9 rows x 17 columns with the start in column 8.
//
// Motion: the robot stops with the wheel axle at the cell centre and pivots in place
// (gyro). While driving it is centred between the walls with the side ultrasonic sensors.
// A front wall ends a move at the centre (cells are not exactly 25 cm).
// =====================================================================================
#include <Arduino.h>
#include <Wire.h>
#include <EEPROM.h>
#include <math.h>
#include <string.h>

// ============================== 1. SETTINGS ==============================
const bool WAIT_FOR_SERIAL_GO = false;        // true = wait for 'g' over serial (bench only)
const unsigned long START_DELAY_MS = 2000;    // after the gyro calibration, before moving

// Robot geometry (measured, from main.cpp)
const float CELL_CM = 25.0f;
const float WALL_THICK_CM = 1.0f;
const float FRONT_SENSOR_TO_AXLE_CM = 6.2f;
// Front reading when the axle is at the cell centre: 12.5 - 0.5 - 6.2 = 5.8 cm
const float FRONT_CENTRE_CM = CELL_CM*0.5f - WALL_THICK_CM*0.5f - FRONT_SENSOR_TO_AXLE_CM;
const float SIDE_CENTRE_CM = 5.0f;            // side gap when centred (sensors 14 cm apart)
const float LEFT_TICKS_PER_CM = 23.50f;
const float RIGHT_TICKS_PER_CM = 23.36f;

// Wall classification (stationary scan) and wall following (while driving)
const float FRONT_WALL_CM = 18.0f;            // front reading below this = wall in this cell
const float SIDE_WALL_CM = 18.0f;             // side reading below this = wall in this cell
const float SIDE_FOLLOW_CM = 10.0f;           // side reading below this is used for centring
const float FRONT_PRIORITY_CM = 8.0f;         // front wall may change the move length by this much
const float FRONT_STOP_EXTRA_CM = 1.5f;       // stop this much early (coasting; log: stops at 3.6-4.4 with 0.6)
const float FRONT_SAFETY_CM = 3.5f;           // always stop if the front is this close

// Driving
const int EXPLORE_PWM = 120;                  // top speed while exploring (run 1)
const int REPLAY_PWM = 150;                   // top speed on the saved route (runs 2, 3)
const int START_PWM = 70;                     // both wheels start reliably
const int MIN_PWM = 55;                       // slowest forward speed
const float RAMP_PWM_PER_S = 350.0f;          // acceleration
const float DECEL_PWM_PER_CM = 5.0f;          // speed <= MIN_PWM + 5 * (cm left)
const float HEAD_KP = 2.2f;                   // PWM per degree of heading error
const float HEAD_KD = 0.10f;                  // PWM per deg/s (damping)
const int TRIM_MAX = 30;
const float LAT_KP_DEG_PER_CM = 5.0f;         // heading change per cm off centre
const float LAT_MAX_DEG = 12.0f;
// Side sensors sit 2 cm inside the wheels: a 3 cm reading = 1 cm wheel clearance.
const float SIDE_DANGER_CM = 3.0f;            // below this: slow down and steer away at full angle
const int DANGER_PWM = 70;
const float SENSOR_HALF_SPAN_CM = 7.0f;       // side sensors are 14 cm apart
const float SIDE_SENSOR_FORWARD_CM = 2.7f;    // side sensors are 2.7 cm ahead of the axle
// Stationary sideways correction (turn toward the centre, drive a little, turn back; no reverse)
const float LAT_FIX_CM = 1.5f;                // correct when further off the centre line than this
const float LAT_FIX_DEG = 30.0f;
const int SHIFT_PWM = 60;                     // short centring nudges
// Keep centring through open sides: the side offset is carried forward from the gyro heading
// (dead reckoning) for this far past the last wall reading (long replay straights).
const float LAT_HOLD_CM = 50.0f;
// Wall contact: wheel on the wall (side reading), knocked off the heading, or a wheel stalled
// -> stop, back off, square up to the grid, re-centre sideways, then continue.
const float SIDE_CONTACT_CM = 2.2f;           // side reading below this = wheel touching (2 pings in a row)
const float CONTACT_YAW_DEG = 20.0f;          // pushed this far off the grid heading = contact
const float RECOVER_BACK_CM = 4.0f;
const unsigned long STALL_MS = 800;           // a wheel without encoder ticks this long = stall
const unsigned long CELL_TIME_MS = 4000;      // time allowed per cell

// Turning (pivot in place on the axle)
const int TURN_PWM = 72, TURN_SLOW_PWM = 45;
const float TURN_SLOW_DEG = 25.0f;            // slow down inside this error
const float TURN_TOL_DEG = 2.0f;
const unsigned long TURN_SETTLE_MS = 60;
const float HEADING_FIX_DEG = 3.0f;           // straighten in place if further off the grid
const float ALONG_FIX_CM = 1.0f;              // nudge the axle to the centre before a turn
                                              // (an along error becomes a side error after the turn)

// IR finish detection: the finish is the only full-white tile (white < threshold)
// Calibrated 2026-12-09 (logs/ir_calibration.txt): finish white max 360/515/611/637/633/584/637/696,
// black 1021-1023 (also beside walls), tilted/wedged grey 744-798 (false finish). Threshold = white max + ~80, kept < 744.
const int IR_WHITE_BELOW[8] = {440,595,690,715,715,665,715,740};
const uint8_t IR_WHITE_NEEDED = 7;            // of 8 sensors

const uint8_t MAX_FAILS = 8;                  // consecutive failed moves before stopping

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
void drive(int l,int r){
  setMotor(LEFT_RPWM,LEFT_LPWM,l,LEFT_REVERSED);
  setMotor(RIGHT_RPWM,RIGHT_LPWM,r,RIGHT_REVERSED);
}
void haltMotors(){drive(0,0);}

// ============================== 4. ENCODERS ==============================
// A channel only (CHANGE): counts go up in both directions.
volatile uint32_t leftTicks=0,rightTicks=0;
void onLeftTick(){++leftTicks;}
void onRightTick(){++rightTicks;}
void takeTicks(uint32_t &l,uint32_t &r){noInterrupts();l=leftTicks;r=rightTicks;interrupts();}
float travelledCm(uint32_t l0,uint32_t r0){
  uint32_t l,r;takeTicks(l,r);
  return ((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
}

// ============================== 5. GYRO (MPU6050 Z) ==============================
// +yaw = clockwise (right). Heading 0 = the direction the robot faced at the start.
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
  if(!gyroWrite(0x6B,0x00)||!gyroWrite(0x1B,0x00))return false; // wake, +-250 dps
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
// Returns cm, or -1 when there is no echo (nothing within range = open).
float ping(uint8_t trig,uint8_t echo,unsigned long timeoutUs){
  digitalWrite(trig,LOW);delayMicroseconds(3);
  digitalWrite(trig,HIGH);delayMicroseconds(10);digitalWrite(trig,LOW);
  unsigned long us=pulseIn(echo,HIGH,timeoutUs);
  if(us==0)return -1.0f;
  float d=us*0.01715f;
  return d>1.0f?d:-1.0f;
}
// Stationary reading: median of 3 pings (min of 2, the single one if only one echoed).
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
// A side reading taken while the robot points yawErr deg off the wall (+ = right) is longer
// than the real gap, and the sensor is ahead of the axle. Convert it to the gap the sensor
// would read at zero yaw with the axle where it is now.
float sideGapAtAxle(float d,bool left,float yawErr){
  if(d<=0)return d;
  const float a=constrain(yawErr,-20.0f,20.0f)*0.01745329f;
  const float s=(left?-1.0f:1.0f)*SIDE_SENSOR_FORWARD_CM*sinf(a);
  return (d+SENSOR_HALF_SPAN_CM)*cosf(a)+s-SENSOR_HALF_SPAN_CM;
}
// Lateral offset of the robot from the corridor centre line, + = right of centre.
// Two walls: equal gaps = centred (works for any corridor width). One wall: 5 cm gap.
bool lateralOffset(float l,float r,float limit,float &lat,float yawErr=0.0f){
  bool lw=l>0 && l<limit, rw=r>0 && r<limit;
  l=sideGapAtAxle(l,true,yawErr);r=sideGapAtAxle(r,false,yawErr);
  if(lw && rw){lat=(l-r)*0.5f;return true;}
  if(lw){lat=l-SIDE_CENTRE_CM;return true;}
  if(rw){lat=SIDE_CENTRE_CM-r;return true;}
  lat=0;return false;
}

// ============================== 7. IR (finish tile) ==============================
uint8_t irWhiteCount(){
  uint8_t n=0;
  for(uint8_t i=0;i<8;i++)if(analogRead(IR_PINS[i])<IR_WHITE_BELOW[i])++n;
  return n;
}
bool irOnFinish(){ // 3 samples, 15 ms apart, all mostly white
  for(uint8_t k=0;k<3;k++){if(irWhiteCount()<IR_WHITE_NEEDED)return false;delay(15);}
  return true;
}
void printIR(){
  Serial.print(F("IR RAW:"));
  for(uint8_t i=0;i<8;i++){
    int v=analogRead(IR_PINS[i]);
    Serial.print(' ');Serial.print(v);Serial.print(v<IR_WHITE_BELOW[i]?F("(W)"):F("(B)"));
  }
  Serial.println();
}

// ============================== 8. MAP ==============================
const uint8_t ROWS=9, COLS=17, START_ROW=8, START_COL=8;
const uint8_t NCELL=ROWS*COLS;                 // 153
const uint8_t START_ID=START_ROW*COLS+START_COL;
const int8_t DR[4]={-1,0,1,0}, DC[4]={0,1,0,-1}; // N E S W
const char DIR_CH[5]="NESW";
uint8_t known[NCELL], wall[NCELL];             // bit d: edge d measured / is a wall
uint8_t info[NCELL];                           // bit0 visited, bit(4+d) edge d driven through
int8_t sideLock=0;                             // -1 maze is left (west) of start column, +1 right
int goalRow=-1,goalCol=-1;
bool proven=false;
uint8_t shortestLen=0, runCount=0, visitedCount=0;

uint8_t row=START_ROW,col=START_COL,heading=0; // heading 0..3 = N E S W
float gridYaw=0;            // gyro angle of the current grid heading (adds up turn by turn)
float alongCm=0;            // axle position ahead (+) / behind (-) the cell centre
uint16_t completedMoves=0;

uint8_t idAt(int r,int c){return uint8_t(r*COLS+c);}
bool possibleCell(int r,int c){
  if(r<0||r>=ROWS||c<0||c>=COLS)return false;
  if(sideLock<0 && c>START_COL)return false;
  if(sideLock>0 && c<START_COL)return false;
  return true;
}
bool visited(uint8_t id){return info[id]&1;}
void setEdge(int r,int c,uint8_t d,bool isWall){
  int nr=r+DR[d],nc=c+DC[d];
  // The start column is an outer column: an opening to the side tells where the maze is.
  if(!isWall && sideLock==0 && c==START_COL && (d==1||d==3)){
    sideLock=(d==1)?1:-1;
    Serial.print(F("MAZE SIDE: maze is to the "));Serial.println(sideLock>0?F("RIGHT of the start"):F("LEFT of the start"));
  }
  if(!possibleCell(nr,nc))isWall=true;
  uint8_t id=idAt(r,c),b=1<<d;
  if(isWall && (info[id]&(0x10<<d))){  // already driven through: a wall reading here is wrong
    Serial.print(F("MAP: ignore wall reading on a driven edge "));Serial.println(DIR_CH[d]);
    return;
  }
  known[id]|=b;
  if(isWall)wall[id]|=b; else wall[id]&=~b;
  if(nr<0||nr>=ROWS||nc<0||nc>=COLS)return;
  uint8_t n=idAt(nr,nc),o=1<<((d+2)&3);
  known[n]|=o;
  if(isWall)wall[n]|=o; else wall[n]&=~o;
}
bool edgeOpen(int r,int c,uint8_t d){
  uint8_t id=idAt(r,c),b=1<<d;
  return possibleCell(r+DR[d],c+DC[d]) && (known[id]&b) && !(wall[id]&b);
}
void markVisited(uint8_t id){if(!visited(id)){info[id]|=1;++visitedCount;}}
void resetMap(){
  memset(known,0,sizeof(known));memset(wall,0,sizeof(wall));memset(info,0,sizeof(info));
  sideLock=0;goalRow=goalCol=-1;proven=false;shortestLen=0;runCount=0;visitedCount=0;
  setEdge(START_ROW,START_COL,2,true); // the wall behind the start corner is an outer wall
}

// ---------- EEPROM: [0]magic [1]version [2]proven [3]goalRow [4]goalCol [5]length
//            [6]sideLock+1 [7]runCount [8..160] known|wall<<4 [161..313] info [314] crc
const uint8_t EE_MAGIC=0x9B, EE_VERSION=1;
const int EE_CELLS=8, EE_INFO=EE_CELLS+NCELL, EE_CRC=EE_INFO+NCELL;
const int DOUBLE_RESET_ADDR=4000;
uint8_t eeCrc(){
  uint8_t c=0;
  for(int a=1;a<EE_CRC;a++){c^=EEPROM.read(a);c=uint8_t((c<<1)|(c>>7));}
  return c;
}
void saveMap(){
  EEPROM.update(1,EE_VERSION);EEPROM.update(2,proven?1:0);
  EEPROM.update(3,goalRow<0?255:goalRow);EEPROM.update(4,goalCol<0?255:goalCol);
  EEPROM.update(5,shortestLen);EEPROM.update(6,uint8_t(sideLock+1));EEPROM.update(7,runCount);
  for(uint8_t i=0;i<NCELL;i++){
    EEPROM.update(EE_CELLS+i,uint8_t((known[i]&0x0F)|((wall[i]&0x0F)<<4)));
    EEPROM.update(EE_INFO+i,info[i]);
  }
  EEPROM.update(EE_CRC,eeCrc());
  EEPROM.update(0,EE_MAGIC);
}
bool loadMap(){
  if(EEPROM.read(0)!=EE_MAGIC||EEPROM.read(1)!=EE_VERSION||EEPROM.read(EE_CRC)!=eeCrc())return false;
  resetMap();
  proven=EEPROM.read(2)==1;
  uint8_t gr=EEPROM.read(3),gc=EEPROM.read(4);
  if(gr<ROWS && gc<COLS){goalRow=gr;goalCol=gc;}
  shortestLen=EEPROM.read(5);sideLock=int8_t(EEPROM.read(6))-1;runCount=EEPROM.read(7);
  for(uint8_t i=0;i<NCELL;i++){
    uint8_t v=EEPROM.read(EE_CELLS+i);
    known[i]=v&0x0F;wall[i]=v>>4;info[i]=EEPROM.read(EE_INFO+i);
    if(visited(i))++visitedCount;
  }
  return true;
}
void wipeMap(){EEPROM.update(0,0);resetMap();}

// ============================== 9. FLOOD FILL ==============================
// Every target cell gets 0, the wave spreads through passable edges (1, 2, 3 ...).
// OPTIMISTIC: unknown edges count as open (lower bound). CONFIRMED: only edges measured
// open with both cells visited (a route the robot can really drive).
const uint8_t INF=255;
enum FloodMode : uint8_t {OPTIMISTIC, CONFIRMED};
uint8_t dist[NCELL], fromStart[NCELL], queueArr[NCELL];
bool target[NCELL];
bool blockStart=false;      // keep exploration routes out of the start cell (rules)

bool passable(uint8_t id,uint8_t d,FloodMode mode,bool strictAtRobot){
  int r=id/COLS,c=id%COLS,nr=r+DR[d],nc=c+DC[d];
  if(!possibleCell(r,c)||!possibleCell(nr,nc))return false;
  uint8_t n=idAt(nr,nc),b=1<<d;
  if(blockStart && (id==START_ID||n==START_ID))return false;
  if(known[id]&b){
    if(wall[id]&b)return false;
    return mode==OPTIMISTIC || (visited(id)&&visited(n));
  }
  if(mode==CONFIRMED)return false;
  uint8_t robot=idAt(row,col);
  return !(strictAtRobot && (id==robot||n==robot)); // the robot only drives through measured edges
}
void flood(FloodMode mode,bool strictAtRobot){
  memset(dist,INF,sizeof(dist));
  uint8_t h=0,t=0;
  for(uint8_t i=0;i<NCELL;i++)if(target[i]){dist[i]=0;queueArr[t++]=i;}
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
uint8_t goalId(){return idAt(goalRow,goalCol);}

// Targets for exploration. Finish unknown: every unvisited cell. Finish known: only the
// unvisited cells on an optimistic shortest start->finish path (they could shorten it).
uint8_t chooseTargets(){
  uint8_t count=0,robot=idAt(row,col);
  if(goalRow<0){
    memset(target,0,sizeof(target));
    for(uint8_t i=0;i<NCELL;i++)
      if(i!=robot && !visited(i) && possibleCell(i/COLS,i%COLS)){target[i]=true;++count;}
    return count;
  }
  floodFromCell(START_ID,OPTIMISTIC);memcpy(fromStart,dist,sizeof(dist));
  floodFromCell(goalId(),OPTIMISTIC);
  uint8_t bound=dist[START_ID];
  memset(target,0,sizeof(target));
  if(bound==INF)return 0;
  for(uint8_t i=0;i<NCELL;i++){
    if(i==robot||visited(i)||fromStart[i]==INF||dist[i]==INF)continue;
    if(fromStart[i]+dist[i]==bound){target[i]=true;++count;}
  }
  return count;
}
// Proven when the confirmed shortest route is as short as the optimistic one, or when
// no cell that could shorten it is left to visit.
bool shortestProven(){
  if(goalRow<0)return false;
  floodFromCell(goalId(),CONFIRMED);uint8_t hi=dist[START_ID];
  floodFromCell(goalId(),OPTIMISTIC);uint8_t lo=dist[START_ID];
  if(hi==INF)return false;
  if(hi!=lo && chooseTargets()!=0)return false;
  shortestLen=hi;
  return true;
}
// Next direction while exploring, -1 = nothing left to explore. Tie-break: left, straight, right, back.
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
// Confirmed route printing: start -> finish as compass letters.
void printRoute(){
  floodFromCell(goalId(),CONFIRMED);
  Serial.print(F("SHORTEST ROUTE ("));Serial.print(dist[START_ID]);Serial.print(F(" cells): "));
  int r=START_ROW,c=START_COL;
  for(uint8_t s=0;s<60 && dist[idAt(r,c)]!=0 && dist[idAt(r,c)]!=INF;s++){
    for(uint8_t d=0;d<4;d++){
      if(!passable(idAt(r,c),d,CONFIRMED,false))continue;
      if(dist[idAt(r+DR[d],c+DC[d])]==dist[idAt(r,c)]-1){Serial.print(DIR_CH[d]);r+=DR[d];c+=DC[d];break;}
    }
  }
  Serial.println();
}
void printMap(){
  int c0=sideLock>0?START_COL:0, c1=sideLock<0?START_COL:COLS-1;
  Serial.println(F("MAP (S start, R robot, G finish, . visited, ? unknown edge):"));
  for(int r=0;r<ROWS;r++){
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
  for(int c=c0;c<=c1;c++){uint8_t i=idAt(ROWS-1,c);Serial.print('+');Serial.print((known[i]&4)?((wall[i]&4)?F("---"):F("   ")):F("???"));}
  Serial.println('+');
}

// ============================== 10. MOTION ==============================
bool aborted=false;
bool serialAbort(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='x'||ch=='X'){haltMotors();aborted=true;Serial.println(F("ABORT (x)"));}
  }
  return aborted;
}
// Pivot in place to an absolute gyro angle.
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
// After a failed turn the heading is taken from the gyro (nearest grid direction).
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
// Short straight drive (+ forward / - backward) holding holdYaw. Returns cm travelled.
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
    drive(sgn*SHIFT_PWM+t,sgn*SHIFT_PWM-t); // same rotation sign forward and backward
    delay(5);
  }
  haltMotors();waitMs(80);
  return travelledCm(l0,r0);
}
// Short straight nudge along the grid heading.
void shiftAlong(float cm){alongCm+=(cm>0?1.0f:-1.0f)*driveShort(cm,gridYaw);}
// Sideways correction while stopped, without reversing: turn LAT_FIX_DEG toward the
// centre line, drive the diagonal, turn back. The robot ends further ahead in the cell
// (alongCm grows), which the next forward move absorbs. Needs room ahead.
// lat = offset from the centre line (+ = right), front = front reading (-1 = open).
bool fixLateral(float lat,float front){
  if(fabs(lat)<LAT_FIX_CM)return false;
  const float a=LAT_FIX_DEG*0.01745329f;
  const float diag=fabs(lat)/sinf(a), gain=diag*cosf(a);
  if(front>0 && front-gain<FRONT_CENTRE_CM+3.0f){Serial.println(F("SIDE FIX skipped: no room ahead"));return false;}
  Serial.print(F("SIDE FIX: off centre cm="));Serial.println(lat,1);
  const float toward=gridYaw+(lat>0?-LAT_FIX_DEG:LAT_FIX_DEG); // right of centre -> turn left
  if(!rotateTo(toward)){rotateTo(gridYaw);return true;}
  const float moved=driveShort(diag,toward);
  rotateTo(gridYaw);
  alongCm+=moved*cosf(a);
  return true;
}
// Stationary side readings -> lateral offset (for a fix right after a turn).
float measureLateral(){
  float l=pingMedian(LEFT_TRIG,LEFT_ECHO),r=pingMedian(RIGHT_TRIG,RIGHT_ECHO),lat;
  lateralOffset(l,r,12.0f,lat,yawDeg-gridYaw);
  return lat;
}
// Turn to a new heading. lat = side offset measured before the turn (+ = right).
bool turnTo(uint8_t newHeading,float lat){
  uint8_t diff=(newHeading-heading)&3;
  if(diff==0)return true;
  // The pivot point (axle) must be near the cell centre so the body clears the walls.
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
  // The side offset becomes the offset along the new heading (and vice versa).
  if(diff==1)alongCm=lat; else if(diff==3)alongCm=-lat; else alongCm=-alongCm;
  return ok && heading==newHeading;
}

// Drive up to n cells straight. Returns the number of cells actually advanced.
// Ends at the encoder distance, or when the front wall says the axle is centred.
// frontHint: a fresh front reading (cm, -1 = no echo) or -2 to measure here.
bool lastMoveFault=false, lastMoveContact=false;
uint8_t moveForward(uint8_t n,int maxPwm,float frontHint){
  haltMotors();lastMoveFault=false;lastMoveContact=false;
  float f0=frontHint<-1.5f?pingMedian(FRONT_TRIG,FRONT_ECHO):frontHint;
  const float nominal=n*CELL_CM-alongCm;
  float encTarget=nominal;
  if(f0>0 && fabs((f0-FRONT_CENTRE_CM)-nominal)<=FRONT_PRIORITY_CM){
    encTarget=f0-FRONT_CENTRE_CM+2.0f; // the front wall ends the move; the encoder is the backup
    Serial.print(F("MOVE front wall at cm="));Serial.println(f0,1);
  }
  if(encTarget<1.0f)return 0;
  Serial.print(F("MOVE cells="));Serial.print(n);Serial.print(F(" cm="));Serial.println(encTarget,1);
  uint32_t l0,r0;takeTicks(l0,r0);
  uint32_t pl=l0,pr=r0;
  const unsigned long t0=millis();
  unsigned long movedL=t0,movedR=t0,lastPing=0,lastRamp=t0,tF=t0,tL=0,tR=0;
  float fNow=f0,lNow=-1,rNow=-1,base=START_PWM;
  uint8_t slot=0,closeCount=0,reason=0; // 1 stall, 2 timeout, 3 yaw, 4 abort, 5 wall contact
  uint8_t contactL=0,contactR=0;
  float latEst=0,latAge=1000.0f,lastProg=0;  // dead-reckoned side offset (+ = right of centre)
  while(true){
    if(serialAbort()){reason=4;break;}
    updateGyro();
    if(!gyroGood){reason=3;break;}
    const unsigned long now=millis();
    uint32_t l,r;takeTicks(l,r);
    const float prog=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
    if(prog>=encTarget)break;
    const float yawErr=yawDeg-gridYaw;
    latEst+=sinf(yawErr*0.01745329f)*(prog-lastProg);latAge+=prog-lastProg;lastProg=prog;
    if(l!=pl){pl=l;movedL=now;}
    if(r!=pr){pr=r;movedR=now;}
    if(now-movedL>STALL_MS||now-movedR>STALL_MS){reason=1;break;}
    if(now-t0>CELL_TIME_MS*n+2000UL){reason=2;break;}
    if(fabs(yawErr)>CONTACT_YAW_DEG){reason=5;break;}
    // Ultrasonic: F, L, F, R, one ping per 15 ms slot (front every 30 ms, each side every 60 ms).
    bool freshSide=false;
    if(now-lastPing>=15UL){
      lastPing=now;
      if(slot%2==0){
        float d=ping(FRONT_TRIG,FRONT_ECHO,6000UL);
        fNow=d;tF=now;
        if(d>0 && d<=FRONT_CENTRE_CM+FRONT_STOP_EXTRA_CM)++closeCount; else closeCount=0;
        if(closeCount>=2 || (d>0 && d<FRONT_SAFETY_CM))break; // axle at the centre of this cell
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
    // Wall centring: heading target is shifted toward the corridor centre. A new side
    // reading resets the offset estimate; between walls (doorways, open sides of a long
    // straight) the estimate is carried forward from the gyro so the correction continues.
    float remaining=encTarget-prog;
    float yawOffset=0,lat;
    float l1=(now-tL<200UL)?lNow:-1, r1=(now-tR<200UL)?rNow:-1;
    if(freshSide && lateralOffset(l1,r1,SIDE_FOLLOW_CM,lat,yawErr)){latEst=lat;latAge=0;}
    if(latAge<LAT_HOLD_CM){
      yawOffset=-constrain(LAT_KP_DEG_PER_CM*latEst,-LAT_MAX_DEG,LAT_MAX_DEG);
      if(remaining<6.0f)yawOffset*=max(0.3f,remaining/6.0f); // arrive straight
    }
    // Too close to a wall (wheel within ~1 cm): full angle away from it and slow down.
    const bool dangerL=l1>0 && l1<SIDE_DANGER_CM, dangerR=r1>0 && r1<SIDE_DANGER_CM;
    if(dangerL!=dangerR)yawOffset=dangerL?LAT_MAX_DEG:-LAT_MAX_DEG;
    // Speed: ramp up, slow down toward the target and toward a front wall.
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
    lastMoveContact=(reason==1||reason==5);  // a stalled wheel is usually pushing a wall
    Serial.print(F("MOVE FAULT: "));
    Serial.print(reason==1?F("encoder stall"):reason==2?F("timeout"):reason==3?F("gyro"):reason==4?F("abort"):F("wall contact"));
    Serial.print(F(" L/R="));Serial.print(lNow,1);Serial.print('/');Serial.print(rNow,1);
    Serial.print(F(" yawErr="));Serial.println(yawDeg-gridYaw,1);
  }
  // Position: whole cells advanced + offset inside the cell; a front wall corrects it.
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
// Update the map position after driving m cells straight ahead.
void advanceCells(uint8_t m){
  for(uint8_t k=0;k<m;k++){
    setEdge(row,col,heading,false);
    info[idAt(row,col)]|=0x10<<heading;
    row+=DR[heading];col+=DC[heading];
    info[idAt(row,col)]|=0x10<<((heading+2)&3);
    if(sideLock==0 && col!=START_COL)sideLock=col>START_COL?1:-1;
    ++completedMoves;
  }
}

// ============================== 11. EXPLORE (RUN 1) / REPLAY (RUN 2, 3) ==============================
enum State : uint8_t {ST_IDLE, ST_EXPLORE, ST_REPLAY, ST_DONE, ST_STOPPED};
State state=ST_IDLE;
uint8_t failCount=0;
unsigned long runStartMs=0;
float scanFront=-1,scanLat=0;

void stopRun(const __FlashStringHelper *why){
  haltMotors();state=ST_STOPPED;
  Serial.print(F("STOPPED: "));Serial.println(why);
  printMap();
}
// Stationary scan of the current cell: walls, position and the finish tile.
void scanCell(){
  haltMotors();waitMs(40);
  fixHeading();
  const float f=pingMedian(FRONT_TRIG,FRONT_ECHO);
  const float l=pingMedian(LEFT_TRIG,LEFT_ECHO);
  const float r=pingMedian(RIGHT_TRIG,RIGHT_ECHO);
  setEdge(row,col,heading,f>0 && f<FRONT_WALL_CM);
  setEdge(row,col,(heading+3)&3,l>0 && l<SIDE_WALL_CM);
  setEdge(row,col,(heading+1)&3,r>0 && r<SIDE_WALL_CM);
  if(f>0 && f<FRONT_WALL_CM)alongCm=constrain(FRONT_CENTRE_CM-f,-10.0f,10.0f);
  lateralOffset(l,r,12.0f,scanLat);
  scanFront=f;
  const uint8_t id=idAt(row,col);
  markVisited(id);
  if(goalRow<0 && id!=START_ID && irOnFinish()){
    goalRow=row;goalCol=col;
    Serial.print(F("FINISH FOUND at "));Serial.print(row-START_ROW);Serial.print(',');Serial.println(col-START_COL);
    printIR();
  }
  Serial.print(F("CELL "));Serial.print(row-START_ROW);Serial.print(',');Serial.print(col-START_COL);
  Serial.print(F(" facing "));Serial.print(DIR_CH[heading]);
  Serial.print(F(" F/L/R="));Serial.print(f,1);Serial.print('/');Serial.print(l,1);Serial.print('/');Serial.print(r,1);
  Serial.print(F(" visited="));Serial.print(visitedCount);Serial.print(F(" t="));Serial.println((millis()-runStartMs)/1000.0f,1);
}
// Wall contact: back off a few cm along the way the robot points (straight away from the
// wall it ran into), square up to the grid, then shift back to the corridor centre.
void recoverFromContact(){
  Serial.print(F("WALL CONTACT RECOVERY: back cm="));Serial.println(RECOVER_BACK_CM,1);
  const float a=(yawDeg-gridYaw)*0.01745329f;
  alongCm-=driveShort(-RECOVER_BACK_CM,yawDeg)*cosf(a);
  if(alongCm<-CELL_CM*0.5f){ // backed into the previous cell
    row-=DR[heading];col-=DC[heading];alongCm+=CELL_CM;
  }
  if(!rotateTo(gridYaw))snapHeadingToGyro();
  fixLateral(measureLateral(),pingMedian(FRONT_TRIG,FRONT_ECHO));
}
void handleMoveResult(uint8_t m){
  advanceCells(m);
  if(lastMoveContact && !aborted)recoverFromContact();
  if(m>0 && !lastMoveContact){failCount=0;return;}
  if(++failCount>=MAX_FAILS){stopRun(F("too many failed moves"));return;}
  if(lastMoveFault && !lastMoveContact)shiftAlong(-1.5f); // back off a little and try again
}
void exploreStep(){
  scanCell();
  if(aborted){stopRun(F("abort"));return;}
  if(shortestProven()){
    proven=true;saveMap();haltMotors();state=ST_DONE;digitalWrite(LED_PIN,HIGH);
    Serial.print(F("RUN 1 DONE: shortest path proven and saved, time s="));Serial.println((millis()-runStartMs)/1000.0f,1);
    printRoute();printMap();
    Serial.println(F("Put the robot back on the start and press RESET once for run 2."));
    return;
  }
  saveMap(); // partial map: an interrupted run 1 can be continued after a reset
  int d=exploreDirection();
  if(d<0){stopRun(goalRow<0?F("whole maze explored, finish not found (check IR)"):F("no route to the finish"));return;}
  float front=scanFront;
  if(d!=heading){
    if(!turnTo((uint8_t)d,scanLat)){if(aborted)stopRun(F("abort"));return;} // rescan where we are
    front=pingMedian(FRONT_TRIG,FRONT_ECHO);
    if(front>0 && front<FRONT_WALL_CM){ // side reading was wrong: it is a wall
      Serial.println(F("AFTER TURN: wall ahead, rescan"));
      setEdge(row,col,heading,true);alongCm=constrain(FRONT_CENTRE_CM-front,-10.0f,10.0f);return;
    }
    if(fixLateral(measureLateral(),front))front=-2.0f; // the old along error is now a side error
  }else if(fixLateral(scanLat,scanFront))front=-2.0f;
  handleMoveResult(moveForward(1,EXPLORE_PWM,front));
}
void replayStep(){
  if(row==goalRow && col==goalCol){
    haltMotors();state=ST_DONE;digitalWrite(LED_PIN,HIGH);
    Serial.print(F("RUN "));Serial.print(runCount+1);Serial.print(F(" FINISH REACHED, time s="));
    Serial.println((millis()-runStartMs)/1000.0f,2);
    if(!irOnFinish())Serial.println(F("(IR does not see white here - check the position)"));
    printIR();
    return;
  }
  fixHeading();
  floodFromCell(goalId(),CONFIRMED);
  const uint8_t here=idAt(row,col);
  if(dist[here]==INF){stopRun(F("robot is off the saved route"));return;}
  // Next step on the route, keep going straight when possible, then count the straight run.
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
  // Centre sideways before every straight (also the first one and after a fault).
  fixLateral(measureLateral(),pingMedian(FRONT_TRIG,FRONT_ECHO));
  handleMoveResult(moveForward(n,REPLAY_PWM,-2.0f));
  if(aborted)stopRun(F("abort"));
}

// ============================== 12. RESET BUTTON / SERIAL ==============================
// Double reset: a flag byte is set at power-on and cleared after 3 s. If RESET is pressed
// again while it is still set, this start wipes the saved map.
bool doubleResetPending=false;
void serviceDoubleReset(){
  if(doubleResetPending && millis()>=3000UL){EEPROM.update(DOUBLE_RESET_ADDR,0);doubleResetPending=false;}
}
bool checkDoubleReset(){
  if(EEPROM.read(DOUBLE_RESET_ADDR)==0xD5){
    EEPROM.update(DOUBLE_RESET_ADDR,0);
    wipeMap();
    Serial.println(F("DOUBLE RESET: saved map WIPED. Press RESET once to start run 1."));
    for(uint8_t i=0;i<10;i++){digitalWrite(LED_PIN,i%2==0);delay(80);}
    return true;
  }
  EEPROM.update(DOUBLE_RESET_ADDR,0xD5);doubleResetPending=true;
  Serial.println(F("Press RESET again within 3 s to wipe the saved map"));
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
    if(ch=='r'||ch=='R'){wipeMap();Serial.println(F("Saved map wiped. Press RESET to start run 1."));}
    else if(ch=='i'||ch=='I')printIR();
    else if(ch=='m'||ch=='M'){printMap();if(proven)printRoute();}
  }
}

// ============================== 13. SETUP / LOOP ==============================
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
  Serial.println(F("MAZE9: 9x9 solver (maze9.cpp)"));
  printIR();
  if(checkDoubleReset()){state=ST_STOPPED;return;}

  resetMap();
  bool haveMap=loadMap();
  uint8_t mode;
  if(haveMap && proven && goalRow>=0){mode=3;state=ST_REPLAY;}
  else if(haveMap){mode=2;state=ST_EXPLORE;}
  else{mode=1;resetMap();state=ST_EXPLORE;}
  if(mode==3){Serial.print(F("MODE: RUN "));Serial.print(runCount+2);Serial.println(F(" = drive the saved shortest path"));printRoute();}
  else Serial.println(mode==2?F("MODE: RUN 1 continued (partial map loaded)"):F("MODE: RUN 1 = explore"));

  Serial.println(F("Keep the robot STILL: gyro calibration"));
  if(!gyroInit()){Serial.println(F("FAULT: MPU6050 not found"));state=ST_STOPPED;return;}
  blinkLed(mode);
  unsigned long t=millis();
  while(millis()-t<START_DELAY_MS){serviceDoubleReset();updateGyro();delay(5);}
  if(WAIT_FOR_SERIAL_GO){
    Serial.println(F("WAITING FOR GO: send g"));
    while(true){serviceDoubleReset();updateGyro();if(Serial.available()&&(Serial.read()|0x20)=='g')break;delay(5);}
  }
  row=START_ROW;col=START_COL;heading=0;yawDeg=0;gridYaw=0;alongCm=0;completedMoves=0; // start = north
  if(mode==3){runCount++;saveMap();}
  runStartMs=millis();
  Serial.println(F("GO"));
}
void loop(){
  serviceDoubleReset();
  if(state==ST_EXPLORE)exploreStep();
  else if(state==ST_REPLAY)replayStep();
  else{haltMotors();stoppedCommands();delay(10);}
}
