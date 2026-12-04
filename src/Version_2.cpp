// V30: opening-aware forward steering, grid-heading recovery on repeated side echo loss.
// Original turns, mapping, exit detection and EEPROM retained. Supervised floor testing required.
// V28-4-MEM: automatic stationary arrival recovery with multiple fresh samples.
// Keep original V27 normal arrival and motion/turn controllers, map and EEPROM.
// Never move forward on a confirmed close obstacle or invent a cell arrival.
// New near-centre recovery bounds are provisional; supervise physical testing.
// V27-4-MEM: verified near-centre short arrival recovery.
// Retain V26 forward correction and transient echo recovery.
// Confirmed front obstruction never commands more forward PWM.
// Only ordinary internal-cell arrivals qualify; exit probes unchanged.
// V25 open exit, full exploration and three-attempt EEPROM are unchanged.
// Actual obstruction, encoder stall, severe residual/yaw and unverified clearance remain guarded.
// New recovery thresholds are provisional; supervise floor tests.
// Standalone 4x4, V23 motion, three attempts. EEPROM format unchanged.
// New: bounded encoder-tracked exit-marker interruption/recovery and final probe.
/*
  V23: IR thresholds recalibrated using measured maze floor and endpoint border/centre.
  Navigation and full-white stop logic unchanged from V22.
  Assumes all-eight white is unique to the final destination (including startup).
  First all-white sample commands zero PWM; three more samples 15 ms apart confirm.
  Checks startup, stationary navigation, ordinary translation, compensated turns,
  and close-recovery pulses. No false completed-cell update when stopping mid-move.
  Original V21 BFS, turning, wall recovery and safety parameters retained.
  V21: allow a confirmed close side at power-on to enter the existing
  encoder-tracked forward recovery, but only through a confirmed open front.
  No blind startup motion; physical recovery calibration remains required.
  MAZE ROBOT - V20 BOUNDED FORWARD WALL RECOVERY / ORIGINAL TURNS / FULL EXPLORATION
  Arduino Mega 2560 / BTS7960 / HC-SR04 / encoders / MPU6050 / IR A0-A7.
  Starts after gyro calibration and a 3-second delay; no serial commands needed.
  BFS exploration retained with corrected target selection; relative map, encoders and cell size unchanged.
  Fixed U-turn: reverse 5 cm, pivot 180 degrees, forward 5 cm.
  SUPERVISED TEST ONLY: USE_TESTED_TURN_FALLBACK=true restores V3's
  preverified-turn assumption when the provisional geometry rejects a turn.
  This is NOT a clearance measurement. Verify the ENTIRE swept footprint
  and reverse path physically before enabling power, especially at dead ends.
  Set USE_TESTED_TURN_FALLBACK=false for strict modeled-clearance protection.
  No rear sensor; at a starting dead end, the rear exit is inferred ONLY in
  a connected maze after two consistent scans, then measured after rotation.
  START_CORNER_REVERSE_CLEAR is a separate assumption for the unknown rear.
  No blind reverse into a mapped wall. No serial authorization pauses.
  Side checks during all compensation. Slow continuous recovery for safely spaced close walls;
  fixed U-turn reverse retains V3 sync; forward compensation uses wall centring.
  Retry uncertain side observations while stationary before declaring a recovery fault.
  grid-referenced gyro turning and startup wall scan retained from V6.
  Confirmed close obstacle, stalled motor, or gyro fault still stops the robot.
  V11: per-side calibrated references, light control-only filtering, continuous
  deadband, symmetric PWM rounding.
  V12: automatically recheck transient wall faults; V14 replaces soft trend stops.
  Preserve encoder origin and map; no extra untracked movement. Hard gap retained.
  V14: continuous soft wall correction, no stop for centring trend alone.
  Nonzero centred PWM; keep hard clearance, sensor, stall and gyro guards.
  V16: early centring, capped cruise, synchronized encoder startup, signed
  encoder/gyro residual feedback for translations. No change to BFS or fixed
  U-turn sequence. V17 restores original V14 turning settings, including
  the 3 cm side guard and supervised fallback. Neither establishes physical
  clearance. Disable fallback and unknown-rear assumption for unverified paths.
  V18: one unrestricted nearest-unvisited BFS; no rear-direction preference pass.
  Heading-specific bounded rescans; progress logged after each scan.
  Full-exploration test mode records first marker without ending early.
  V19: forward-only predictive side clearance control; no change to turn/compensation
  sequence, map, arrival checks, motor startup sync or hard wall guard.
  V20: optional calibrated close-gap forward recovery with fresh F/L/R checks,
  bounded low-speed pulses and original encoder origin. No blind reverse/pivot.
  V24-4-MEM overrides the old white stop and adds standalone EEPROM; bridge not integrated.
*/
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>
#include <Arduino.h>
#include <EEPROM.h>
#include <stddef.h>
#include <string.h>
// Standalone 4x4 storage: EEPROM 2048..3071.
namespace MazeMemory4 {
constexpr uint8_t MAX_CELLS=16, NO_CELL=255;
constexpr uint8_t COMMITTED=0xA5, VERSION=1;
constexpr uint16_t MAGIC=0x344D;
struct Cell { uint8_t known, wall; }; // low 4 bits only
struct Map {
  uint8_t size, start, startHeading, goal, goalHeading;
  Cell cell[MAX_CELLS]; // unused cells zeroed for 4x4
};
// Both maps use fixed capacity for easy reuse. Two 512-byte EEPROM slots.
struct Route { uint8_t length, direction[MAX_CELLS-1]; };
inline uint8_t directionBit(uint8_t d){return uint8_t(1u<<d);}
inline int neighbor(uint8_t n,uint8_t id,uint8_t d){
  int r=id/n,c=id%n;
  if(d==0)--r; else if(d==1)++c; else if(d==2)++r; else --c;
  return r>=0&&c>=0&&r<n&&c<n ? r*n+c : -1;
}
inline bool open(const Map &m,uint8_t id,uint8_t d){
  int next=neighbor(m.size,id,d);
  if(next<0)return false; // exit is metadata, never a BFS edge
  uint8_t b=directionBit(d),o=directionBit((d+2)&3);
  return (m.cell[id].known&b)&&!(m.cell[id].wall&b)&&
         (m.cell[next].known&o)&&!(m.cell[next].wall&o);
}
// Deterministic shortest number of cell moves, same route for tries 2 and 3.
inline bool shortest(const Map &m,uint8_t source,uint8_t target,Route &out){
  out.length=0;
  if(m.size!=4)return false;
  uint8_t count=m.size*m.size;
  if(source>=count||target>=count)return false;
  uint8_t queue[MAX_CELLS],parent[MAX_CELLS],entered[MAX_CELLS];
  memset(parent,NO_CELL,sizeof(parent));
  uint8_t head=0,tail=0;
  parent[source]=source;queue[tail++]=source;
  while(head<tail&&parent[target]==NO_CELL){
    uint8_t id=queue[head++];
    for(uint8_t d=0;d<4;d++){
      if(!open(m,id,d))continue;
      uint8_t next=uint8_t(neighbor(m.size,id,d));
      if(parent[next]!=NO_CELL)continue;
      parent[next]=id;entered[next]=d;queue[tail++]=next;
    }
  }
  if(parent[target]==NO_CELL)return false;
  for(uint8_t p=target;p!=source;p=parent[p]){
    if(out.length>=sizeof(out.direction))return false;
    out.direction[out.length++]=entered[p];
  }
  for(uint8_t i=0;i<out.length/2;i++){
    uint8_t t=out.direction[i];out.direction[i]=out.direction[out.length-1-i];out.direction[out.length-1-i]=t;
  }
  return true;
}
// Strict validation: all INTERNAL edges classified symmetrically, all cells
// connected. The 4x4 exit must be a boundary edge. Boundary edges are never
// traversed by BFS. The 9x9 goal heading records marker approach direction.
inline bool validMap(const Map &m,uint8_t expected){
  if(m.size!=expected || expected!=4)return false;
  uint8_t count=m.size*m.size;
  if(m.start>=count||m.goal>=count||m.startHeading>3||m.goalHeading>3)return false;
  if(neighbor(m.size,m.goal,m.goalHeading)>=0)return false;
  if(!(m.cell[m.goal].known&directionBit(m.goalHeading)) || (m.cell[m.goal].wall&directionBit(m.goalHeading)))return false;
  for(uint8_t id=0;id<count;id++){
    for(uint8_t d=0;d<4;d++){
      int n=neighbor(m.size,id,d);
      if(n<0)continue;
      uint8_t b=directionBit(d),o=directionBit((d+2)&3);
      if(!(m.cell[id].known&b)||!(m.cell[n].known&o))return false;
      if(bool(m.cell[id].wall&b)!=bool(m.cell[n].wall&o))return false;
    }
  }
  uint8_t queue[MAX_CELLS],seen[MAX_CELLS]={};
  uint8_t head=0,tail=0;seen[m.start]=1;queue[tail++]=m.start;
  while(head<tail){
    uint8_t id=queue[head++];
    for(uint8_t d=0;d<4;d++)if(open(m,id,d)){
      uint8_t n=uint8_t(neighbor(m.size,id,d));
      if(!seen[n]){seen[n]=1;queue[tail++]=n;}
    }
  }
  return tail==count;
}

struct __attribute__((packed)) Record {
  uint16_t magic;
  uint8_t version, completed;
  uint32_t generation;
  Map maze;
  uint32_t elapsedMs[3];
  uint16_t crc;
};
constexpr int SLOT_BYTES=512, BASE=2048;
static_assert(sizeof(Record)+1<=SLOT_BYTES,"EEPROM record too large");
inline uint16_t checksum(const Record &r){
  const uint8_t *p=reinterpret_cast<const uint8_t*>(&r);
  uint16_t crc=0xFFFF;
  for(size_t i=0;i<offsetof(Record,crc);i++){
    crc^=uint16_t(p[i])<<8;
    for(uint8_t k=0;k<8;k++)crc=(crc&0x8000)?uint16_t((crc<<1)^0x1021):uint16_t(crc<<1);
  }
  return crc;
}
class Store {
  Record data_{};
  int8_t slot_=-1;
  bool ready_=false;
  bool readSlot(uint8_t slot,Record &r){
    int base=BASE+slot*SLOT_BYTES;
    if(EEPROM.read(base)!=COMMITTED)return false;
    EEPROM.get(base+1,r);
    return r.magic==MAGIC && r.version==VERSION && r.completed>=1 && r.completed<=3 &&
           r.crc==checksum(r) && validMap(r.maze,4);
  }
  bool save(Record &r){
    if(!ready_)return false;
    r.magic=MAGIC;r.version=VERSION;r.generation=data_.generation+1;r.crc=checksum(r);
    uint8_t next=slot_==0?1:0;int base=BASE+next*SLOT_BYTES;
    EEPROM.update(base,0); EEPROM.put(base+1,r); EEPROM.update(base,COMMITTED);
    Record verify{};
    if(!readSlot(next,verify)||memcmp(&verify,&r,sizeof(r)))return false;
    data_=verify;slot_=next;return true;
  }
 public:
  bool begin(){
    ready_=false;slot_=-1;memset(&data_,0,sizeof(data_));
    if(EEPROM.length()<BASE+2*SLOT_BYTES)return false;
    Record a{},b{};bool va=readSlot(0,a),vb=readSlot(1,b);
    if(!va&&!vb&&(EEPROM.read(BASE)==COMMITTED||EEPROM.read(BASE+SLOT_BYTES)==COMMITTED))return false;
    if(va&&(!vb||int32_t(a.generation-b.generation)>0)){data_=a;slot_=0;}
    else if(vb){data_=b;slot_=1;}
    ready_=true;return true;
  }
  uint8_t nextAttempt()const{return ready_&&data_.completed<3?data_.completed+1:0;}
  uint8_t completed()const{return data_.completed;}
  const Map &map()const{return data_.maze;}
  uint32_t elapsed(uint8_t attempt)const{return attempt>=1&&attempt<=3?data_.elapsedMs[attempt-1]:0;}
  bool finishFirst(const Map &m,uint32_t ms){
    if(nextAttempt()!=1||!validMap(m,4))return false;
    Record r{};r.completed=1;r.maze=m;r.elapsedMs[0]=ms;return save(r);
  }
  bool finishReplay(uint8_t attempt,uint32_t ms){
    if(attempt<2||attempt>3||nextAttempt()!=attempt)return false;
    Record r=data_;r.completed=attempt;r.elapsedMs[attempt-1]=ms;return save(r);
  }
  bool reset(){
    if(EEPROM.length()<BASE+2*SLOT_BYTES)return false;
    EEPROM.update(BASE,0);EEPROM.update(BASE+SLOT_BYTES,0);return begin();
  }
};
} // namespace MazeMemory4


// =============== TEST CONFIGURATION (EDIT) ===============
const uint8_t MAZE_SIZE = 4;
const uint8_t PHYSICAL_CELLS = MAZE_SIZE * MAZE_SIZE;
const uint8_t ROWS = 2 * MAZE_SIZE - 1; // relative coordinate storage only
const uint8_t COLS = ROWS;
// Relative north = robot's physical heading when powered on.
// Relative (0,0) is stored at array index (3,3).
const uint8_t START_ROW = MAZE_SIZE - 1;
const uint8_t START_COL = MAZE_SIZE - 1;
const uint8_t START_HEADING = 0;
// Start solving automatically after power-on calibration and startup delay.
const bool AUTO_START = true;
const unsigned long START_DELAY_MS = 3000;
const unsigned long TRACE_PERIOD_MS = 100;
// Measured sensor geometry.
const float FRONT_SENSOR_TO_AXLE_CM = 3.8f;
const float IR_TO_AXLE_CM = 5.5f;
const float LEFT_CENTER_WALL_CM = 6.75f; // measure each with robot physically centred
const float RIGHT_CENTER_WALL_CM = 6.75f; // independently adjustable for mounting asymmetry
const float CELL_CM = 25.0f;
const float WALL_THICK_CM = 1.0f;
const float FRONT_SAFE_GAP_CM = 4.0f; // caution distance, not the final centre target
const float FRONT_FINAL_GAP_CM = 2.5f; // reference only; not commanded as a stopping distance
const float ARRIVAL_TOL_CM = 0.35f; // small translation agreement tolerance
const float WALL_ARRIVAL_ERROR_CM = 2.0f; // provisional encoder/wall agreement
const float MAX_EARLY_ARRIVAL_CM = 3.5f;
// Supervised experimental assumptions: turn these off if clearance is not verified.
const bool CONNECTED_MAZE_START = true;
const bool USE_TESTED_TURN_FALLBACK = true; // supervised: verify actual full swept clearance
const bool START_CORNER_REVERSE_CLEAR = true; // supervised: verify rear clearance before power-on
const bool USE_MANUAL_CORNER_TURN = true; // restore V3 tested compensated corner sequence
const float TURN_ANGLE_TOL_DEG = 2.5f; // original manual controller tolerance
const float TURN_FRONT_MIN_CM = 3.0f;
const float TURN_SIDE_MIN_CM = 3.0f;
const float WHEEL_OUTER_WIDTH_CM = 18.0f; // previous measurement; verify
const float WHEEL_DIAMETER_CM = 6.3f;
const float IR_ARRAY_WIDTH_CM = 10.0f; // assumed envelope; verify actual protrusions
const float FRONT_SENSOR_WIDTH_CM = 5.0f; // assumed envelope; verify
const float FRONT_CENTER_WALL_CM = 2.5f; // measured reference, not safety limit
const float FRONT_WALL_DETECT_CM = 15.0f;
const float WALL_DETECT_CM = 20.0f;
const float SIDE_FOLLOW_CM = 11.5f;
// A sensor gap is NOT wheel clearance. At 7.5 cm centred, the 18 cm
// wheel span in a 24 cm corridor leaves about 3 cm to either wall.
// A 5 cm reading may leave only 0.5 cm at the wheel: keep a hard floor.
const float SIDE_SAFE_GAP_CM = 4.5f; // V3 hard floor; verify actual sensor-to-body clearance
const float SIDE_SOFT_GAP_CM = 6.1f; // slow continuous recovery instead of a centring fault
const float SIDE_RELEASE_GAP_CM = 6.4f; // hysteresis
const uint8_t WALL_RECHECK_LIMIT = 4; // per translation
const uint8_t WALL_RECHECK_PAIRS = 5; // two consecutive valid safe pairs required
const float COMP_RECOVERY_YAW_DEG = 6.0f; // provisional, keep supervised
const float SIDE_RECOVER_GAP_CM = 7.0f;
const float SIDE_CENTER_DEADBAND_CM = 0.15f;
const float SIDE_FILTER_ALPHA = 0.80f; // new sample weight; control only
const float SIDE_FILTER_JUMP_CM = 2.0f; // bypass smoothing on a geometry change
const float SIDE_YAW_KP = 7.0f; // degrees of requested yaw per cm of lateral error
const float SIDE_MAX_YAW_DEG = 10.0f;
// Forward travel only; these are conservative initial tuning values, not measured clearance.
const float FORWARD_LOOKAHEAD_CM = 7.0f;
const float FORWARD_CAUTION_CM = 6.6f;
const float FORWARD_URGENT_CM = 6.0f;
const float FORWARD_MAX_AWAY_YAW_DEG = 10.0f;
const float FORWARD_ONE_WALL_APPROACH_DEG = 5.0f;
const float FORWARD_MIN_AWAY_TRIM = 8.0f;

const float START_SLOW_DISTANCE_CM = 8.0f;
const float START_MAX_OFFSET_CM = 3.5f;
const float COMP_MAX_YAW_BIAS_DEG = 2.0f; // keep short shifts close to planned path
const unsigned long US_SLOT_MS = 30UL; // F,L,F,R; each side repeats about 120 ms
const float AXLE_OFFSET_CM = 5.0f;
const float CHASSIS_LENGTH_CM = 15.0f;
const float CHASSIS_WIDTH_CM = 17.5f;
const float FRONT_SENSOR_TO_CHASSIS_CM = 9.0f;
const float TURN_MARGIN_CM = 0.6f; // provisional, includes tracking uncertainty

// Close-gap recovery is not licensed by an ultrasonic reading alone.
// Measure these offsets / footprint and validate pulse overshoot on a bench
// before setting VERIFIED=true. Positive longitudinal offset is FORWARD of axle.
const bool CLOSE_RECOVERY_GEOMETRY_VERIFIED = false;
const float CLOSE_LEFT_SENSOR_FORWARD_CM = 0.0f; // REPLACE with measured value
const float CLOSE_RIGHT_SENSOR_FORWARD_CM = 0.0f; // REPLACE with measured value
const float CLOSE_LEFT_SENSOR_INBOARD_CM = 3.75f; // inferred from 24 cm clear corridor
const float CLOSE_RIGHT_SENSOR_INBOARD_CM = 3.75f; // measure face to outermost body edge
const float CLOSE_BODY_FORWARD_CM = 5.5f; // verify all protrusions
const float CLOSE_BODY_REAR_CM = 12.5f; // verify all protrusions
const float CLOSE_BODY_MARGIN_CM = 0.35f; // includes desired reserve; increase after measurement
const float CLOSE_YAW_RESERVE_DEG = 1.0f; // must exceed measured pulse/coast overshoot
const float CLOSE_TRAVEL_RESERVE_CM = 0.8f; // must exceed pulse plus coasting travel
const float CLOSE_PULSE_CM = 0.35f;
const unsigned long CLOSE_PULSE_MS = 80UL;
const float CLOSE_MAX_TRAVEL_CM = 5.0f;
const unsigned long CLOSE_MAX_MS = 14000UL;
const float CLOSE_RELEASE_CM = 4.7f;
const int CLOSE_BASE_PWM = 50; // verify both wheels start reliably at this PWM
const int CLOSE_TRIM_MAX = 5;


const float LEFT_TICKS_PER_CM = 23.50f;   // verify with CHANGE interrupt
const float RIGHT_TICKS_PER_CM = 23.36f;
// Robot PWM (adjust only after testing straight and turns).
const int NAV_PWM = 60, NAV_SLOW_PWM = 55; // original compensation and ordinary travel
const int NAV_CRUISE_PWM = 65; // stable, clear travel only
const int NAV_CENTERED_PWM = 55; // nonzero, conservative speed in narrow corridors
const float SPEED_MIN_SIDE_CM = 6.5f;
const float SPEED_MIN_FRONT_CM = 15.0f;
const float SPEED_MAX_CENTER_ERROR_CM = 0.5f;
const float SPEED_MAX_YAW_ERROR_DEG = 3.0f;
const int SIDE_RECOVER_PWM = NAV_SLOW_PWM;
const int TURN_PWM = 63, TURN_SLOW_PWM = 40; // restore V3 tested torque; slow earlier
const float HEADING_KP = 2.2f, ENCODER_KP = 2.3f, WALL_KP = 5.0f;
const int MAX_TRIM = 13;
const int MIN_MOVING_PWM = 45; // provisional: measure minimum on floor in both directions
const int START_PWM = 70; // tested forward; reverse is provisional
const float START_LEAD_CM = 0.40f;
const float START_CONFIRM_CM = 0.22f;
const float WHEEL_TRACK_CM = 15.5f;
const float ENC_RESIDUAL_KP = 2.0f;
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
// Midpoints of the measured white and black values, rounded per channel.
const int IR_THRESHOLDS[8]={690,665,665,665,660,610,600,615};
const uint8_t FINAL_WHITE_SAMPLES=4; // initial sample + three confirmations
const unsigned long FINAL_WHITE_SAMPLE_MS=15UL;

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

// Startup only: keep the early wheel from travelling far while the lagging
// wheel starts. Counts are never reset; normal safety checks stay active.
// No boost once both wheels have reported travel. A stalled wheel still faults.
struct StartSync { bool complete; };
struct MotorPair { int l,r; };
MotorPair translationPWM(StartSync &sync,int sign,int base,float trim,float dl,float dr){
  if(!sync.complete){
    if(dl>=START_CONFIRM_CM && dr>=START_CONFIRM_CM) sync.complete=true;
    else {
      int l=START_PWM,r=START_PWM;
      if(dl-dr>=START_LEAD_CM)l=0;
      if(dr-dl>=START_LEAD_CM)r=0;
      return {sign*l,sign*r};
    }
  }
  int t=(int)roundf(trim);
  int l=constrain(base+sign*t,MIN_MOVING_PWM,75);
  int r=constrain(base-sign*t,MIN_MOVING_PWM,75);
  return {sign*l,sign*r};
}
// Differential wheel travel should agree with measured rotation. Do not
// cancel intentional steering: compensate only the encoder/gyro discrepancy.
float encoderResidual(float dl,float dr,int sign,float yawChange){
  return sign*(dl-dr)-WHEEL_TRACK_CM*yawChange*0.01745329252f;
}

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
  for(int k=0;k<3;k++) {float d=singlePing(trig,echo);if(d>1.0f&&d<250.0f)a[n++]=d;delay(60);updateGyro();}
  if(n<2)return -1.0f;
  if(n==2){
    if(fabs(a[0]-a[1])>5.0f)return -1.0f;
    return (a[0]+a[1])*0.5f;
  }
  if(a[0]>a[1]){float t=a[0];a[0]=a[1];a[1]=t;}
  if(a[1]>a[2]){float t=a[1];a[1]=a[2];a[2]=t;}
  if(a[0]>a[1]){float t=a[0];a[0]=a[1];a[1]=t;}
  return a[1];
}

// Passage classification is not precision ranging. Far echoes may differ by
// more than 5 cm yet agree that a passage is open. Missing echoes are unknown.
// Require at least two valid, same-class readings, with no contradictory echo.
float classifySamples(const float *a, uint8_t n, float threshold){
  uint8_t nearCount=0, farCount=0;
  float nearSum=0,farSum=0;
  for(uint8_t i=0;i<n;i++){
    if(a[i]<=1.0f || a[i]>=250.0f)continue;
    if(a[i]<threshold){++nearCount;nearSum+=a[i];}
    else {++farCount;farSum+=a[i];}
  }
  if(nearCount>=2 && farCount==0)return nearSum/nearCount;
  if(farCount>=2 && nearCount==0)return farSum/farCount;
  return -1.0f;
}
float scanPassage(uint8_t trig,uint8_t echo,float threshold,char name){
  float samples[5];
  Serial.print(name);Serial.print(F(" raw cm:"));
  for(uint8_t k=0;k<5;k++){
    samples[k]=singlePing(trig,echo);
    Serial.print(' ');Serial.print(samples[k]);
    delay(60);updateGyro();
  }
  float d=classifySamples(samples,5,threshold);
  Serial.print(F(" | threshold="));Serial.print(threshold);
  Serial.print(F(" | result="));Serial.print(d);
  Serial.print(F(" | "));
  Serial.println(d<=0?F("UNKNOWN"):d<threshold?F("WALL"):F("OPEN"));
  return d;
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
// Physical traversal evidence is separate from an ultrasonic or operator-open edge.
uint8_t travelled[N_CELLS];
// Remember rejected turn transitions for each cell and heading to avoid bouncing.
uint8_t rejectedTurns[N_CELLS][4];
uint8_t scanAttempts[N_CELLS][4]; // bounded rescans per arrival heading
const uint16_t NAV_STATES=N_CELLS*4;
uint8_t navQueue[NAV_STATES], navSeen[NAV_STATES], navFirst[NAV_STATES];
static_assert(NAV_STATES<255,"navigation state indices must fit uint8_t");
uint8_t queueArr[N_CELLS],seen[N_CELLS];
int8_t parentCell[N_CELLS],fromDirection[N_CELLS];
uint8_t route[N_CELLS];
char optimizedMoves[N_CELLS+1];
uint8_t optimizedLength=0;
uint8_t visitedCount=0;
uint16_t completedMoves=0;
const uint16_t MAX_CELL_MOVES=256;
int minRow=START_ROW,maxRow=START_ROW,minCol=START_COL,maxCol=START_COL;
bool inferredStartRear=false;
// Signed displacement of chassis centre along current heading from logical cell centre.
float cellOffsetCm=0.0f;
uint8_t liveOpenMask=0, liveUnknownMask=0;
bool started=false, done=false, failed=false;
bool destinationReached=false;
bool traceEnabled=true;
MazeMemory4::Store memory4;
MazeMemory4::Map learned4{};
MazeMemory4::Route plannedRoute{};
uint8_t runAttempt=0,routeIndex=0;
bool routeActive=false,exitFacing=false,exitVerified=false;
int exitRow=-1,exitCol=-1;
uint8_t exitDir=0;
uint8_t observedOpen[N_CELLS]={};
uint32_t runStartMs=0;
// V23 logical centre is chassis centre, axle 5 cm ahead, IR 5.5 cm ahead of axle.
// Marker assumed at exit boundary, visible at centre when facing out.
const float MARKER_FORWARD_CM=AXLE_OFFSET_CM+IR_TO_AXLE_CM;
const float MARKER_EDGE_WINDOW_CM=5.0f;
bool markerForward=false,markerStationary=false;
bool exitInterruptedMove=false,exitProbe=false;
// Maximum calibrated logical centre offset at which a boundary marker may
// be associated with the current cell. This is NOT an extra cell traversal.
const float EXIT_PROBE_MAX_OFFSET_CM=CELL_CM*0.5f-MARKER_FORWARD_CM+MARKER_EDGE_WINDOW_CM;
const float EXIT_RETREAT_TOL_CM=0.5f;
const float EXIT_RECOVERY_MAX_YAW_DEG=3.0f;
uint32_t markerL0=0,markerR0=0;
float markerOffset=0;
void die(const __FlashStringHelper *msg);
bool possibleCell(int r,int c);
bool inBounds(int r,int c);
uint8_t idAt(int r,int c);
uint8_t dirBit(uint8_t d);
void setEdge(int r,int c,uint8_t d,bool wall);
bool isExitEdge(int r,int c,uint8_t d){return r==exitRow && c==exitCol && d==exitDir;}
bool exitConsistent(int r,int c,uint8_t d){
  if(!possibleCell(r,c))return false;
  if(d==0 && (r>minRow || maxRow-r>=MAZE_SIZE))return false;
  if(d==2 && (r<maxRow || r-minRow>=MAZE_SIZE))return false;
  if(d==3 && (c>minCol || maxCol-c>=MAZE_SIZE))return false;
  if(d==1 && (c<maxCol || c-minCol>=MAZE_SIZE))return false;
  int nr=r+DR[d],nc=c+DC[d];
  if(inBounds(nr,nc) && grid[idAt(nr,nc)].visited)return false;
  return true;
}
bool rememberExit(int r,int c,uint8_t d,bool verified){
  if(exitRow>=0 && !isExitEdge(r,c,d))return false;
  if(!exitConsistent(r,c,d))return false;
  exitRow=r;exitCol=c;exitDir=d;exitVerified|=verified;
  // Graph edge is blocked; observed physical opening is retained separately.
  setEdge(r,c,d,true);
  if(r==rowPos && c==colPos)liveOpenMask&=uint8_t(~dirBit(d));
  Serial.print(F("EXIT SAVED (relative): "));Serial.print(r-START_ROW);Serial.print(',');Serial.print(c-START_COL);
  Serial.print(F(" direction="));Serial.println(DIR_LABEL[d]);
  if(runAttempt==1&&!routeActive){
    Serial.print(F("OPEN EXIT RECORDED; continue exploration. Visited="));
    Serial.print(visitedCount);Serial.println(F("/16; EEPROM not advanced"));
  }
  return true;
}

// A serial 'x' abort is checked inside motion loops, not only between cells.
bool serialAbort(){
  while(Serial.available()) {
    char ch=Serial.read();
    if(ch=='x'||ch=='X') {
      haltMotors();failed=true;started=false;Serial.println(F("EMERGENCY STOP: motor motion aborted; switch off; reposition before restarting"));return true;
    }
    if(ch=='d'||ch=='D'){traceEnabled=!traceEnabled;Serial.print(F("TRACE="));Serial.println(traceEnabled?1:0);}
    else if(ch!='\r' && ch!='\n' && ch!=' ')Serial.println(F("Busy: only x (abort) and d (trace) accepted during movement"));
  }
  return false;
}

// =============== FULL WHITE FINAL DESTINATION ===============
uint8_t irBlackCount(){
  uint8_t count=0;
  for(uint8_t i=0;i<8;i++){
    if(analogRead(IR_PINS[i])>=IR_THRESHOLDS[i])++count;
  }
  return count;
}
// Only evaluate marker in a known straight-motion or stationary pose.
// Turns/compensation retain their original motion algorithms; marker association
// is disabled there because heading/position are not settled.
bool stopAtFinalWhite(){
  if(destinationReached||failed){haltMotors();return true;}
  if(!markerForward&&!markerStationary)return false;
  if(irBlackCount()!=0)return false;
  if(markerForward && exitRow>=0 && !exitProbe){
    // Already found: no repeated white-confirmation pauses on internal travel; verify stationary at exit.
    return false;
  }
  haltMotors();
  for(uint8_t i=1;i<FINAL_WHITE_SAMPLES;i++){
    delay(FINAL_WHITE_SAMPLE_MS);updateGyro();
    if(serialAbort()||!gyroGood){die(F("Marker confirmation interrupted"));return true;}
    if(irBlackCount()!=0)return false;
  }
  float displacement=cellOffsetCm;
  if(markerForward){uint32_t l,r;takeTicks(l,r);displacement=markerOffset+((l-markerL0)/LEFT_TICKS_PER_CM+(r-markerR0)/RIGHT_TICKS_PER_CM)*0.5f;}
  // Nearest forward cell boundary to sensor projection. Only a boundary
  // marker aligned with current travel is supported, not arbitrary white floor.
  float sensor=displacement+MARKER_FORWARD_CM;
  int step=(int)roundf((sensor-CELL_CM*0.5f)/CELL_CM);
  if(step<0||step>1||fabs(sensor-(step+0.5f)*CELL_CM)>MARKER_EDGE_WINDOW_CM){
    die(F("White marker outside calibrated exit window"));return true;
  }
  int r=int(rowPos)+step*DR[heading],c=int(colPos)+step*DC[heading];
  // Final bounded approach: stop on the confirmed marker, never commit a cell.
  if(exitProbe){
    if(step!=0 || !isExitEdge(r,c,heading)){die(F("Marker outside saved exit pose"));return true;}
    exitVerified=true;haltMotors();return true;
  }
  // First detection during outward travel: interrupt this move, retain its
  // encoder origin, and recover to the SAME logical cell before exploring.
  if(markerForward && step==0){
    if(runAttempt!=1 || routeActive || !(observedOpen[idAt(rowPos,colPos)]&dirBit(heading)) ||
       !rememberExit(r,c,heading,true)){
      die(F("Unconfirmed exit during outward travel"));return true;
    }
    exitInterruptedMove=true;haltMotors();return true;
  }
  if(routeActive){
    if(!isExitEdge(r,c,heading)){die(F("Unexpected white marker on saved route"));return true;}
    if(exitFacing && markerStationary){exitVerified=true;return false;}
    return false;
  }
  if(exitRow<0){
    if(markerStationary && !(observedOpen[idAt(rowPos,colPos)]&dirBit(heading))){die(F("White marker without confirmed open front"));return true;}
    if(!rememberExit(r,c,heading,true)){die(F("Marker not consistent with maze boundary"));return true;}
  }else if(!isExitEdge(r,c,heading)){
    die(F("Conflicting exit marker"));return true;
  }
  return false;
}
bool checkStationaryMarker(){
  markerStationary=true;bool stop=stopAtFinalWhite();markerStationary=false;return stop;
}

bool inBounds(int r,int c){return r>=0&&r<ROWS&&c>=0&&c<COLS;}
// The physical maze can span at most four consecutive rows and columns.
// Never infer a physical boundary merely from the array origin.
bool possibleCell(int r,int c){
  if(!inBounds(r,c))return false;
  if(exitRow>=0){
    if(exitDir==0 && (r<exitRow || r>=exitRow+MAZE_SIZE))return false;
    if(exitDir==2 && (r>exitRow || r<=exitRow-MAZE_SIZE))return false;
    if(exitDir==3 && (c<exitCol || c>=exitCol+MAZE_SIZE))return false;
    if(exitDir==1 && (c>exitCol || c<=exitCol-MAZE_SIZE))return false;
  }
  return max(maxRow,r)-min(minRow,r)<MAZE_SIZE &&
         max(maxCol,c)-min(minCol,c)<MAZE_SIZE;
}
uint8_t idAt(int r,int c){return uint8_t(r*COLS+c);}
uint8_t dirBit(uint8_t d){return (uint8_t)(1u<<d);}
uint8_t opp(uint8_t d){return (d+2)&3;}
void die(const __FlashStringHelper *msg){haltMotors();if(destinationReached)return;failed=true;started=false;Serial.print(F("FAULT: "));Serial.println(msg);}
void setEdge(int r,int c,uint8_t d,bool wall) {
  if(!inBounds(r,c))return;
  int nr=r+DR[d],nc=c+DC[d];
  if(isExitEdge(r,c,d)||!possibleCell(nr,nc))wall=true; // outside possible physical 4x4 extent
  uint8_t id=idAt(r,c),bit=dirBit(d);
  // Fresh valid observations replace stale classifications, symmetrically.
  grid[id].known|=bit;
  if(wall)grid[id].wall|=bit;else grid[id].wall&=(uint8_t)~bit;
  if(!inBounds(nr,nc))return;
  uint8_t ni=idAt(nr,nc),ob=dirBit(opp(d));
  grid[ni].known|=ob;
  if(wall)grid[ni].wall|=ob;else grid[ni].wall&=(uint8_t)~ob;
}
bool isOpen(int r,int c,uint8_t d){
  if(isExitEdge(r,c,d))return exitFacing && (observedOpen[idAt(r,c)]&dirBit(d));
  int nr=r+DR[d],nc=c+DC[d];
  if(!possibleCell(r,c)||!possibleCell(nr,nc))return false;
  uint8_t id=idAt(r,c),bit=dirBit(d);
  return (grid[id].known&bit)&&!(grid[id].wall&bit);
}
bool wasTraversed(int r,int c,uint8_t d){
  return isOpen(r,c,d) && (travelled[idAt(r,c)] & dirBit(d));
}
void markTraversed(int r,int c,uint8_t d){
  int nr=r+DR[d],nc=c+DC[d];
  if(!inBounds(r,c)||!inBounds(nr,nc))return;
  travelled[idAt(r,c)]|=dirBit(d);
  travelled[idAt(nr,nc)]|=dirBit(opp(d));
}
void resetGrid(){
  memset(travelled,0,sizeof(travelled));memset(rejectedTurns,0,sizeof(rejectedTurns));
  memset(scanAttempts,0,sizeof(scanAttempts));
  memset(grid,0,sizeof(grid));rowPos=START_ROW;colPos=START_COL;heading=START_HEADING;
  visitedCount=0;completedMoves=0;done=false;failed=false;started=false;destinationReached=false;cellOffsetCm=0;liveOpenMask=liveUnknownMask=0;
  minRow=maxRow=START_ROW;minCol=maxCol=START_COL;
  inferredStartRear=false;optimizedLength=0;optimizedMoves[0]=0;
  exitRow=exitCol=-1;exitDir=0;exitFacing=exitVerified=routeActive=false;
  markerForward=markerStationary=exitInterruptedMove=exitProbe=false;routeIndex=0;
  memset(observedOpen,0,sizeof(observedOpen));
  // No physical boundaries are presumed at power-on.
  // Virtual limits and inferred 4-cell extents are enforced by possibleCell().
}

// +yaw means RIGHT / clockwise based on gyro calibration sign.
bool turnBy(float degrees, bool guardCorner=false, bool gridTarget=false, bool uturnControl=false) {
  if(!gyroGood || stopAtFinalWhite())return false;
  updateGyro();float goal=yawDeg+degrees;
  if(gridTarget){
    const float nominal=heading*90.0f+degrees;
    goal=nominal+360.0f*roundf((goal-nominal)/360.0f);
  }
  unsigned long t0=millis(),settling=0,lastGuard=0,lastTrace=0;
  float guardDistance=-1; int guardIndex=-1;
  Serial.print(F("TURN BEGIN deg="));Serial.print(degrees);Serial.print(F(" guard="));Serial.println(guardCorner?1:0);
  uint8_t guardSensor=0;
  while(millis()-t0<TURN_TIMEOUT_MS*(fabs(degrees)>=180.0f?2UL:1UL)){
    if(serialAbort() || stopAtFinalWhite())return false;
    updateGyro();if(!gyroGood){haltMotors();return false;}
    if(guardCorner && (lastGuard==0 || millis()-lastGuard>=60)){
      uint8_t trig,echo; float limit;
      if(guardSensor==0){trig=FRONT_TRIG;echo=FRONT_ECHO;limit=TURN_FRONT_MIN_CM;}
      else if(guardSensor==1){trig=LEFT_TRIG;echo=LEFT_ECHO;limit=TURN_SIDE_MIN_CM;}
      else {trig=RIGHT_TRIG;echo=RIGHT_ECHO;limit=TURN_SIDE_MIN_CM;}
      float d=singlePing(trig,echo);guardDistance=d;guardIndex=guardSensor;
      if(d>0 && d<limit){
        // Stop immediately, then distinguish an isolated echo from a persistent hazard.
        // Never continue on an unknown or still-close confirmation.
        haltMotors();settling=0;updateGyro();delay(60);updateGyro();
        float confirmed=filteredPing(trig,echo);
        if(confirmed<=0 || confirmed<limit){
          Serial.print(F("TURN STOP sensor F/L/R index="));Serial.print(guardSensor);
          Serial.print(F(" first cm="));Serial.print(d);
          Serial.print(F(" confirmed cm="));Serial.println(confirmed);
          return false;
        }
        Serial.println(F("TURN: isolated close echo cleared"));
      }
      guardSensor=(guardSensor+1)%3;lastGuard=millis();
      updateGyro();if(!gyroGood || serialAbort()){haltMotors();return false;}
    }
    float error=goal-yawDeg;
    if(traceEnabled && (lastTrace==0 || millis()-lastTrace>=TRACE_PERIOD_MS)){
      lastTrace=millis();Serial.print(F("TURN yaw/goal/error="));Serial.print(yawDeg);Serial.print('/');Serial.print(goal);Serial.print('/');Serial.print(error);
      Serial.print(F(" guard index/cm="));Serial.print(guardIndex);Serial.print('/');Serial.println(guardDistance);
    }
    if(fabs(error)<TURN_ANGLE_TOL_DEG) {
      haltMotors();if(!settling)settling=millis();
      if(millis()-settling>90){Serial.print(F("TURN OK final yaw="));Serial.println(yawDeg);return true;}
    }else{
      settling=0;int pwm=(fabs(error)>(uturnControl?22.0f:35.0f))?TURN_PWM:TURN_SLOW_PWM;
      if(stopAtFinalWhite())return false;
      if(error>0)drive(pwm,-pwm);else drive(-pwm,pwm);
    }
    delay(3);
  }
  haltMotors();Serial.println(F("TURN STOP: gyro angle timeout"));return false;
}
// =============== LOCAL TURN PLANNER ===============
// Axle pose in maze coordinates (x east, y south, yaw clockwise from north).
// Check individual rectangles for chassis, wheels and sensor protrusions.
// Wall segments are inflated for wall thickness, tracking and sampled sweep error.
// Unknown edges remain obstacles in this planner. The supervised manual
// corner routine below is a separate, explicitly enabled exception.
struct Pose { float x,y,a; };
struct WallBox { float x,y,hx,hy; };
WallBox localWalls[40];
uint8_t wallCount=0;
const float STEP_CM=2.5f;
const int8_t PN=13, PC=6;
const uint16_t NST=PN*PN*8;
const uint8_t NONE=255, ROOT=254;
uint8_t pred[NST]; // action used to enter this state
uint16_t work[NST]; // BFS queue, then reversed action list
uint16_t planLength=0;
float planEntryCm=0; // checked translation from actual axle pose onto lattice
const int8_t SX[8]={0,1,1,1,0,-1,-1,-1};
const int8_t SY[8]={-1,-1,0,1,1,1,0,-1};
float cellX(){return (colPos+0.5f)*CELL_CM;}
float cellY(){return (rowPos+0.5f)*CELL_CM;}
float radiansLocal(float d){return d*0.01745329252f;}
bool physicalOpen(int r,int c,uint8_t d){
  if(!inBounds(r,c))return false;
  if(isExitEdge(r,c,d))return (observedOpen[idAt(r,c)]&dirBit(d))!=0;
  return isOpen(r,c,d);
}
void buildTurnWalls(){
  wallCount=0;
  const float h=WALL_THICK_CM*0.5f+TURN_MARGIN_CM+0.30f;
  // The axle lattice extends +/-15 cm, and the robot radius is <16 cm.
  // A 3x3 patch around the current cell includes every wall in that sweep.
  // It uses at most 24 wall segments, independent of the 7x7 storage size.
  int r0=max(0,int(rowPos)-1),r1=min(int(ROWS)-1,int(rowPos)+1);
  int c0=max(0,int(colPos)-1),c1=min(int(COLS)-1,int(colPos)+1);
  for(int r=r0;r<=r1+1;r++)for(int c=c0;c<=c1;c++){
    if((r<ROWS && physicalOpen(r,c,0)) || (r>0 && physicalOpen(r-1,c,2)))continue;
    localWalls[wallCount++]={(c+0.5f)*CELL_CM,r*CELL_CM,CELL_CM*0.5f+h,h};
  }
  for(int r=r0;r<=r1;r++)for(int c=c0;c<=c1+1;c++){
    if((c<COLS && physicalOpen(r,c,3)) || (c>0 && physicalOpen(r,c-1,1)))continue;
    localWalls[wallCount++]={c*CELL_CM,(r+0.5f)*CELL_CM,h,CELL_CM*0.5f+h};
  }
}
// Separating axis test: oriented robot rectangle versus axis-aligned wall box.
bool boxClear(float x,float y,float fx,float fy,float lo,float hi,float width){
  float along=(lo+hi)*0.5f, u=(hi-lo)*0.5f,v=width*0.5f;
  x+=along*fx;y+=along*fy;
  float ax=fabs(fx),ay=fabs(fy);
  for(uint8_t i=0;i<wallCount;i++){
    const WallBox &w=localWalls[i];float dx=w.x-x,dy=w.y-y;
    if(fabs(dx)>w.hx+u*ax+v*ay || fabs(dy)>w.hy+u*ay+v*ax)continue;
    if(fabs(dx*fx+dy*fy)>u+w.hx*ax+w.hy*ay)continue;
    if(fabs(-dx*fy+dy*fx)>v+w.hx*ay+w.hy*ax)continue;
    return false;
  }
  return true;
}
bool poseClear(const Pose &p){
  float t=radiansLocal(p.a),fx=sinf(t),fy=-cosf(t);
  return boxClear(p.x,p.y,fx,fy,-CHASSIS_LENGTH_CM*0.5f-AXLE_OFFSET_CM,CHASSIS_LENGTH_CM*0.5f-AXLE_OFFSET_CM,CHASSIS_WIDTH_CM)
      && boxClear(p.x,p.y,fx,fy,-WHEEL_DIAMETER_CM*0.5f,WHEEL_DIAMETER_CM*0.5f,WHEEL_OUTER_WIDTH_CM)
      && boxClear(p.x,p.y,fx,fy,CHASSIS_LENGTH_CM*0.5f-AXLE_OFFSET_CM,FRONT_SENSOR_TO_CHASSIS_CM-AXLE_OFFSET_CM,FRONT_SENSOR_WIDTH_CM)
      && boxClear(p.x,p.y,fx,fy,CHASSIS_LENGTH_CM*0.5f-AXLE_OFFSET_CM,IR_TO_AXLE_CM,IR_ARRAY_WIDTH_CM);
}
bool sweepClear(const Pose &a,const Pose &b){
  float d=hypotf(b.x-a.x,b.y-a.y),da=fabs(b.a-a.a);
  int n=max(1,(int)ceilf(max(d/0.5f,da/2.0f)));
  for(int i=0;i<=n;i++){
    float f=float(i)/n;
    Pose p={a.x+(b.x-a.x)*f,a.y+(b.y-a.y)*f,a.a+(b.a-a.a)*f};
    if(!poseClear(p))return false;
  }
  return true;
}
uint16_t stateId(int x,int y,int h){return (uint16_t)((y*PN+x)*8+h);}
void decodeState(uint16_t id,int &x,int &y,int &h){h=id%8;id/=8;x=id%PN;y=id/PN;}
Pose statePose(int x,int y,int h){return {cellX()+(x-PC)*STEP_CM,cellY()+(y-PC)*STEP_CM,h*45.0f};}
// Actions 0 forward, 1 reverse, 2 clockwise 45, 3 counterclockwise 45.
bool nextState(uint16_t id,uint8_t action,uint16_t &next,bool check){
  int x,y,h;decodeState(id,x,y,h);int nx=x,ny=y,nh=h;
  Pose a=statePose(x,y,h),b=a;
  if(action<2){int k=action==0?1:-1;nx+=k*SX[h];ny+=k*SY[h];}
  else nh=(h+(action==2?1:7))%8;
  if(nx<0||nx>=PN||ny<0||ny>=PN)return false;
  next=stateId(nx,ny,nh);
  b=statePose(nx,ny,nh);
  if(action>=2)b.a=a.a+(action==2?45.0f:-45.0f);
  return !check || sweepClear(a,b);
}
// Fast exact compensated turn first, then bounded pose-space BFS if needed.
// The grid is local +/-15 cm, 2.5 cm translations, 45-degree headings.
// Search is incomplete: failure means stop or choose a different mapped path.
bool directTurnClear(float degrees){
  float a=heading*90.0f,t=radiansLocal(a),u=radiansLocal(a+degrees);
  Pose p={cellX()+(AXLE_OFFSET_CM+cellOffsetCm)*sinf(t),cellY()-(AXLE_OFFSET_CM+cellOffsetCm)*cosf(t),a};
  Pose q={cellX(),cellY(),a},r={cellX(),cellY(),a+degrees};
  Pose z={cellX()+AXLE_OFFSET_CM*sinf(u),cellY()-AXLE_OFFSET_CM*cosf(u),a+degrees};
  return sweepClear(p,q)&&sweepClear(q,r)&&sweepClear(r,z);
}
bool planTurn(uint8_t wanted){
  planLength=0;planEntryCm=0;buildTurnWalls();
  int h0=heading*2,h1=wanted*2;
  // Enter the lattice from the measured short-arrival pose. Prefer reversing
  // to the nearest node so a 4 cm front stop never demands moving closer.
  if(fabs(AXLE_OFFSET_CM-2*STEP_CM)>0.01f)return false;
  float actual=AXLE_OFFSET_CM+cellOffsetCm;
  int k=(int)floorf(actual/STEP_CM+0.00001f);
  int x0=PC+k*SX[h0],y0=PC+k*SY[h0];
  if(x0<0||x0>=PN||y0<0||y0>=PN)return false;
  Pose actualPose={cellX()+actual*SX[h0],cellY()+actual*SY[h0],heading*90.0f};
  Pose entryPose=statePose(x0,y0,h0);
  if(!sweepClear(actualPose,entryPose)){Serial.println(F("PLAN REJECT: actual pose or entry translation intersects modeled wall"));return false;}
  planEntryCm=k*STEP_CM-actual;
  uint16_t src=stateId(x0,y0,h0);
  uint16_t dst=stateId(PC+2*SX[h1],PC+2*SY[h1],h1);
  memset(pred,NONE,sizeof(pred));pred[src]=ROOT;
  uint16_t first=0,last=0;work[last++]=src;
  unsigned long begin=millis();
  while(first<last && pred[dst]==NONE){
    if(serialAbort() || millis()-begin>12000UL){Serial.println(F("PLAN: timeout/abort"));return false;}
    updateGyro();if(!gyroGood)return false;
    uint16_t id=work[first++];
    for(uint8_t a=0;a<4;a++){
      uint16_t n;if(!nextState(id,a,n,false)||pred[n]!=NONE)continue;
      if(!nextState(id,a,n,true))continue;
      pred[n]=a;work[last++]=n;
    }
  }
  Serial.print(F("PLAN states="));Serial.print(last);Serial.print(F(" elapsed ms="));Serial.println(millis()-begin);
  if(pred[dst]==NONE){Serial.println(F("PLAN REJECT: no reachable goal pose"));return false;}
  // Reconstruct by applying the inverse action, reusing queue storage.
  for(uint16_t id=dst;id!=src;){
    uint8_t a=pred[id];uint16_t prev;
    if(a>3 || planLength>=NST || !nextState(id,a^1,prev,false))return false;
    work[planLength++]=a;id=prev;
  }
  return true;
}
// Translation safety for compensation. No advance into an obstacle.
// 4 cm is the operational front stop; 2.5 cm is only the centre reference.
bool frontApproachOK(float front){
  if(front<=0)return false;
  if(front<FRONT_SAFE_GAP_CM)return false;
  return true;
}
// Side error uses forward-facing sensor coordinates. Reverse travel negates yaw bias.
// Positive yaw/trim steers right. A close left wall must yield positive bias.
struct SideCorrection { float errorCm, yawBias; bool slow; };
// Do not smooth raw readings used for collision checks, mapping, or recovery.
// Reset on openings, missing echoes and large jumps; never carry a wall across a doorway.
float updateSideEstimate(float previous,float raw){
  if(raw<=0 || raw>=SIDE_FOLLOW_CM)return raw;
  if(previous<=0 || previous>=SIDE_FOLLOW_CM || fabs(raw-previous)>=SIDE_FILTER_JUMP_CM)return raw;
  // Respond immediately to a close wall; smooth ordinary measurement noise.
  if(raw<SIDE_SOFT_GAP_CM)return raw;
  return previous+SIDE_FILTER_ALPHA*(raw-previous);
}
SideCorrection sideCorrection(float left,float right){
  bool lw=left>0 && left<SIDE_FOLLOW_CM;
  bool rw=right>0 && right<SIDE_FOLLOW_CM;
  float error=0;
  if(lw && rw)error=((LEFT_CENTER_WALL_CM-left)+(right-RIGHT_CENTER_WALL_CM))*0.5f;
  else if(lw)error=LEFT_CENTER_WALL_CM-left;
  else if(rw)error=right-RIGHT_CENTER_WALL_CM;
  // Continuous deadband: no step in steering at the noise threshold.
  // When one wall is in the early recovery zone, prioritize its clearance.
  if(lw && left<SIDE_SOFT_GAP_CM && (!rw || right>=SIDE_SOFT_GAP_CM))
    error=max(error,LEFT_CENTER_WALL_CM-left);
  if(rw && right<SIDE_SOFT_GAP_CM && (!lw || left>=SIDE_SOFT_GAP_CM))
    error=min(error,right-RIGHT_CENTER_WALL_CM);
  float effective=max(0.0f,fabs(error)-SIDE_CENTER_DEADBAND_CM);
  if(error<0)effective=-effective;
  bool near=(lw && left<SIDE_RECOVER_GAP_CM)||(rw && right<SIDE_RECOVER_GAP_CM);
  float bias=constrain(SIDE_YAW_KP*effective,-SIDE_MAX_YAW_DEG,SIDE_MAX_YAW_DEG);
  return {error,bias,near};
}

// Continuous correction uses the existing translation, not extra untracked moves.
// A fluctuating or slowly improving centre error is NOT a motion fault.
// Hard gaps, conflicting close walls and unavailable recovery readings remain guarded.
struct WallRecovery {
  bool active;
  bool leftSide;
  uint8_t rechecks;
};
enum WallIssue : uint8_t { WALL_OK, WALL_HARD, WALL_UNKNOWN, WALL_BOTH_CLOSE };
WallIssue wallIssue(const WallRecovery &w,float left,float right){
  if((left>0 && left<SIDE_SAFE_GAP_CM) || (right>0 && right<SIDE_SAFE_GAP_CM))return WALL_HARD;
  const bool closeL=left>0 && left<SIDE_SOFT_GAP_CM;
  const bool closeR=right>0 && right<SIDE_SOFT_GAP_CM;
  if(closeL && closeR)return WALL_BOTH_CLOSE;
  if((closeL||closeR||w.active) && (left<=0||right<=0))return WALL_UNKNOWN;
  return WALL_OK;
}
void beginWallRecovery(WallRecovery &w,bool leftSide){
  w.active=true;w.leftSide=leftSide;
  Serial.print(F("AUTO WALL RECOVERY: steer away from "));Serial.println(leftSide?F("LEFT"):F("RIGHT"));
}
bool updateWallRecovery(WallRecovery &w,float left,float right){
  if(wallIssue(w,left,right)!=WALL_OK)return false;
  const bool closeL=left>0 && left<SIDE_SOFT_GAP_CM;
  const bool closeR=right>0 && right<SIDE_SOFT_GAP_CM;
  // If the nearer wall changes, steer away from it without stopping.
  if(closeL && (!w.active || !w.leftSide))beginWallRecovery(w,true);
  else if(closeR && (!w.active || w.leftSide))beginWallRecovery(w,false);
  else if(w.active && (w.leftSide?left:right)>=SIDE_RELEASE_GAP_CM){
    w.active=false;Serial.println(F("WALL RECOVERY OK: continue maze"));
  }
  return true;
}
// Two consecutive fresh pairs, separated in time. A bad pair never grants motion.
// Keep gyro updates and abort checks between all stationary pings.
bool recheckWallPair(float &l,float &r){
  uint8_t good=0;
  for(uint8_t i=0;i<WALL_RECHECK_PAIRS;i++){
    delay(60);updateGyro();if(serialAbort()||!gyroGood)return false;
    l=singlePing(LEFT_TRIG,LEFT_ECHO);updateGyro();
    delay(60);updateGyro();if(serialAbort()||!gyroGood)return false;
    r=singlePing(RIGHT_TRIG,RIGHT_ECHO);updateGyro();
    if(serialAbort()||!gyroGood)return false;
    Serial.print(F("WALL RECHECK L/R="));Serial.print(l);Serial.print('/');Serial.println(r);
    if(l>=SIDE_SAFE_GAP_CM && r>=SIDE_SAFE_GAP_CM && l<250.0f && r<250.0f &&
       !(l<SIDE_SOFT_GAP_CM && r<SIDE_SOFT_GAP_CM)){
      if(++good>=2)return true;
    }else good=0;
  }
  return false;
}
// Only a safety-relevant reading can pause motion. A safe pair automatically
// resumes the SAME encoder move; no user command and no reset of the map.
bool serviceWallRecovery(WallRecovery &w,float &l,float &r,float progress,bool &paused){
  (void)progress; // encoder progress is still supervised by the motion loops
  paused=false;
  WallIssue issue=wallIssue(w,l,r);
  if(issue==WALL_OK)return updateWallRecovery(w,l,r);
  haltMotors();paused=true;
  Serial.print(F("WALL SAFETY RECHECK reason="));Serial.println((int)issue);
  if(w.rechecks>=WALL_RECHECK_LIMIT){Serial.println(F("WALL RECOVERY STOP: safety retry budget exhausted"));return false;}
  ++w.rechecks;
  if(!recheckWallPair(l,r)){
    Serial.println(F("WALL RECOVERY STOP: persistent unsafe or unknown gap"));return false;
  }
  if(!updateWallRecovery(w,l,r))return false;
  Serial.println(F("WALL RECHECK OK: automatically resume"));return true;
}
// Preserve V3 encoder synchronization on the reverse segment. On the exit
// segment allow ordinary wall-centering even above the soft-recovery threshold.
float compensationWallBias(bool uturnControl,int sign,bool active,float requested,float limit){
  (void)uturnControl;
  if(sign<0 && !active)return 0.0f;
  return sign*constrain(requested,-limit,limit);
}

// Check both side sensors while stopped before each compensation translation.
// The front check is skipped when reversing; no rear sensor is available.
bool shiftForTurn(float signedCm, bool uturnControl=false) {
  if(fabs(signedCm)<0.01f)return true;
  if(!gyroGood || stopAtFinalWhite())return false;
  const int sign=(signedCm>0)?1:-1;
  const float goal=fabs(signedCm);
  haltMotors();updateGyro();
  float left=filteredPing(LEFT_TRIG,LEFT_ECHO);
  float right=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
  if(!gyroGood || serialAbort())return false;
  WallRecovery recovery={};
  bool initialRetry=false;
  if(!serviceWallRecovery(recovery,left,right,0,initialRetry))return false;
  float leftEstimate=left,rightEstimate=right;
  const float targetYaw=uturnControl?yawDeg:90.0f*roundf(yawDeg/90.0f);
  const float startYaw=yawDeg;
  StartSync motorStart={false};
  uint32_t l0,r0; takeTicks(l0,r0);
  uint32_t prevL=l0,prevR=r0;
  unsigned long t0=millis(),lastL=t0,lastR=t0,lastPing=0,lastTrace=0;
  Serial.print(F("SHIFT BEGIN signed cm="));Serial.println(signedCm);
  float frontLog=-1;
  uint8_t sensorSlot=0;
  while(millis()-t0<MOVE_TIMEOUT_MS) {
    if(serialAbort() || stopAtFinalWhite())return false;
    updateGyro(); if(!gyroGood){haltMotors();return false;}
    uint32_t l,r; takeTicks(l,r);
    float dl=(l-l0)/LEFT_TICKS_PER_CM,dr=(r-r0)/RIGHT_TICKS_PER_CM;
    float progress=(dl+dr)*0.5f;
    if(progress>=goal){haltMotors();Serial.print(F("SHIFT OK cm="));Serial.println(sign*progress);return true;}
    if(l!=prevL){lastL=millis();prevL=l;}
    if(r!=prevR){lastR=millis();prevR=r;}
    if(millis()-lastL>STALL_TIMEOUT_MS || millis()-lastR>STALL_TIMEOUT_MS || fabs(dl-dr)>2.0f || fabs(targetYaw-yawDeg)>12.0f){haltMotors();Serial.print(F("COMP SHIFT FAULT: stall/mismatch/yaw L/R cm="));Serial.print(dl);Serial.print('/');Serial.print(dr);Serial.print(F(" yaw error="));Serial.println(targetYaw-yawDeg);return false;}
    // Time-multiplex ultrasonic triggers during compensation; front gets
    // every second slot on forward movement. Side checks remain active in reverse.
    if(lastPing==0 || millis()-lastPing>=US_SLOT_MS){
      bool readFront=sign>0 && (sensorSlot%2==0);
      if(readFront){
        float front=singlePing(FRONT_TRIG,FRONT_ECHO);frontLog=front;
        if(front<=0){haltMotors();delay(60);updateGyro();front=filteredPing(FRONT_TRIG,FRONT_ECHO);frontLog=front;lastL=lastR=millis();}
        if(!frontApproachOK(front)){haltMotors();Serial.println(F("COMP SHIFT FAULT: front obstacle/echo"));return false;}
      }else{
        bool leftSide=sign>0 ? sensorSlot==1 : sensorSlot%2==0;
        uint8_t trig=leftSide?LEFT_TRIG:RIGHT_TRIG,echo=leftSide?LEFT_ECHO:RIGHT_ECHO;
        float sideGap=singlePing(trig,echo);
        bool paused=false;
        if(leftSide)left=sideGap;else right=sideGap;
        unsigned long checkStart=millis();
        if(!serviceWallRecovery(recovery,left,right,progress,paused))return false;
        if(paused){t0+=millis()-checkStart;leftEstimate=left;rightEstimate=right;}
        else if(leftSide)leftEstimate=updateSideEstimate(leftEstimate,left);
        else rightEstimate=updateSideEstimate(rightEstimate,right);
        if(paused){
          lastL=lastR=millis();
          if(sign>0){sensorSlot=0;lastPing=0;delay(60);updateGyro();continue;}
          lastPing=millis();
        }
      }
      sensorSlot=(sensorSlot+1)%4;lastPing=millis();updateGyro();
    }
    SideCorrection wall=sideCorrection(leftEstimate,rightEstimate);
    // Raw proximity still determines slow speed.
    wall.slow=wall.slow || sideCorrection(left,right).slow || recovery.active;
    int base=(wall.slow || goal-progress<1.5f || (frontLog>0 && frontLog<10.0f))?NAV_SLOW_PWM:NAV_PWM;
    // Keep V3 sync on the U-turn reverse unless soft recovery needs steering.
    // Ordinary wall centring is also enabled on the forward U-turn exit.
    // Reverse motion inverts lateral steering, not heading feedback.
    float limit=recovery.active?COMP_RECOVERY_YAW_DEG:COMP_MAX_YAW_BIAS_DEG;
    float requestedBias=recovery.active?sideCorrection(left,right).yawBias:wall.yawBias;
    float bias=compensationWallBias(uturnControl,sign,recovery.active,requestedBias,limit);
    // Compare encoder motion with gyro rotation to avoid cancelling intentional steering.
    float residual=encoderResidual(dl,dr,sign,yawDeg-startYaw);
    float trim=HEADING_KP*(targetYaw+bias-yawDeg)
               -ENC_RESIDUAL_KP*residual;
    trim=constrain(trim,-10.0f,10.0f);
    updateGyro();if(!gyroGood || serialAbort()){haltMotors();return false;}
    MotorPair cmd=translationPWM(motorStart,sign,base,trim,dl,dr);
    if(traceEnabled && (lastTrace==0 || millis()-lastTrace>=TRACE_PERIOD_MS)){
      lastTrace=millis();Serial.print(F("SHIFT L/R/goal cm="));Serial.print(dl);Serial.print('/');Serial.print(dr);Serial.print('/');Serial.print(goal);
      Serial.print(F(" F/L/R="));Serial.print(frontLog);Serial.print('/');Serial.print(left);Serial.print('/');Serial.print(right);Serial.print(F(" wall bias="));Serial.print(bias);Serial.print(F(" pwm L/R="));Serial.print(cmd.l);Serial.print('/');Serial.println(cmd.r);
    }
    if(stopAtFinalWhite())return false;
    drive(cmd.l,cmd.r);
    delay(4);
  }
  haltMotors();Serial.println(F("COMP SHIFT TIMEOUT"));return false;
}
// Return false without moving when no candidate fits. Any failure after
// motion begins is latched, because the cell pose may no longer be valid.
bool checkedTurn(float degrees){
  buildTurnWalls();
  if(directTurnClear(degrees)){
    if(!shiftForTurn(-(AXLE_OFFSET_CM+cellOffsetCm)) || !turnBy(degrees,true,true) || !shiftForTurn(AXLE_OFFSET_CM)){
      die(F("Compensated turn execution failed"));return false;
    }
    cellOffsetCm=0;return true;
  }
  Serial.println(F("CORNER REJECT: compensated sweep does not fit modeled geometry"));
  return false;
}
// Compensated 90-degree turn. Use the previously tested motion sequence
// with runtime guards; the unknown-rear startup exception is configurable.
bool turnWithPositionCompensation(float degrees){
  const float reverseCm=AXLE_OFFSET_CM+cellOffsetCm;
  const uint8_t back=opp(heading);
  const bool rearOpen=isOpen(rowPos,colPos,back);
  const bool rearUnknown=!(grid[idAt(rowPos,colPos)].known & dirBit(back));
  const bool freshCorner=completedMoves==0 && rowPos==START_ROW && colPos==START_COL &&
                         rearUnknown && START_CORNER_REVERSE_CLEAR && USE_TESTED_TURN_FALLBACK;
  if(USE_TESTED_TURN_FALLBACK && USE_MANUAL_CORNER_TURN && fabs(degrees)==90.0f && (rearOpen || freshCorner) &&
     reverseCm>=0 && reverseCm<=AXLE_OFFSET_CM+1.0f){
    buildTurnWalls();
    if(!directTurnClear(degrees))Serial.println(F("CORNER MODEL WARNING: supervised V3 fallback; actual sweep must be clear"));
    if(freshCorner)Serial.println(F("START CORNER: assumed verified reverse/sweep clearance; rear remains unknown"));
    Serial.print(F("CORNER: reverse cm="));Serial.println(reverseCm);
    haltMotors();delay(100);updateGyro();
    if(!shiftForTurn(-reverseCm)){die(F("Corner reverse failed"));return false;}
    delay(100);updateGyro();
    Serial.print(F("CORNER: rotate deg="));Serial.println(degrees);
    if(!turnBy(degrees,true,true)){die(F("Corner rotation failed"));return false;}
    delay(100);updateGyro();
    Serial.println(F("CORNER: forward compensation"));
    if(!shiftForTurn(AXLE_OFFSET_CM)){die(F("Corner forward compensation failed"));return false;}
    cellOffsetCm=0;return true;
  }
  // A mapped rear wall or unapproved startup geometry uses the strict planner.
  Serial.println(F("CHECKED TURN: strict mapped clearance"));
  return checkedTurn(degrees);
}
// A dead end is three positively classified walls, not three missing echoes.
bool atDeadEnd(){
  const uint8_t sides=dirBit(heading)|dirBit((heading+1)&3)|dirBit((heading+3)&3);
  const Cell &c=grid[idAt(rowPos,colPos)];
  return !liveUnknownMask && (c.known&sides)==sides && (c.wall&sides)==sides;
}
// Check the exact manual 5 cm reverse / 180 deg pivot / 5 cm forward path.
// The chassis centre finishes where it began, even with an arrival offset.
const float UTURN_SHIFT_CM=5.0f;
bool fixedUTurnClear(){
  buildTurnWalls();
  float a=heading*90.0f,t=radiansLocal(a);
  float fx=sinf(t),fy=-cosf(t);
  Pose p={cellX()+(AXLE_OFFSET_CM+cellOffsetCm)*fx,
          cellY()+(AXLE_OFFSET_CM+cellOffsetCm)*fy,a};
  Pose q={p.x-UTURN_SHIFT_CM*fx,p.y-UTURN_SHIFT_CM*fy,a};
  Pose r={q.x,q.y,a+180.0f};
  Pose z={r.x-UTURN_SHIFT_CM*fx,r.y-UTURN_SHIFT_CM*fy,a+180.0f};
  return sweepClear(p,q)&&sweepClear(q,r)&&sweepClear(r,z);
}
// Fixed U-turn with optional supervised V3 fallback and runtime guards.
bool automaticUTurn(){
  const uint8_t back=opp(heading);
  if(!isOpen(rowPos,colPos,back) || !(liveOpenMask&dirBit(back)))return false;
  if(!gyroGood || serialAbort())return false;
  // Model failure is advisory only in the explicit supervised fallback mode.
  if(!fixedUTurnClear()){
    if(!USE_TESTED_TURN_FALLBACK){
      die(F("U-TURN STOP: fixed 5/180/5 sweep does not fit modeled geometry"));return false;
    }
    Serial.println(F("U-TURN MODEL WARNING: supervised V3 fallback; actual sweep must be clear"));
  }
  if(!gyroGood || serialAbort())return false;
  Serial.println(F("AUTO U-TURN V14: fixed 5/180/5; V3 relative yaw; exit wall correction"));
  const float oldOffset=cellOffsetCm;
  haltMotors();delay(100);updateGyro();
  Serial.println(F("U-TURN: reverse 5.00 cm"));
  if(!shiftForTurn(-UTURN_SHIFT_CM,true)){die(F("U-turn compensation reverse failed"));return false;}
  delay(100);updateGyro();
  Serial.println(F("U-TURN: rotate 180 degrees"));
  if(!turnBy(180.0f,true,false,true)){die(F("U-turn rotation failed; pose uncertain"));return false;}
  delay(100);updateGyro();
  // At a starting dead end the rear exit was inferred, not measured.
  // Now facing it, verify passage before the forward compensation.
  if(inferredStartRear){
    const float threshold=FRONT_WALL_DETECT_CM+UTURN_SHIFT_CM+oldOffset;
    float f=-1.0f;
    for(uint8_t retry=0;retry<SCAN_RETRIES && f<=0;retry++){
      f=scanPassage(FRONT_TRIG,FRONT_ECHO,threshold,'F');
      if(serialAbort())return false;
      if(!gyroGood){die(F("Gyro failure after U-turn"));return false;}
    }
    if(f<threshold){die(F("START U-TURN: inferred exit not confirmed; pose uncertain"));return false;}
    Serial.println(F("START U-TURN: rear exit now measured open"));
  }
  Serial.println(F("U-TURN ROTATION COMPLETE: checking exit compensation"));
  Serial.println(F("U-TURN: forward 5.00 cm in new heading, wall centring enabled"));
  if(!shiftForTurn(UTURN_SHIFT_CM,true)){die(F("U-turn forward compensation failed"));return false;}
  // Fixed equal shifts restore the original chassis centre, not the nominal
  // cell centre. Its signed longitudinal offset changes sign after 180 deg.
  cellOffsetCm=-oldOffset;
  Serial.println(F("U-TURN COMPENSATION COMPLETE: proceed to front passage check"));
  return true;
}
bool face(uint8_t wanted) {
  if(!isOpen(rowPos,colPos,wanted) || !(liveOpenMask&dirBit(wanted))){
    Serial.println(F("FACE REJECT: selected passage blocked or not live-confirmed"));
    haltMotors();
    return false;
  }
  uint8_t diff=(wanted-heading)&3;
  if(diff==0)return true;
  float angle=(diff==1)?90.0f:(diff==3?-90.0f:180.0f);
  if(diff==2){
    Serial.println(isExitEdge(rowPos,colPos,heading)?F("OPEN EXIT: backtrack to explore remaining cells"):atDeadEnd()?F("DEAD END: request U-turn 180 degrees"):F("BFS BACKTRACK: request U-turn 180 degrees"));
    if(!automaticUTurn()){
      if(!failed)die(F("Automatic U-turn failed: rear passage or motion fault"));
      return false;
    }
    Serial.println(F("U-TURN OK: exit by forward motion"));
  }else if(!turnWithPositionCompensation(angle))return false;
  heading=wanted;delay(75);return true;
}
void recordObservation(uint8_t d,float cm,float threshold) {
  if(cm<=0){liveUnknownMask|=dirBit(d);return;}
  if(cm>=threshold)observedOpen[idAt(rowPos,colPos)]|=dirBit(d);
  else observedOpen[idAt(rowPos,colPos)]&=uint8_t(~dirBit(d));
  if(routeActive){
    int rr=int(rowPos)-minRow,cc=int(colPos)-minCol;
    if(rr>=0&&rr<4&&cc>=0&&cc<4){
      uint8_t id=rr*4+cc;
      if(MazeMemory4::neighbor(4,id,d)>=0 && (bool(cm<threshold)!=bool(learned4.cell[id].wall&dirBit(d)))){
        die(F("Live wall conflicts with saved map"));return;
      }
    }
  }
  if(cm<threshold && wasTraversed(rowPos,colPos,d)){
    Serial.print(F("MAP CONFLICT: previously traversed edge now reads WALL dir="));Serial.println(DIR_LABEL[d]);
  }
  setEdge(rowPos,colPos,d,cm<threshold);
  if(isOpen(rowPos,colPos,d))liveOpenMask|=dirBit(d);
}
bool scanCell(){
  uint8_t id=idAt(rowPos,colPos);
  if(!grid[id].visited){grid[id].visited=1;visitedCount++;}
  if(grid[id].scans<255)grid[id].scans++;
  if(scanAttempts[id][heading]<255)++scanAttempts[id][heading];
  if(serialAbort())return false;
  float f=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
  float l=scanPassage(LEFT_TRIG,LEFT_ECHO,WALL_DETECT_CM,'L');
  float r=scanPassage(RIGHT_TRIG,RIGHT_ECHO,WALL_DETECT_CM,'R');
  liveOpenMask=0;liveUnknownMask=0;
  // A short arrival shifts the front wall reference by -cellOffsetCm.
  recordObservation(heading,f,FRONT_WALL_DETECT_CM-cellOffsetCm);
  recordObservation((heading+3)&3,l,WALL_DETECT_CM);
  recordObservation((heading+1)&3,r,WALL_DETECT_CM);
  // Rear is known after arrival; at initial placement it may be unknown.
  if(isOpen(rowPos,colPos,(heading+2)&3))liveOpenMask|=dirBit((heading+2)&3);
  if(failed || serialAbort() || !gyroGood)return false;
  Serial.print(F("EXPLORE visited="));Serial.print(visitedCount);Serial.print('/');Serial.print(PHYSICAL_CELLS);
  Serial.print(F(" moves="));Serial.println(completedMoves);
  Serial.print(F("CELL ("));Serial.print(int(rowPos)-START_ROW);Serial.print(',');
  Serial.print(int(colPos)-START_COL);Serial.print(F(") heading="));Serial.print(DIR_LABEL[heading]);
  Serial.print(F(" F/L/R cm="));Serial.print(f);Serial.print('/');Serial.print(l);Serial.print('/');Serial.println(r);
  if(traceEnabled){Serial.print(F("SCAN openMask/unknownMask/offset="));Serial.print(liveOpenMask);Serial.print('/');Serial.print(liveUnknownMask);Serial.print('/');Serial.println(cellOffsetCm);}
  return true;
}

// BFS over measured-open connections, including rear/backtrack from the start.
// Minimize cell moves globally; left/straight/right/rear only break equal-cost ties.
// Search cell+heading states to retain the original turn-feasibility constraints.
// An unvisited cell is a goal, not an intermediate node. If none is reachable,
// seek a heading from which a still-unknown edge can actually be observed.
uint8_t observableUnknown(uint8_t id,uint8_t h){
  return uint8_t((~grid[id].known)&0x0f&~dirBit(opp(h)));
}
int nearestUnvisitedDirection(uint8_t blockedFirst){
  memset(navSeen,0,sizeof(navSeen));
  uint8_t srcCell=idAt(rowPos,colPos),src=srcCell*4+heading;
  uint16_t head=0,tail=0;
  navQueue[tail++]=src;navSeen[src]=1;
  int rescan=-1;
  while(head<tail){
    uint8_t state=navQueue[head++],id=state/4,h=state%4;
    int r=id/COLS,c=id%COLS;
    if(!grid[id].visited && id!=srcCell){
      Serial.print(F("BFS TARGET NEW ("));Serial.print(r-START_ROW);Serial.print(',');Serial.print(c-START_COL);
      Serial.print(F(") first="));Serial.println(DIR_LABEL[navFirst[state]]);
      return navFirst[state];
    }
    if(state!=src && grid[id].visited && observableUnknown(id,h) && scanAttempts[id][h]<SCAN_RETRIES && rescan<0)rescan=state;
    uint8_t order[4]={uint8_t((h+3)&3),h,uint8_t((h+1)&3),uint8_t((h+2)&3)};
    for(uint8_t k=0;k<4;k++){
      uint8_t d=order[k];
      if(!isOpen(r,c,d) || (state==src && (blockedFirst&dirBit(d))))continue;
      if(rejectedTurns[id][h]&dirBit(d))continue;
      uint8_t ni=idAt(r+DR[d],c+DC[d]),ns=ni*4+d;
      if(navSeen[ns])continue;
      navSeen[ns]=1;navFirst[ns]=(state==src)?d:navFirst[state];
      navQueue[tail++]=ns;
    }
  }
  if((liveUnknownMask || observableUnknown(srcCell,heading)) && scanAttempts[srcCell][heading]<SCAN_RETRIES)return -2;
  if(rescan>=0){
    uint8_t id=rescan/4;
    Serial.print(F("BFS TARGET RESCAN ("));Serial.print(int(id/COLS)-START_ROW);Serial.print(',');Serial.print(int(id%COLS)-START_COL);
    Serial.print(F(") first="));Serial.println(DIR_LABEL[navFirst[rescan]]);
    return navFirst[rescan];
  }
  return -1;
}
int selectNextDirection(uint8_t blockedFirst){
  uint8_t mask=blockedFirst | (uint8_t)(~liveOpenMask & 0x0f);
  return nearestUnvisitedDirection(mask);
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
  Serial.print(size);Serial.print(F(" tiles; relative compass="));
  optimizedLength=size;
  uint8_t h=START_HEADING;
  const char turnChar[4]={'S','R','B','L'};
  for(uint8_t i=0;i<size;i++){
    uint8_t d=route[size-1-i];
    Serial.print(DIR_LABEL[d]);
    optimizedMoves[i]=turnChar[(d-h)&3];
    h=d;
  }
  optimizedMoves[size]=0;
  Serial.println();
  Serial.print(F("OPTIMIZED MOVES (same start pose only): "));Serial.println(optimizedMoves);
}

// Preserve all original slow zones and recovery speeds. Boost only when
// both raw and filtered side readings and the forward reading support it.
int travelBasePWM(bool startupSlow, bool arrivalSlow, bool recovering,
                  bool sideSlow, float front, float left, float right,
                  float leftFiltered, float rightFiltered, float centerError,
                  float yawError){
  if(startupSlow || arrivalSlow || recovering || (front>0 && front<10.0f))
    return SIDE_RECOVER_PWM;
  bool stable=front>SPEED_MIN_FRONT_CM && left>=SPEED_MIN_SIDE_CM &&
              right>=SPEED_MIN_SIDE_CM && leftFiltered>=SPEED_MIN_SIDE_CM &&
              rightFiltered>=SPEED_MIN_SIDE_CM &&
              fabs(centerError)<=SPEED_MAX_CENTER_ERROR_CM &&
              fabs(sideCorrection(left,right).errorCm)<=SPEED_MAX_CENTER_ERROR_CM &&
              fabs(yawError)<=SPEED_MAX_YAW_ERROR_DEG;
  int boost=runAttempt==3?5:runAttempt==2?3:0;
  if(stable)return sideSlow?NAV_CENTERED_PWM:NAV_CRUISE_PWM+boost;
  return sideSlow?SIDE_RECOVER_PWM:NAV_PWM+boost;
}

// Forward-only predictive wall steering. Positive yaw points right, so a
// leftward heading consumes left clearance during the next few cm of motion.
// The raw hard-gap checks still run before these commands; prediction does
// not authorize movement at a confirmed unsafe gap or an unknown obstacle.
struct ForwardWallControl {
  float bias, predictedLeft, predictedRight;
  int8_t away; // +1 right, -1 left, 0 no unilateral clearance demand
  bool caution;
};
ForwardWallControl forwardWallControl(float left, float right,
                                      float leftFiltered, float rightFiltered,
                                      float yawError, float remaining, float front){
  bool lw=left>0 && left<SIDE_FOLLOW_CM;
  bool rw=right>0 && right<SIDE_FOLLOW_CM;
  float horizon=min(FORWARD_LOOKAHEAD_CM,max(0.0f,remaining));
  float lateral=horizon*sinf(constrain(yawError,-30.0f,30.0f)*0.01745329252f);
  float pl=lw?left+min(0.0f,lateral):left;
  float pr=rw?right-max(0.0f,lateral):right;
  SideCorrection sc=sideCorrection(leftFiltered,rightFiltered);
  float bias=sc.yawBias;
  // A distant single wall can be a doorway edge. Approach it gently, not at
  // the maximum 10-degree bias; never weaken steering away from a close wall.
  if(lw && !rw)bias=max(bias,-FORWARD_ONE_WALL_APPROACH_DEG);
  if(rw && !lw)bias=min(bias, FORWARD_ONE_WALL_APPROACH_DEG);
  bool dangerL=lw && pl<FORWARD_CAUTION_CM;
  bool dangerR=rw && pr<FORWARD_CAUTION_CM;
  int8_t away=0;
  if(dangerL && !dangerR)away=1;
  if(dangerR && !dangerL)away=-1;
  // When both predicted gaps are small, avoid aggressive steering into the
  // opposite wall. The original hard/both-close guards are still authoritative.
  if(away!=0){
    float gap=away>0?pl:pr;
    float demand=constrain(4.0f+7.0f*(FORWARD_CAUTION_CM-gap),4.0f,FORWARD_MAX_AWAY_YAW_DEG);
    bias=away>0?max(bias,demand):min(bias,-demand);
  }else if(dangerL && dangerR){
    bias=constrain(bias,-3.0f,3.0f);
  }else if((front>0 && front<10.0f) || remaining<5.0f){
    // Near arrival prefer a grid-parallel heading if both side gaps permit it.
    bias*=0.5f;
  }
  // At openings, a single far wall/doorpost must not pull the robot sideways.
  // Preserve strong away demand only for genuinely close raw readings.
  const bool leftOpening=left<=0 || left>9.0f;
  const bool rightOpening=right<=0 || right>9.0f;
  if(leftOpening || rightOpening){
    if(lw && rightOpening && left>8.5f && bias<0)bias=0;
    if(rw && leftOpening && right>8.5f && bias>0)bias=0;
    float cap=6.0f;
    if((lw && rightOpening && left>=5.8f) || (rw && leftOpening && right>=5.8f))cap=3.0f;
    bias=constrain(bias,-cap,cap);
  }
  return {bias,pl,pr,away,dangerL||dangerR};
}
float forwardAwayTrim(float trim,const ForwardWallControl &w,float yawError){
  // Do not let encoder feedback cancel an urgent away command while the
  // chassis is still pointing toward the threatened wall.
  if(w.away>0 && w.predictedLeft<FORWARD_URGENT_CM && yawError<2.0f)
    trim=max(trim,FORWARD_MIN_AWAY_TRIM);
  if(w.away<0 && w.predictedRight<FORWARD_URGENT_CM && yawError>-2.0f)
    trim=min(trim,-FORWARD_MIN_AWAY_TRIM);
  return constrain(trim,-float(MAX_TRIM),float(MAX_TRIM));
}


// Recovery geometry: rectangular body envelope and a locally grid-parallel wall.
// d is the sensor ray distance. First infer axle-to-wall distance, then test
// the body projection over the complete candidate yaw interval. No credit is
// taken for movement away from a wall; possible movement toward it is charged.
float closeClearance(float d,bool left,float yaw0,float yaw1){
  if(d<=0 || d>=250 || fabs(yaw0)>12 || fabs(yaw1)>12)return -100.0f;
  const float rad=0.01745329252f;
  const float half=WHEEL_OUTER_WIDTH_CM*0.5f;
  float inboard=left?CLOSE_LEFT_SENSOR_INBOARD_CM:CLOSE_RIGHT_SENSOR_INBOARD_CM;
  float f=left?CLOSE_LEFT_SENSOR_FORWARD_CM:CLOSE_RIGHT_SENSOR_FORWARD_CM;
  float a=yaw0*rad;
  float axle=(d+half-inboard)*cosf(a)+(left?-1.0f:1.0f)*f*sinf(a);
  float lo=min(yaw0,yaw1)-CLOSE_YAW_RESERVE_DEG;
  float hi=max(yaw0,yaw1)+CLOSE_YAW_RESERVE_DEG;
  float worst=1000.0f;
  for(int i=0;i<=24;i++){
    float t=(lo+(hi-lo)*i/24.0f)*rad;
    float lateral=sinf(t);
    float extent=half*cosf(t)+max(CLOSE_BODY_FORWARD_CM*(left?-lateral:lateral),
                                  CLOSE_BODY_REAR_CM*(left?lateral:-lateral));
    float toward=max(0.0f,left?-lateral:lateral);
    float clear= axle-extent-CLOSE_TRAVEL_RESERVE_CM*toward;
    worst=min(worst,clear);
  }
  return worst;
}
bool closePlan(float l,float r,float yaw0,float &target){
  if(l<=0 || r<=0 || l>=250 || r>=250)return false;
  bool left=l<SIDE_SAFE_GAP_CM && r>=SIDE_RELEASE_GAP_CM;
  bool right=r<SIDE_SAFE_GAP_CM && l>=SIDE_RELEASE_GAP_CM;
  // Continue recovery up to the small release hysteresis.
  if(!left && !right){
    left=l<CLOSE_RELEASE_CM && r>=SIDE_RELEASE_GAP_CM;
    right=r<CLOSE_RELEASE_CM && l>=SIDE_RELEASE_GAP_CM;
  }
  if(left==right || fabs(yaw0)>10.0f)return false;
  float direction=left?1.0f:-1.0f;
  const float candidates[]={4.0f,3.0f,2.0f,1.0f,0.5f};
  for(uint8_t i=0;i<5;i++){
    float goal=direction*candidates[i];
    // An already-away heading can be held if its footprint fits.
    if(direction*yaw0>candidates[i])goal=yaw0;
    if(closeClearance(l,true,yaw0,goal)>=CLOSE_BODY_MARGIN_CM &&
       closeClearance(r,false,yaw0,goal)>=CLOSE_BODY_MARGIN_CM){target=goal;return true;}
  }
  return false;
}

// Called only from ordinary forward cell movement, never while turning or
// reversing. Short pulses pause for fresh echoes, then resume automatically.
// All encoder counts stay in the SAME cell move; no untracked manoeuvre.
bool recoverCloseForward(float &l,float &r,float targetYaw,float cm,
                         uint32_t L0,uint32_t R0){
  haltMotors();
  if(stopAtFinalWhite())return false;
  if(!CLOSE_RECOVERY_GEOMETRY_VERIFIED){
    Serial.println(F("CLOSE RECOVERY BLOCKED: measure footprint/offsets/overshoot and enable calibrated recovery"));return false;
  }
  unsigned long begin=millis();
  uint32_t L,R;takeTicks(L,R);
  float beginProgress=((L-L0)/LEFT_TICKS_PER_CM+(R-R0)/RIGHT_TICKS_PER_CM)*0.5f;
  uint8_t idle=0;
  while(millis()-begin<CLOSE_MAX_MS){
    if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    delay(60);updateGyro();
    float front=filteredPing(FRONT_TRIG,FRONT_ECHO);
    l=filteredPing(LEFT_TRIG,LEFT_ECHO);r=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
    updateGyro();if(serialAbort()||!gyroGood)return false;
    Serial.print(F("CLOSE RECOVERY F/L/R="));Serial.print(front);Serial.print('/');Serial.print(l);Serial.print('/');Serial.println(r);
    if(l>=CLOSE_RELEASE_CM && r>=CLOSE_RELEASE_CM && !(l<SIDE_SOFT_GAP_CM && r<SIDE_SOFT_GAP_CM)){
      Serial.println(F("CLOSE RECOVERY OK: resume same cell move"));return true;
    }
    takeTicks(L,R);
    float dl=(L-L0)/LEFT_TICKS_PER_CM,dr=(R-R0)/RIGHT_TICKS_PER_CM;
    float progress=(dl+dr)*0.5f;
    if(front<8.0f || cm-progress<CLOSE_TRAVEL_RESERVE_CM+0.5f ||
       progress-beginProgress+CLOSE_TRAVEL_RESERVE_CM>CLOSE_MAX_TRAVEL_CM || fabs(dl-dr)>3.0f){
      Serial.println(F("CLOSE RECOVERY STOP: insufficient front/travel budget or encoder mismatch"));return false;
    }
    float y0=yawDeg-targetYaw,goal=0;
    if(!closePlan(l,r,y0,goal)){
      Serial.print(F("CLOSE RECOVERY STOP: no clearance-checked forward arc; L/R/yaw="));
      Serial.print(l);Serial.print('/');Serial.print(r);Serial.print('/');Serial.println(y0);return false;
    }
    Serial.print(F("CLOSE RECOVERY yaw/goal="));Serial.print(y0);Serial.print('/');Serial.println(goal);
    uint32_t pL=L,pR=R;
    unsigned long pulse=millis();
    float low=min(y0,goal)-CLOSE_YAW_RESERVE_DEG*0.5f;
    float high=max(y0,goal)+CLOSE_YAW_RESERVE_DEG*0.5f;
    while(millis()-pulse<CLOSE_PULSE_MS){
      if(serialAbort() || stopAtFinalWhite())return false;
      updateGyro();if(!gyroGood){haltMotors();return false;}
      takeTicks(L,R);
      float pl=(L-pL)/LEFT_TICKS_PER_CM,pr=(R-pR)/RIGHT_TICKS_PER_CM;
      float y=yawDeg-targetYaw;
      if(y<low || y>high || (pl+pr)*0.5f>=CLOSE_PULSE_CM)break;
      float trim=constrain(HEADING_KP*(goal-y),-float(CLOSE_TRIM_MAX),float(CLOSE_TRIM_MAX));
      int t=(int)roundf(trim);
      drive(CLOSE_BASE_PWM+t,CLOSE_BASE_PWM-t);
      delay(4);
    }
    haltMotors();delay(60);updateGyro();if(!gyroGood||serialAbort())return false;
    takeTicks(L,R);
    float stepL=(L-pL)/LEFT_TICKS_PER_CM,stepR=(R-pR)/RIGHT_TICKS_PER_CM;
    float step=(stepL+stepR)*0.5f;
    float yAfter=yawDeg-targetYaw;
    if(step>CLOSE_TRAVEL_RESERVE_CM || yAfter<min(y0,goal)-CLOSE_YAW_RESERVE_DEG || yAfter>max(y0,goal)+CLOSE_YAW_RESERVE_DEG){
      Serial.println(F("CLOSE RECOVERY STOP: pulse overshoot exceeds calibrated envelope"));return false;
    }
    if(stopAtFinalWhite())return false;
    if(stepL<0.04f || stepR<0.04f){
      if(++idle>=3){Serial.println(F("CLOSE RECOVERY STOP: motor/encoder pulse stall"));return false;}
    }else idle=0;
  }
  Serial.println(F("CLOSE RECOVERY STOP: time budget exhausted"));return false;
}
// V29: a missing side echo is UNKNOWN, not a zero gap or a wall.
// Forward-only single-wall continuation: recent clearance or mapped opening,
// bounded travel/yaw, slow PWM and fresh front evidence. No change to turns.
const float SINGLE_SIDE_MIN_CM=4.8f;
const float SINGLE_SIDE_LAST_CLEAR_CM=8.0f;
const float SINGLE_SIDE_MAX_UNCONFIRMED_CM=6.0f;
const float SINGLE_SIDE_MAX_YAW_DEG=6.0f;
const float SINGLE_SIDE_REENTRY_YAW_DEG=10.0f;
const float SINGLE_SIDE_REENTRY_GAP_CM=5.8f;
const float SINGLE_SIDE_REENTRY_LAST_CLEAR_CM=15.0f;
const float SINGLE_SIDE_BIAS_DEG=5.0f;
const int SINGLE_SIDE_PWM=50;
struct ForwardRetry {
  uint8_t total; float lastProgress;
  float lastLeft,lastRight,leftAt,rightAt;
  int8_t missing; // -1 left, +1 right, 0 normal
};
bool mappedSideOpening(int8_t missing){
  if(!markerForward)return false;
  uint8_t d=(heading+(missing<0?3:1))&3;
  // Only use a known open edge across the entire movement, not a guessed exit.
  if(!physicalOpen(rowPos,colPos,d))return false;
  if(exitProbe)return true;
  int r=int(rowPos)+DR[heading],c=int(colPos)+DC[heading];
  return inBounds(r,c) && physicalOpen(r,c,d);
}
bool singleSideAllowed(int8_t missing,float left,float right,float previousGap,
                       float sinceValid,float yawError,bool mapped){
  if(missing!=1 && missing!=-1)return false;
  float gap=missing>0?left:right, unknown=missing>0?right:left;
  if(unknown>0 || gap<SINGLE_SIDE_MIN_CM || gap>=SIDE_FOLLOW_CM ||
     fabs(yawError)>SINGLE_SIDE_REENTRY_YAW_DEG)return false;
  // Re-enter only if the remaining wall has recovered and the missing side
  // had a recent far echo. Above the normal limit, steer BACK toward grid.
  if(fabs(yawError)>SINGLE_SIDE_MAX_YAW_DEG){
    return gap>=SINGLE_SIDE_REENTRY_GAP_CM && missing*yawError>0 &&
           previousGap>=SINGLE_SIDE_REENTRY_LAST_CLEAR_CM && previousGap<250.0f &&
           sinceValid>=0 && sinceValid<SINGLE_SIDE_MAX_UNCONFIRMED_CM;
  }
  if(mapped)return true;
  return previousGap>=SINGLE_SIDE_LAST_CLEAR_CM && previousGap<250.0f &&
         sinceValid>=0 && sinceValid<SINGLE_SIDE_MAX_UNCONFIRMED_CM;
}
bool singleSideEligible(const ForwardRetry &retry,int8_t missing,float l,float r,
                        float progress,float targetYaw){
  float previous=missing>0?retry.lastRight:retry.lastLeft;
  float at=missing>0?retry.rightAt:retry.leftAt;
  return singleSideAllowed(missing,l,r,previous,progress-at,yawDeg-targetYaw,mappedSideOpening(missing));
}
void rememberValidSidePair(ForwardRetry &retry,float l,float r,float progress,uint8_t freshMask=3){
  // Refresh only the side actually sampled. Cached opposite echoes must not
  // reset the travel budget when the other sensor is sampled repeatedly.
  if((freshMask&1) && l>1.0f && l<250.0f){retry.lastLeft=l;retry.leftAt=progress;}
  if((freshMask&2) && r>1.0f && r<250.0f){retry.lastRight=r;retry.rightAt=progress;}
}
bool serviceForwardWallRecovery(WallRecovery &w,ForwardRetry &retry,float &l,float &r,
                                float progress,bool &paused,float targetYaw,float cm,
                                uint32_t L0,uint32_t R0,uint8_t freshMask=3){
  paused=false;
  rememberValidSidePair(retry,l,r,progress,freshMask);
  int8_t missing=(l<=0 && r>0)?-1:(r<=0 && l>0)?1:0;
  if(retry.missing && missing==retry.missing && singleSideEligible(retry,missing,l,r,progress,targetYaw)){
    // Existing periodic sensor loop continues; do not pause on every no-echo.
    return true;
  }
  if(retry.missing && l>0 && r>0){
    retry.missing=0;Serial.println(F("SINGLE WALL: both echoes restored"));
  }
  // Preserve V28 ordinary travel where no recovery is demanded. Only a
  // recovery-related unknown echo activates the new single-wall branch.
  if(!retry.missing && wallIssue(w,l,r)==WALL_OK){
    if(progress-retry.lastProgress>=2.0f){w.rechecks=0;retry.lastProgress=progress;}
    return updateWallRecovery(w,l,r);
  }
  haltMotors();paused=true;
  if(w.rechecks>=WALL_RECHECK_LIMIT || retry.total>=12){
    Serial.println(F("SIDE STOP: repeated unsafe/unknown clearance"));return false;
  }
  ++w.rechecks;++retry.total;retry.lastProgress=progress;
  uint8_t oneGood=0;int8_t lastMissing=0;
  for(uint8_t k=0;k<15;++k){
    delay(60);updateGyro();if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    l=singlePing(LEFT_TRIG,LEFT_ECHO);updateGyro();
    delay(60);updateGyro();if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    r=singlePing(RIGHT_TRIG,RIGHT_ECHO);updateGyro();
    if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    Serial.print(F("WALL RECHECK L/R="));Serial.print(l);Serial.print('/');Serial.println(r);
    uint32_t L,R;takeTicks(L,R);
    float p=((L-L0)/LEFT_TICKS_PER_CM+(R-R0)/RIGHT_TICKS_PER_CM)*0.5f;
    rememberValidSidePair(retry,l,r,p);
    missing=(l<=0 && r>0)?-1:(r<=0 && l>0)?1:0;
    int8_t candidate=0;
    if(l>=SIDE_SAFE_GAP_CM && r>=SIDE_SAFE_GAP_CM && l<250 && r<250 &&
       !(l<SIDE_SOFT_GAP_CM && r<SIDE_SOFT_GAP_CM))candidate=2;
    else if(missing && singleSideEligible(retry,missing,l,r,p,targetYaw))candidate=missing;
    if(candidate && candidate==lastMissing)++oneGood;else oneGood=candidate?1:0;
    lastMissing=candidate;
    if(oneGood<2)continue;
    if(candidate==2){retry.missing=0;Serial.println(F("SIDE RECOVERY OK: continue same cell"));return updateWallRecovery(w,l,r);}
    // A fresh front check is required before allowing a slow single-wall move.
    delay(60);updateGyro();float front=filteredPing(FRONT_TRIG,FRONT_ECHO);
    if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    if(front<=FRONT_SAFE_GAP_CM+1.0f){Serial.println(F("SINGLE WALL: front not clear"));return false;}
    retry.missing=candidate;
    w.active=true;w.leftSide=candidate>0;
    Serial.print(F("SINGLE WALL RECOVERY: missing "));Serial.println(candidate>0?F("RIGHT"):F("LEFT"));
    Serial.println(F("Use visible wall + gyro; continue same encoder target slowly"));
    return true;
  }
  if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
  if(wallIssue(w,l,r)==WALL_HARD && l>0 && r>0){
    retry.missing=0;
    if(!recoverCloseForward(l,r,targetYaw,cm,L0,R0))return false;
    return updateWallRecovery(w,l,r);
  }
  Serial.print(F("SIDE RECHECK FAILED: yaw/lastL/lastR="));Serial.print(yawDeg-targetYaw);Serial.print('/');Serial.print(retry.lastLeft);Serial.print('/');Serial.println(retry.lastRight);
  Serial.println(F("SIDE STOP: no verified single-wall clearance or echo recovery"));return false;
}

// Confirm two independent front readings before restarting a stopped move.
// Side checks are performed by the caller before another motor command.
bool confirmFrontRecovery(float &front){
  uint8_t clear=0;
  for(uint8_t i=0;i<5;++i){
    delay(60);updateGyro();
    if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    front=filteredPing(FRONT_TRIG,FRONT_ECHO);
    if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    if(front>FRONT_SAFE_GAP_CM+1.0f){if(++clear>=2)return true;}
    else {clear=0;if(front>0 && front<=FRONT_SAFE_GAP_CM)return false;}
  }
  return false;
}

// Recover a short arrival only when independent front readings agree and
// BOTH encoders plus gyro place the robot near the intended internal cell.
// Keep the encoder-derived longitudinal offset rather than forcing a wall
// reading to agree with the old 2.5 cm reference. No motor command here.
// Provisional bounds: validate with measured sensor geometry on the floor.
const float ARRIVAL_RECOVERY_YAW_DEG=7.0f;
const float ARRIVAL_RECOVERY_RESIDUAL_CM=2.0f;
const float ARRIVAL_RECOVERY_FRONT_REPEAT_CM=1.0f;
const float ARRIVAL_RECOVERY_WALL_AGREEMENT_CM=3.5f;
bool nearCentreArrival(float target,float dl,float dr,float yawError,float residual,
                       float front1,float front2,float &offset){
  const float remaining=target-(dl+dr)*0.5f;
  if(!(target>=CELL_CM-START_MAX_OFFSET_CM && target<=CELL_CM+START_MAX_OFFSET_CM &&
       dl>=target-MAX_EARLY_ARRIVAL_CM && dr>=target-MAX_EARLY_ARRIVAL_CM &&
       dl<=target+WALL_ARRIVAL_ERROR_CM && dr<=target+WALL_ARRIVAL_ERROR_CM &&
       remaining>=-WALL_ARRIVAL_ERROR_CM && remaining<=MAX_EARLY_ARRIVAL_CM &&
       fabs(yawError)<=ARRIVAL_RECOVERY_YAW_DEG && fabs(residual)<=ARRIVAL_RECOVERY_RESIDUAL_CM &&
       front1>1.0f && front1<=FRONT_SAFE_GAP_CM+1.0f &&
       front2>1.0f && front2<=FRONT_SAFE_GAP_CM+1.0f &&
       fabs(front1-front2)<=ARRIVAL_RECOVERY_FRONT_REPEAT_CM &&
       fabs(FRONT_CENTER_WALL_CM-front1+remaining)<=ARRIVAL_RECOVERY_WALL_AGREEMENT_CM &&
       fabs(FRONT_CENTER_WALL_CM-front2+remaining)<=ARRIVAL_RECOVERY_WALL_AGREEMENT_CM))return false;
  offset=-remaining;
  return true;
}

// Fallback after the original arrival tests fail. The wall reference is only
// a plausibility check: the retained offset comes from the wheel encoders.
// Use the same hard motion limits; only allow this for an internal cell.
const uint8_t ARRIVAL_RECHECK_BATCHES=10;
const uint8_t ARRIVAL_STABLE_FRAMES=2;
const float ARRIVAL_RECHECK_REPEAT_CM=1.5f;
const float ARRIVAL_RECHECK_YAW_DEG=10.0f;
const float ARRIVAL_RECHECK_RESIDUAL_CM=2.5f;
const float ARRIVAL_RECHECK_WALL_ERROR_CM=4.0f;
bool recoveredCellArrival(float target,float dl,float dr,float yawError,float residual,
                          float first,float second,float &offset){
  float remaining=target-(dl+dr)*0.5f;
  if(!(target>=CELL_CM-START_MAX_OFFSET_CM && target<=CELL_CM+START_MAX_OFFSET_CM &&
       remaining>=-WALL_ARRIVAL_ERROR_CM && remaining<=MAX_EARLY_ARRIVAL_CM &&
       dl>=target-5.0f && dr>=target-5.0f && dl<=target+4.0f && dr<=target+4.0f &&
       fabs(yawError)<=ARRIVAL_RECHECK_YAW_DEG && fabs(residual)<=ARRIVAL_RECHECK_RESIDUAL_CM &&
       first>1.0f && second>1.0f && first<=FRONT_SAFE_GAP_CM+1.0f && second<=FRONT_SAFE_GAP_CM+1.0f &&
       fabs(first-second)<=ARRIVAL_RECHECK_REPEAT_CM &&
       fabs(FRONT_CENTER_WALL_CM+remaining-first)<=ARRIVAL_RECHECK_WALL_ERROR_CM &&
       fabs(FRONT_CENTER_WALL_CM+remaining-second)<=ARRIVAL_RECHECK_WALL_ERROR_CM))return false;
  offset=-remaining;return true;
}
// 0=unresolved, 1=confirmed arrival, 2=front cleared (caller must recheck sides).
uint8_t retryCellArrival(float target,float targetYaw,float startYaw,uint32_t l0,uint32_t r0,float &front){
  haltMotors();
  uint8_t clear=0;float previousClose=-1.0f;
  for(uint8_t i=0;i<ARRIVAL_RECHECK_BATCHES;++i){
    delay(60);updateGyro();
    if(serialAbort()||!gyroGood||stopAtFinalWhite())return 0;
    front=filteredPing(FRONT_TRIG,FRONT_ECHO);
    updateGyro();if(serialAbort()||!gyroGood||stopAtFinalWhite())return 0;
    uint32_t l,r;takeTicks(l,r);
    float dl=(l-l0)/LEFT_TICKS_PER_CM,dr=(r-r0)/RIGHT_TICKS_PER_CM;
    float residual=encoderResidual(dl,dr,1,yawDeg-startYaw),yaw=targetYaw-yawDeg;
    Serial.print(F("ARRIVAL AUTO RECHECK #"));Serial.print(i+1);
    Serial.print(F(" F/Ltravel/Rtravel/yaw/residual="));Serial.print(front,2);Serial.print('/');
    Serial.print(dl,2);Serial.print('/');Serial.print(dr,2);Serial.print('/');Serial.print(yaw,2);Serial.print('/');Serial.println(residual,2);
    if(fabs(yaw)>15.0f||fabs(residual)>3.0f)return 0;
    if(front>FRONT_SAFE_GAP_CM+1.0f && front<250.0f){
      previousClose=-1;
      if(++clear>=ARRIVAL_STABLE_FRAMES)return 2;
    }else{
      clear=0;
      float offset=0;
      if(markerForward && !exitProbe && isOpen(rowPos,colPos,heading) &&
         recoveredCellArrival(target,dl,dr,yaw,residual,previousClose,front,offset)){
        cellOffsetCm=offset;
        Serial.print(F("ARRIVAL RECOVERED: encoder offset cm="));Serial.println(offset,2);
        return 1;
      }
      previousClose=(front>1.0f && front<=FRONT_SAFE_GAP_CM+1.0f)?front:-1.0f;
    }
  }
  return 0;
}

// =============== MOVEMENT: target chassis-at-tile-center ===============
bool driveDistanceCm(float cm){
  uint32_t L0,R0;takeTicks(L0,R0);
  if(markerForward){markerL0=L0;markerR0=R0;}
  if(stopAtFinalWhite())return false;
  if(markerForward && !exitProbe && isExitEdge(rowPos,colPos,heading)){die(F("Exit at move origin; recheck stationary marker before travel"));return false;}
  uint32_t recentL=L0,recentR=R0;
  unsigned long t0=millis(),lastL=t0,lastR=t0,lastPing=0,lastTrace=0;
  uint8_t sensorSlot=0;
  float leftLog=-1,rightLog=-1;
  Serial.print(F("MOVE BEGIN target cm="));Serial.println(cm);
  float targetYaw=yawDeg,frontLog=-1;
  // Track the nominal grid heading rather than inheriting the last steering bias.
  // Debug forward tests keep their initial heading.
  if(started){
    float nominal=heading*90.0f;
    targetYaw=nominal+360.0f*roundf((yawDeg-nominal)/360.0f);
  }
  SideCorrection side={0,0,false};
  bool wasRecovering=false;
  uint8_t frontRetries=0,timeExtensions=0,arrivalRecoveryAttempts=0;
  bool encoderWarning=false,yawRecovering=false;
  float timeoutL=0,timeoutR=0;
  unsigned long freshF=0,freshL=0,freshR=0;
  ForwardRetry retry={0,0.0f,-1.0f,-1.0f,0.0f,0.0f,0};
  haltMotors();
  leftLog=filteredPing(LEFT_TRIG,LEFT_ECHO);
  rightLog=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
  const float startYaw=yawDeg;
  WallRecovery recovery={};
  bool initialRetry=false;
  if(!serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,0,initialRetry,targetYaw,cm,L0,R0))return false;
  float leftEstimate=leftLog,rightEstimate=rightLog;
  side=sideCorrection(leftEstimate,rightEstimate);
  Serial.print(F("PRE-MOVE wall error/yaw bias="));Serial.print(side.errorCm);Serial.print('/');Serial.println(side.yawBias);
  lastL=lastR=t0=millis();
  StartSync motorStart={false};
  while(true){
    if(serialAbort() || stopAtFinalWhite())return false;
    updateGyro();if(!gyroGood){haltMotors();return false;}
    uint32_t L,R;takeTicks(L,R);
    float dl=(L-L0)/LEFT_TICKS_PER_CM,dr=(R-R0)/RIGHT_TICKS_PER_CM;
    float progress=(dl+dr)*0.5f;
    if(L!=recentL){lastL=millis();recentL=L;}
    if(R!=recentR){lastR=millis();recentR=R;}
    if(millis()-lastL>STALL_TIMEOUT_MS || millis()-lastR>STALL_TIMEOUT_MS){
      haltMotors();Serial.println(F("MOVE STOP: encoder stall"));return false;
    }
    // Intentional steering changes the left/right travel. Compare that
    // difference with actual gyro rotation instead of demanding equal counts.
    const float residualNow=encoderResidual(dl,dr,1,yawDeg-startYaw);
    const float absResidual=fabs(residualNow),absYaw=fabs(yawDeg-targetYaw);
    if(absResidual>3.0f || absYaw>15.0f){
      haltMotors();Serial.print(F("MOVE STOP: severe encoder/gyro residual or yaw: "));
      Serial.print(residualNow);Serial.print('/');Serial.println(absYaw);return false;
    }
    if(!encoderWarning && absResidual>1.5f){encoderWarning=true;Serial.println(F("ENCODER CORRECTION: slow and continue"));}
    else if(encoderWarning && absResidual<=1.0f){encoderWarning=false;Serial.println(F("ENCODER CORRECTION OK"));}
    if(!yawRecovering && absYaw>=7.0f){yawRecovering=true;Serial.println(F("YAW CORRECTION: slow and continue"));}
    else if(yawRecovering && absYaw<=4.0f){yawRecovering=false;Serial.println(F("YAW CORRECTION OK"));}
    if(progress>=cm){haltMotors();cellOffsetCm=0.0f;Serial.print(F("MOVE OK cm="));Serial.println(progress);return true;}
    if(millis()-t0>=MOVE_TIMEOUT_MS){
      if(timeExtensions<2 && dl-timeoutL>=2.0f && dr-timeoutR>=2.0f &&
         freshF && freshL && freshR && millis()-freshF<=180UL &&
         millis()-freshL<=240UL && millis()-freshR<=240UL &&
         frontLog>FRONT_SAFE_GAP_CM+1.0f && leftLog>=SIDE_SAFE_GAP_CM && rightLog>=SIDE_SAFE_GAP_CM &&
         wallIssue(recovery,leftLog,rightLog)==WALL_OK && !encoderWarning && !yawRecovering){
        ++timeExtensions;timeoutL=dl;timeoutR=dr;t0=millis();
        Serial.println(F("MOVE RECOVERY: both wheels progressing, extend same cell target"));
      }else{haltMotors();Serial.println(F("MOVE STOP: timeout or unsafe progress"));return false;}
    }
    // One ping per time slot, no back-to-back sensor triggers.
    if(lastPing==0 || millis()-lastPing>=US_SLOT_MS){
      uint8_t slot=sensorSlot;
      sensorSlot=(sensorSlot+1)%4;
      lastPing=millis();
      if(slot%2==0){
      float front=singlePing(FRONT_TRIG,FRONT_ECHO);frontLog=front;freshF=millis();
      if(front<=0){
        haltMotors();unsigned long pauseStart=millis();
        if(frontRetries>=6){Serial.println(F("MOVE STOP: repeated missing front echo"));return false;}
        ++frontRetries;
        if(!confirmFrontRecovery(front)){
          if(failed||exitInterruptedMove||(exitProbe&&exitVerified)||!gyroGood)return false;
          if(front<=0 || front>FRONT_SAFE_GAP_CM){Serial.println(F("MOVE STOP: front echo not confirmed"));return false;}
          // A confirmed close reading is evaluated by the wall-arrival check below.
        }else{
          frontLog=front;freshF=millis();
          leftLog=filteredPing(LEFT_TRIG,LEFT_ECHO);freshL=millis();
          rightLog=filteredPing(RIGHT_TRIG,RIGHT_ECHO);freshR=millis();
          bool pause=false;
          if(!gyroGood||serialAbort()||stopAtFinalWhite()||
             !serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,progress,pause,targetYaw,cm,L0,R0))return false;
          leftEstimate=leftLog;rightEstimate=rightLog;side=sideCorrection(leftLog,rightLog);
          t0+=millis()-pauseStart;lastL=lastR=millis();sensorSlot=0;lastPing=0;
          Serial.println(F("FRONT ECHO RECOVERED: continue same cell"));continue;
        }
      }
      if(front<=FRONT_SAFE_GAP_CM){
        haltMotors();unsigned long pauseStart=millis();
        // Stay at the safe gap instead of demanding the 2.5 cm centre reading.
        // Accept only a wall near the expected next-cell centre; preserve offset.
        delay(60);updateGyro();
        if(stopAtFinalWhite())return false;
        float settled=filteredPing(FRONT_TRIG,FRONT_ECHO);
        if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
        if((settled<=0||settled>FRONT_SAFE_GAP_CM+1.0f) && frontRetries<6){
          ++frontRetries;
          if(confirmFrontRecovery(settled)){
            frontLog=settled;freshF=millis();
            leftLog=filteredPing(LEFT_TRIG,LEFT_ECHO);freshL=millis();
            rightLog=filteredPing(RIGHT_TRIG,RIGHT_ECHO);freshR=millis();
            bool pause=false;
            if(!gyroGood||serialAbort()||stopAtFinalWhite()||
               !serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,progress,pause,targetYaw,cm,L0,R0))return false;
            leftEstimate=leftLog;rightEstimate=rightLog;side=sideCorrection(leftLog,rightLog);
            t0+=millis()-pauseStart;lastL=lastR=millis();sensorSlot=0;lastPing=0;
            Serial.println(F("FALSE FRONT OBSTACLE CLEARED: continue same cell"));continue;
          }
          if(failed||exitInterruptedMove||(exitProbe&&exitVerified)||!gyroGood)return false;
        }
        takeTicks(L,R);progress=((L-L0)/LEFT_TICKS_PER_CM+(R-R0)/RIGHT_TICKS_PER_CM)*0.5f;
        float remaining=cm-progress;
        // Diagnostic only: retain the original acceptance and safety rules.
        Serial.print(F("ARRIVAL CHECK target/progress/remaining="));
        Serial.print(cm,2);Serial.print('/');Serial.print(progress,2);Serial.print('/');Serial.println(remaining,2);
        Serial.print(F("ARRIVAL CHECK trigger/settled/reference="));
        Serial.print(front,2);Serial.print('/');Serial.print(settled,2);Serial.print('/');Serial.println(FRONT_CENTER_WALL_CM,2);
        Serial.print(F("ARRIVAL CHECK wallOffset/agreement/yawError="));
        Serial.print(FRONT_CENTER_WALL_CM-settled,2);Serial.print('/');
        Serial.print(fabs(FRONT_CENTER_WALL_CM-settled+remaining),2);Serial.print('/');Serial.println(targetYaw-yawDeg,2);
        Serial.print(F("ARRIVAL CHECK startOffset/L/R="));
        Serial.print(cellOffsetCm,2);Serial.print('/');Serial.print((L-L0)/LEFT_TICKS_PER_CM,2);Serial.print('/');Serial.println((R-R0)/RIGHT_TICKS_PER_CM,2);
        if(settled>=2.0f && settled<=FRONT_SAFE_GAP_CM+0.8f && remaining>=-WALL_ARRIVAL_ERROR_CM && remaining<=MAX_EARLY_ARRIVAL_CM){
          float wallOffset=FRONT_CENTER_WALL_CM-settled;
          if(fabs(wallOffset+remaining)<=WALL_ARRIVAL_ERROR_CM){
            cellOffsetCm=wallOffset;Serial.print(F("MOVE WALL ARRIVAL offset cm="));Serial.println(cellOffsetCm);return true;
          }
        }
        // A nearly completed cell is not automatically a navigation fault.
        // Recheck while stationary; do not drive into the detected obstacle.
        // Never use this recovery to mark an exit probe as a cell arrival.
        if(markerForward && !exitProbe && isOpen(rowPos,colPos,heading) &&
           settled>1.0f && settled<=FRONT_SAFE_GAP_CM+1.0f &&
           remaining>=-WALL_ARRIVAL_ERROR_CM && remaining<=MAX_EARLY_ARRIVAL_CM){
          delay(60);updateGyro();
          float confirmed=filteredPing(FRONT_TRIG,FRONT_ECHO);
          if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
          takeTicks(L,R);
          float actualL=(L-L0)/LEFT_TICKS_PER_CM,actualR=(R-R0)/RIGHT_TICKS_PER_CM;
          float actualResidual=encoderResidual(actualL,actualR,1,yawDeg-startYaw);
          float offset=0;
          if(nearCentreArrival(cm,actualL,actualR,targetYaw-yawDeg,actualResidual,settled,confirmed,offset)){
            cellOffsetCm=offset;
            Serial.print(F("NEAR-CENTRE ARRIVAL ACCEPTED: offset cm="));Serial.println(cellOffsetCm,2);
            Serial.println(F("Continue BFS from reached cell; no further forward motion into wall"));
            return true;
          }
          Serial.print(F("ARRIVAL RECOVERY REJECT: front1/front2/residual/yaw="));
          Serial.print(settled,2);Serial.print('/');Serial.print(confirmed,2);Serial.print('/');
          Serial.print(actualResidual,2);Serial.print('/');Serial.println(targetYaw-yawDeg,2);
        }
        // Do not latch a fault on the first failed arrival comparison.
        // Keep the SAME encoder origin and only resume on fresh clearance.
        if(arrivalRecoveryAttempts<3){
          ++arrivalRecoveryAttempts;
          Serial.println(F("ARRIVAL AUTO RECOVERY: recheck before continuing"));
          float recoveredFront=-1;
          uint8_t result=retryCellArrival(cm,targetYaw,startYaw,L0,R0,recoveredFront);
          if(result==1)return true;
          if(failed||exitInterruptedMove||!gyroGood)return false;
          if(result==2){
            frontLog=recoveredFront;freshF=millis();
            leftLog=filteredPing(LEFT_TRIG,LEFT_ECHO);freshL=millis();
            rightLog=filteredPing(RIGHT_TRIG,RIGHT_ECHO);freshR=millis();
            bool paused=false;
            if(!gyroGood||serialAbort()||stopAtFinalWhite()||
               !serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,progress,paused,targetYaw,cm,L0,R0))return false;
            leftEstimate=leftLog;rightEstimate=rightLog;side=sideCorrection(leftLog,rightLog);
            t0+=millis()-pauseStart;lastL=lastR=millis();sensorSlot=0;lastPing=0;
            Serial.println(F("ARRIVAL ECHO CLEARED: resume original cell target"));
            continue;
          }
        }
        haltMotors();Serial.println(F("ARRIVAL RECOVERY EXHAUSTED: persistent obstacle or unverified pose"));return false;
      }
      }else {
      bool leftSide=slot==1;
      uint8_t trig=leftSide?LEFT_TRIG:RIGHT_TRIG;
      uint8_t echo=leftSide?LEFT_ECHO:RIGHT_ECHO;
      float gap=singlePing(trig,echo);
      bool paused=false;
      if(leftSide){leftLog=gap;freshL=millis();}else {rightLog=gap;freshR=millis();}
      unsigned long checkStart=millis();
      if(!serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,progress,paused,targetYaw,cm,L0,R0,leftSide?1:2))return false;
      if(paused){t0+=millis()-checkStart;leftEstimate=leftLog;rightEstimate=rightLog;}
      else if(leftSide)leftEstimate=updateSideEstimate(leftEstimate,leftLog);
      else rightEstimate=updateSideEstimate(rightEstimate,rightLog);
      if(paused){lastL=lastR=millis();sensorSlot=0;lastPing=0;delay(60);updateGyro();}
      side=sideCorrection(leftEstimate,rightEstimate);
      side.slow=side.slow || sideCorrection(leftLog,rightLog).slow || recovery.active;
      if(side.slow && !wasRecovering){
        Serial.print(F("SIDE RECOVERY L/R cm="));Serial.print(leftLog);Serial.print('/');Serial.println(rightLog);
      }else if(!side.slow && wasRecovering){
        Serial.println(F("SIDE RECOVERY: caution zone cleared"));
      }
      wasRecovering=side.slow;
      if(paused)continue;
      }
    }
    // Steer gently towards centre using a biased yaw reference. Unlike the old
    // controller, cumulative wheel difference cannot cancel deliberate steering.
    // Gyro-compensated residual and yaw recovery remain active.
    updateGyro();if(!gyroGood){haltMotors();return false;}
    ForwardWallControl predictive=forwardWallControl(leftLog,rightLog,leftEstimate,rightEstimate,
                                                     yawDeg-targetYaw,cm-progress,frontLog);
    float desiredYaw=targetYaw+((yawRecovering && !predictive.caution)?0.4f:1.0f)*predictive.bias;
    if(retry.missing){
      if(!singleSideEligible(retry,retry.missing,leftLog,rightLog,progress,targetYaw)){
        haltMotors();Serial.println(F("SINGLE WALL: bounded travel/yaw limit reached"));return false;
      }
      float visible=retry.missing>0?leftLog:rightLog;
      float cap=visible>=SINGLE_SIDE_REENTRY_GAP_CM?2.0f:SINGLE_SIDE_BIAS_DEG;
      desiredYaw=targetYaw+constrain(desiredYaw-targetYaw,-cap,cap);
      // With adequate visible gap and excessive away yaw, prioritize the
      // grid heading rather than asking for another away correction.
      if(fabs(yawDeg-targetYaw)>SINGLE_SIDE_MAX_YAW_DEG){
        desiredYaw=targetYaw;
      }
    }
    int base=travelBasePWM(completedMoves==0 && progress<START_SLOW_DISTANCE_CM,
                           cm-progress<6.0f,recovery.active||predictive.caution||encoderWarning||yawRecovering,side.slow,frontLog,
                           leftLog,rightLog,leftEstimate,rightEstimate,side.errorCm,
                           targetYaw-yawDeg);
    if(yawRecovering || (leftLog>0 && leftLog<SIDE_SOFT_GAP_CM) || (rightLog>0 && rightLog<SIDE_SOFT_GAP_CM))base=min(base,50);
    float residual=encoderResidual(dl,dr,1,yawDeg-startYaw);
    float trim=HEADING_KP*(desiredYaw-yawDeg)-ENC_RESIDUAL_KP*residual;
    trim=forwardAwayTrim(trim,predictive,yawDeg-targetYaw);
    if(retry.missing){base=min(base,SINGLE_SIDE_PWM);trim=constrain(trim,-5.0f,5.0f);}
    updateGyro();if(!gyroGood || serialAbort()){haltMotors();return false;}
    MotorPair cmd=translationPWM(motorStart,1,base,trim,dl,dr);
    if(traceEnabled && (lastTrace==0 || millis()-lastTrace>=TRACE_PERIOD_MS)){
      lastTrace=millis();Serial.print(F("MOVE L/R/target cm="));Serial.print(dl);Serial.print('/');Serial.print(dr);Serial.print('/');Serial.print(cm);
      Serial.print(F(" F/L/R="));Serial.print(frontLog);Serial.print('/');Serial.print(leftLog);Serial.print('/');Serial.print(rightLog);
      Serial.print(F(" yaw/trim="));Serial.print(yawDeg);Serial.print('/');Serial.print(trim);
      Serial.print(F(" filtered L/R="));Serial.print(leftEstimate);Serial.print('/');Serial.print(rightEstimate);
      Serial.print(F(" centreError/yawTarget/recover="));Serial.print(side.errorCm);Serial.print('/');Serial.print(desiredYaw);Serial.print('/');Serial.print(side.slow?1:0);Serial.print(F(" base PWM="));Serial.print(base);
      Serial.print(F(" actual PWM L/R="));Serial.print(cmd.l);Serial.print('/');Serial.print(cmd.r);
      Serial.print(F(" startupSync="));Serial.print(motorStart.complete?0:1);
      Serial.print(F(" encoder residual="));Serial.print(residual);
      Serial.print(F(" predicted L/R="));Serial.print(predictive.predictedLeft);Serial.print('/');Serial.print(predictive.predictedRight);
      Serial.print(F(" earlyAway="));Serial.println((int)predictive.away);
    }
    if(stopAtFinalWhite())return false;
    if(!motorStart.complete && (encoderWarning||yawRecovering||predictive.caution||recovery.active)){
      // Startup synchronization must not override clearance-related slowdown.
      cmd.l=min(cmd.l,base);cmd.r=min(cmd.r,base);
    }
    if(retry.missing){
      // Recheck after any blocking work, not just at the last side sample.
      takeTicks(L,R);float nowProgress=((L-L0)/LEFT_TICKS_PER_CM+(R-R0)/RIGHT_TICKS_PER_CM)*0.5f;
      if(nowProgress>=cm){haltMotors();cellOffsetCm=0;return true;}
      if(!singleSideEligible(retry,retry.missing,leftLog,rightLog,nowProgress,targetYaw) ||
         frontLog<=FRONT_SAFE_GAP_CM || !freshF || millis()-freshF>180UL){
        haltMotors();Serial.println(F("SINGLE WALL: travel or fresh front limit"));return false;
      }
      cmd.l=min(cmd.l,SINGLE_SIDE_PWM+5);cmd.r=min(cmd.r,SINGLE_SIDE_PWM+5);
    }
    drive(cmd.l,cmd.r);
    delay(4);
  }
  // All exits are bounded by the progress, safety and timeout checks above.
}
// Recover only along the short straight segment just driven. Require the
// original mapped footprint check, near-grid yaw and the unchanged shift
// controller's side/encoder/gyro guards. Never use the turn fallback here.
bool recoverInterruptedExit(){
  haltMotors();delay(60);updateGyro();
  if(!gyroGood||serialAbort()||!isExitEdge(rowPos,colPos,heading))return false;
  uint32_t l,r;takeTicks(l,r);
  float dl=(l-markerL0)/LEFT_TICKS_PER_CM,dr=(r-markerR0)/RIGHT_TICKS_PER_CM;
  float advance=(dl+dr)*0.5f,offset=markerOffset+advance;
  float yawError=yawDeg-90.0f*heading;
  yawError-=360.0f*roundf(yawError/360.0f);
  if(offset>EXIT_PROBE_MAX_OFFSET_CM+EXIT_RETREAT_TOL_CM || advance<0 ||
     advance>EXIT_PROBE_MAX_OFFSET_CM+START_MAX_OFFSET_CM+EXIT_RETREAT_TOL_CM ||
     fabs(dl-dr)>1.0f || fabs(yawError)>EXIT_RECOVERY_MAX_YAW_DEG)return false;
  if(advance<=ARRIVAL_TOL_CM){cellOffsetCm=offset;return true;}
  buildTurnWalls();
  float a=heading*90.0f,t=radiansLocal(a),fx=sinf(t),fy=-cosf(t);
  Pose p={cellX()+(AXLE_OFFSET_CM+offset)*fx,cellY()+(AXLE_OFFSET_CM+offset)*fy,a+yawError};
  Pose q={cellX()+(AXLE_OFFSET_CM+markerOffset)*fx,cellY()+(AXLE_OFFSET_CM+markerOffset)*fy,a};
  if(!sweepClear(p,q)){Serial.println(F("EXIT RETREAT: modeled sweep not clear"));return false;}
  Serial.print(F("EXIT RETREAT cm="));Serial.println(advance);
  uint32_t l0,r0;takeTicks(l0,r0);
  if(!shiftForTurn(-advance))return false;
  haltMotors();delay(60);updateGyro();takeTicks(l,r);
  float reverse=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
  if(!gyroGood||serialAbort()||fabs(reverse-advance)>EXIT_RETREAT_TOL_CM)return false;
  cellOffsetCm=offset-reverse;
  Serial.println(F("EXIT RETREAT OK: resume 16-cell exploration"));return true;
}
bool goCell(uint8_t d){
  if(!isOpen(rowPos,colPos,d))return false;
  if(heading!=d)return false;
  updateGyro();
  // If the preceding wall stop was short, preserve actual displacement.
  float target=CELL_CM-cellOffsetCm;
  exitInterruptedMove=false;
  markerForward=true;markerOffset=cellOffsetCm;takeTicks(markerL0,markerR0);
  bool moved=driveDistanceCm(target);markerForward=false;
  if(!moved && exitInterruptedMove && !failed){
    exitInterruptedMove=false;
    // No cell coordinate, traversal count or replay index is advanced.
    if(!recoverInterruptedExit()){die(F("Exit retreat unsafe or pose uncertain"));return false;}
    return true;
  }
  if(!moved)return false;
  markTraversed(rowPos,colPos,d);
  rowPos=uint8_t(int(rowPos)+DR[d]);colPos=uint8_t(int(colPos)+DC[d]);
  ++completedMoves;
  inferredStartRear=false;
  minRow=min(minRow,int(rowPos));maxRow=max(maxRow,int(rowPos));
  minCol=min(minCol,int(colPos));maxCol=max(maxCol,int(colPos));
  return true;
}

void printMap(){
  Serial.println(F("RELATIVE MAP 7x7: S=start, R=robot, ?=unknown; physical maze is 4x4"));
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
      else if(r==START_ROW && c==START_COL)Serial.print(F(" S "));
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

// =============== STATIONARY STARTUP WALL CHECK ===============
// Wall-reference estimate is only usable near a known cell centre. It is
// not a global localization method, and does not authorize any movement.
bool startupRecoveryPending=false;

bool startupCanDeferRecovery(float f,float l,float r){
  if(f<FRONT_WALL_DETECT_CM || f>=250.0f || l<=0 || r<=0 || l>=250.0f || r>=250.0f)return false;
  bool closeLeft=l<SIDE_SAFE_GAP_CM && r>=SIDE_RELEASE_GAP_CM;
  bool closeRight=r<SIDE_SAFE_GAP_CM && l>=SIDE_RELEASE_GAP_CM;
  return closeLeft!=closeRight;
}

bool startupWallCheck(){
  startupRecoveryPending=false;
  haltMotors();
  Serial.println(F("START WALL CHECK: stationary F/L/R scan"));
  float f=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM,'F');
  float l=scanPassage(LEFT_TRIG,LEFT_ECHO,WALL_DETECT_CM,'L');
  float r=scanPassage(RIGHT_TRIG,RIGHT_ECHO,WALL_DETECT_CM,'R');
  if(serialAbort() || !gyroGood)return false;
  WallRecovery startupRecovery={};
  bool initialRetry=false;
  if(wallIssue(startupRecovery,l,r)==WALL_HARD){
    Serial.println(F("START CLOSE WALL: recheck before first forward recovery"));
    if(recheckWallPair(l,r) || (!failed && gyroGood && recheckWallPair(l,r)) || (!failed && gyroGood && recheckWallPair(l,r))){
      if(!updateWallRecovery(startupRecovery,l,r))return false;
    }else{
      if(serialAbort() || !gyroGood)return false;
      // Never infer a clear front from the open opposite side reading.
      f=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM,'F');
      if(serialAbort() || !gyroGood)return false;
      if(!startupCanDeferRecovery(f,l,r)){
        Serial.println(F("START RECOVERY STOP: no confirmed forward recovery corridor"));return false;
      }
      if(!CLOSE_RECOVERY_GEOMETRY_VERIFIED){
        Serial.println(F("START RECOVERY BLOCKED: calibrate sensor offsets, footprint and pulse/coast travel; enable verified recovery"));return false;
      }
      // The actual recovery is performed in driveDistanceCm with the original
      // encoder origin. No displacement or map update is made here.
      startupRecoveryPending=true;
      Serial.println(F("START RECOVERY PENDING: first forward cell will correct close wall"));
    }
  }else if(!serviceWallRecovery(startupRecovery,l,r,0,initialRetry))return false;
  if(f>0 && f<FRONT_WALL_DETECT_CM){
    float estimate=FRONT_CENTER_WALL_CM-f;
    if(fabs(estimate)>START_MAX_OFFSET_CM){
      Serial.println(F("START STOP: front wall inconsistent with near-centre placement"));return false;
    }
    cellOffsetCm=estimate;
  }
  SideCorrection wall=sideCorrection(l,r);
  Serial.print(F("START WALL L/R/error/yaw bias="));Serial.print(l);Serial.print('/');Serial.print(r);Serial.print('/');Serial.print(wall.errorCm);Serial.print('/');Serial.println(wall.yawBias);
  Serial.print(F("START longitudinal offset estimate cm="));Serial.println(cellOffsetCm);
  Serial.println(F("START: wall steering enabled from first safe translation"));
  return gyroGood && !serialAbort();
}

// =============== 4x4 EEPROM / ROUTE MANAGEMENT ===============
void showMemoryStatus(){
  Serial.print(F("4x4 completed attempts: "));Serial.println(memory4.completed());
  Serial.print(F("4x4 next attempt: "));Serial.println(memory4.nextAttempt());
  if(memory4.completed()){
    MazeMemory4::Route p{};const MazeMemory4::Map &m=memory4.map();
    if(MazeMemory4::shortest(m,m.start,m.goal,p)){
      Serial.print(F("Saved shortest path: "));Serial.print(p.length);Serial.print(F(" cells | "));
      for(uint8_t i=0;i<p.length;i++)Serial.print(DIR_LABEL[p.direction[i]]);
      Serial.print(F(" | exit="));Serial.println(DIR_LABEL[m.goalHeading]);
    }
  }
  for(uint8_t a=1;a<=memory4.completed();a++){
    Serial.print(F("Attempt "));Serial.print(a);Serial.print(F(" elapsed ms: "));Serial.println(memory4.elapsed(a));
  }
}
void stoppedCommands(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='r'||ch=='R'){
      Serial.println(memory4.reset()?F("4x4 EEPROM cleared; reposition and restart"):F("4x4 reset failed"));
      showMemoryStatus();
    }else if(ch=='s'||ch=='S')showMemoryStatus();
  }
}
void closeGraphBoundary(){
  for(int r=minRow;r<=maxRow;r++)for(int c=minCol;c<=maxCol;c++)for(uint8_t d=0;d<4;d++){
    int nr=r+DR[d],nc=c+DC[d];
    if(nr<minRow||nr>maxRow||nc<minCol||nc>maxCol)setEdge(r,c,d,true);
  }
  for(uint8_t d=0;d<4;d++)if(!isOpen(rowPos,colPos,d))liveOpenMask&=uint8_t(~dirBit(d));
}
bool identifyBoundaryExit(){
  if(exitRow>=0)return true;
  int er=-1,ec=-1;uint8_t ed=0;
  for(int r=minRow;r<=maxRow;r++)for(int c=minCol;c<=maxCol;c++)for(uint8_t d=0;d<4;d++){
    int nr=r+DR[d],nc=c+DC[d];
    if(nr>=minRow&&nr<=maxRow&&nc>=minCol&&nc<=maxCol)continue;
    if(!(observedOpen[idAt(r,c)]&dirBit(d)))continue;
    if(er>=0)return false; // ambiguous, e.g. entrance also open
    er=r;ec=c;ed=d;
  }
  return er>=0&&rememberExit(er,ec,ed,false);
}
bool exportLearnedMap(){
  if(visitedCount!=16||maxRow-minRow!=3||maxCol-minCol!=3||exitRow<minRow||exitRow>maxRow||exitCol<minCol||exitCol>maxCol)return false;
  memset(&learned4,0,sizeof(learned4));learned4.size=4;
  learned4.start=(START_ROW-minRow)*4+START_COL-minCol;learned4.startHeading=START_HEADING;
  learned4.goal=(exitRow-minRow)*4+exitCol-minCol;learned4.goalHeading=exitDir;
  for(uint8_t i=0;i<16;i++){
    uint8_t id=idAt(minRow+i/4,minCol+i%4);
    if(!grid[id].visited)return false;
    learned4.cell[i].known=grid[id].known&15;learned4.cell[i].wall=grid[id].wall&15;
  }
  learned4.cell[learned4.goal].known|=dirBit(exitDir);
  learned4.cell[learned4.goal].wall&=uint8_t(~dirBit(exitDir));
  return MazeMemory4::validMap(learned4,4);
}
void importLearnedMap(){
  learned4=memory4.map();
  minRow=START_ROW-learned4.start/4;minCol=START_COL-learned4.start%4;
  maxRow=minRow+3;maxCol=minCol+3;
  exitRow=minRow+learned4.goal/4;exitCol=minCol+learned4.goal%4;exitDir=learned4.goalHeading;
  for(uint8_t i=0;i<16;i++){
    uint8_t id=idAt(minRow+i/4,minCol+i%4);
    grid[id].known=learned4.cell[i].known;grid[id].wall=learned4.cell[i].wall;grid[id].visited=1;
  }
  grid[idAt(exitRow,exitCol)].wall|=dirBit(exitDir); // never traverse in graph
  visitedCount=16;
}
bool startShortestRoute(){
  if(rowPos<minRow||rowPos>maxRow||colPos<minCol||colPos>maxCol)return false;
  uint8_t src=(rowPos-minRow)*4+colPos-minCol;
  if(!MazeMemory4::shortest(learned4,src,learned4.goal,plannedRoute))return false;
  routeIndex=0;routeActive=true;
  Serial.print(F("SHORTEST ROUTE length="));Serial.print(plannedRoute.length);Serial.print(F(" dirs="));
  for(uint8_t i=0;i<plannedRoute.length;i++)Serial.print(DIR_LABEL[plannedRoute.direction[i]]);
  Serial.println();return true;
}
void finishAtExit(){
  haltMotors();
  if(rowPos!=exitRow||colPos!=exitCol||!routeActive||routeIndex!=plannedRoute.length||failed ||
     (runAttempt==1 && visitedCount!=PHYSICAL_CELLS)){die(F("Invalid exit pose or incomplete exploration"));return;}
  // A fresh side/front scan (or remembered rear observation in the same run)
  // must establish the physical exit before using the original turn sequence.
  if(!(observedOpen[idAt(rowPos,colPos)]&dirBit(exitDir))){die(F("Exit not observed open; check approach"));return;}
  if(startupRecoveryPending){die(F("Exit alignment blocked by startup recovery"));return;}
  exitFacing=true;liveOpenMask|=dirBit(exitDir);
  if(!face(exitDir)){exitFacing=false;if(!failed)die(F("Exit alignment turn rejected"));return;}
  float front=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
  if(serialAbort()||!gyroGood||front<FRONT_WALL_DETECT_CM-cellOffsetCm){exitFacing=false;if(!failed)die(F("Exit front not confirmed open"));return;}
  exitVerified=false; // require fresh physical marker on every successful run
  if(checkStationaryMarker()){exitFacing=false;return;}
  if(!exitVerified){
    // If the marker lies slightly beyond the centre, use the original
    // guarded forward controller for a bounded approach, not a 25 cm move.
    float distance=EXIT_PROBE_MAX_OFFSET_CM-cellOffsetCm;
    if(distance<=0 || distance>EXIT_PROBE_MAX_OFFSET_CM+START_MAX_OFFSET_CM){
      exitFacing=false;die(F("Exit marker outside calibrated approach"));return;
    }
    Serial.print(F("FINAL EXIT PROBE max cm="));Serial.println(distance);
    exitProbe=true;markerForward=true;markerOffset=cellOffsetCm;
    bool travelledWithoutMarker=driveDistanceCm(distance);
    markerForward=false;exitProbe=false;haltMotors();
    if(travelledWithoutMarker||!exitVerified||failed){
      exitFacing=false;if(!failed)die(F("Exit white not confirmed within bounded approach"));return;
    }
  }
  exitFacing=false;haltMotors();
  bool ok=runAttempt==1?memory4.finishFirst(learned4,millis()-runStartMs):memory4.finishReplay(runAttempt,millis()-runStartMs);
  if(!ok){die(F("EEPROM commit failed"));return;}
  destinationReached=true;done=true;started=false;
  Serial.println(F("4x4 ATTEMPT COMPLETED AND SAVED - WHITE EXIT CONFIRMED"));showMemoryStatus();
  Serial.println(F("Standalone test: reposition at SAME start and heading, power-cycle. R resets memory."));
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
  Serial.println(F("V30-4-MEM: opening-aware grid alignment / 4x4 three attempts"));
  if(!memory4.begin()){die(F("4x4 EEPROM invalid; R resets while stopped"));return;}
  runAttempt=memory4.nextAttempt();showMemoryStatus();
  if(!runAttempt){done=true;Serial.println(F("All three attempts complete"));return;}
  if(runAttempt>1){importLearnedMap();if(!startShortestRoute()){die(F("Saved route invalid"));return;}}
  if(START_ROW>=ROWS||START_COL>=COLS||START_HEADING>3){die(F("INVALID START ROW/COL/HEADING"));return;}
  if(USE_TESTED_TURN_FALLBACK)Serial.println(F("SUPERVISED TURN MODE: preverified physical clearance required"));
  Serial.println(F("Hold robot STILL for MPU6050 calibration"));
  if(!gyroInit()){die(F("MPU6050 initialisation failed"));return;}
  Serial.println(F("STARTUP: keep robot still; automatic start in 3 seconds"));
  unsigned long waitStart=millis();
  while(millis()-waitStart<START_DELAY_MS){if(serialAbort())return;updateGyro();if(!gyroGood){die(F("Gyro failure"));return;}delay(5);}
  if(!startupWallCheck()){if(!failed)die(F("Startup wall/pose check failed"));return;}
  started=AUTO_START;runStartMs=millis();
  Serial.println(F("AUTO START: SOLVER START (no commands required)"));
}
void loop(){
  if(gyroGood)updateGyro();
  if(failed||done||!started){haltMotors();stoppedCommands();delay(10);return;}
  if(serialAbort())return;
  if(!scanCell()){die(F("Cell scan or safe-turn check failed"));return;}
  for(uint8_t retry=1; liveUnknownMask && retry<SCAN_RETRIES; ++retry){
    haltMotors();
    if(!scanCell()){die(F("Cell rescan failed"));return;}
  }
  if(checkStationaryMarker())return;
  // A deferred startup correction may only use the live-confirmed front.
  // Do not pivot or reverse from the close-wall pose if the scan changes.
  if(startupRecoveryPending && completedMoves==0 &&
     (!(liveOpenMask&dirBit(heading)) || (liveUnknownMask&dirBit(heading)))){
    die(F("START RECOVERY STOP: front passage no longer confirmed"));return;
  }
  // At a fresh start, three measured walls imply an open rear only if
  // every physical maze cell is connected. Double-check the observations.
  if(atDeadEnd() && !isOpen(rowPos,colPos,opp(heading))){
    const uint8_t id=idAt(rowPos,colPos), back=opp(heading);
    const bool fresh=completedMoves==0 && rowPos==START_ROW && colPos==START_COL;
    if(!fresh || !CONNECTED_MAZE_START || (grid[id].known&dirBit(back))){
      die(F("Dead end: no known rear exit"));return;
    }
    if(!scanCell()){die(F("Start rear inference rescan failed"));return;}
    if(!atDeadEnd())return; // do not infer on inconsistent/unknown scans
    setEdge(rowPos,colPos,back,false);
    if(!isOpen(rowPos,colPos,back)){die(F("Inferred rear exit outside maze bounds"));return;}
    liveOpenMask|=dirBit(back);
    inferredStartRear=true;
    Serial.println(F("START DEAD END: rear inferred from connected maze; verify after turn"));
  }
  if(runAttempt==1 && !routeActive && visitedCount==PHYSICAL_CELLS){
    closeGraphBoundary();
    if(!identifyBoundaryExit()){die(F("16/16 visited; no unique recorded exit"));return;}
    if(exportLearnedMap()){
      Serial.println(F("16/16 cells mapped: returning to exit"));
      if(!startShortestRoute()){die(F("Cannot route to exit"));return;}
    }
  }
  if(routeActive && routeIndex==plannedRoute.length){finishAtExit();return;}
  if(completedMoves>=MAX_CELL_MOVES){die(F("Exploration movement limit; check localization"));return;}
  uint8_t blockedFirst=0;
  while(!failed){
    // Preserve original initial straight preference to avoid an unmeasured rear shift.
    // After the first cell movement, use global nearest-unvisited BFS every time.
    bool freshUnknownRear=completedMoves==0 && rowPos==START_ROW && colPos==START_COL &&
                          !(grid[idAt(rowPos,colPos)].known&dirBit(opp(heading)));
    int next=routeActive?plannedRoute.direction[routeIndex]:
      ((freshUnknownRear && (liveOpenMask&dirBit(heading)) && !(blockedFirst&dirBit(heading)))?heading:selectNextDirection(blockedFirst));
    if(routeActive && (!(liveOpenMask&dirBit(next)) || !isOpen(rowPos,colPos,next))){die(F("Saved route not live-confirmed"));return;}
    // With three confirmed walls, BFS can only select the rear passage.
    // Do not force a U-turn if BFS has no remaining exploration route.
    if(atDeadEnd() && next>=0 && next!=opp(heading)){
      die(F("Dead-end navigation inconsistency"));return;
    }
    if(next==-2){delay(100);return;}
    if(next<0){
      haltMotors();
      if(visitedCount==PHYSICAL_CELLS)Serial.println(F("STOP: map/exit incomplete; EEPROM not advanced"));
      else if(liveUnknownMask)Serial.println(F("STOP: unresolved ultrasonic passage; inspect raw F/L/R readings in log"));
      else Serial.println(F("STOP: no confirmed reachable and turn-feasible route"));
      Serial.print(F("INCOMPLETE COVERAGE visited="));Serial.print(visitedCount);Serial.print('/');Serial.println(PHYSICAL_CELLS);
      printMap();done=true;return;
    }
    if(startupRecoveryPending && completedMoves==0 && next!=heading){
      die(F("START RECOVERY STOP: forward correction required before any turn"));return;
    }
    Serial.print(F("SELECT direction="));Serial.println(DIR_LABEL[next]);
    uint8_t d=(uint8_t)next;
    uint8_t id=idAt(rowPos,colPos),oldHeading=heading;
    bool previouslyRejected=(rejectedTurns[id][oldHeading]&dirBit(d))!=0;
    bool turned=!previouslyRejected && face(d);
    if(!turned){
      if(failed || done)return; // destination or motion fault: never blindly reverse
      if(!gyroGood){die(F("Gyro failure before recovery"));return;}
      if(routeActive){die(F("Saved route turn rejected"));return;}
      rejectedTurns[id][oldHeading]|=dirBit(d); // stay in same cell; no movement occurred
      Serial.println(F("SELECT: requested turn unavailable"));
      blockedFirst|=dirBit(d); // local feasibility, not a physical wall
      continue;
    }
    float front=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
    if(serialAbort())return;
    if(!gyroGood){die(F("Gyro failure"));return;}
    Serial.print(F("POST TURN front cm="));Serial.println(front);
    if(front<=0){
      haltMotors();
      for(uint8_t retry=1; retry<SCAN_RETRIES && front<=0; ++retry){
        front=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
        if(serialAbort())return;
        if(!gyroGood){die(F("Gyro failure"));return;}
      }
      if(front<=0){die(F("No confirmed front echo after turn"));return;}
    }
    if(front<FRONT_WALL_DETECT_CM-cellOffsetCm){
      Serial.println(F("POST TURN REJECT: front classified wall"));setEdge(rowPos,colPos,heading,true);
      if(inferredStartRear || routeActive){die(F("Planned passage was not confirmed"));return;}
      haltMotors();return;
    }
    inferredStartRear=false;
    observedOpen[idAt(rowPos,colPos)]|=dirBit(heading);
    if(checkStationaryMarker())return;
    // A newly recognised exit is not a cell move. Explore remaining cells.
    if(isExitEdge(rowPos,colPos,heading)){if(routeActive)die(F("Saved route points outside maze"));return;}
    Serial.println(F("PASSAGE CONFIRMED: begin next-cell travel with wall recovery"));
    if(!goCell((uint8_t)next)){die(F("Movement failed; pose uncertain"));return;}
    startupRecoveryPending=false;
    if(routeActive)++routeIndex;
    return;
  }
}
