// V56: flood-fill exploration (corner-first exit search, proof-directed cells); BFS kept as fallback.
//      Spec approach-marker pattern (dark centre / white flanks) added to IR marker detection.
// V55: faster Attempt 1, adaptive mapping scans, proven-route batching, automatic line bridge.
// V54 corner alignment and turn/recovery guards preserved. Supervised calibration required.
// 90 s is a target, not a measured result. 9x9 controller is not included.
// V54: wall-referenced corner axle alignment; original turn guard and V53 explore speeds retained.
// V53-4-MEM: faster ordinary Attempt 1 exploration; preserve marker/recovery/turn speeds.
// V52-4-MEM: geometry-corrected wall centring, damped yaw, V51 reverse recovery.
// Wall-controller tuning is provisional; raw safety thresholds, BFS, turns and IR unchanged.
// Based on the supplied V49 variant with all eight IR thresholds = 370.
// Original BFS, turn controller, IR and EEPROM unchanged. No blind reverse.
// Reverse is restricted to a recently clear, modeled straight path; test under supervision.
// Assumption: competition start and exit are distinct. Normal-floor IR evidence required in attempt 1.
// V47: non-latching motion recovery; retry stationary sensor clearance on same target.
// Persistent hardware failure or uncertain pose holds motors off; never invent arrival.
// V46: retry pre-motion cell/replay failures without advancing the map or route.
// A failed powered move still requires verified localization; never assume arrival.
// V45: axle-arrival settling tolerance is diagnostic only; retain measured offset.
// V44: recovery-first V43 variant; retain BFS, marker detection and EEPROM.
// Recoverable motion errors retry the same encoder origin / gyro target.
// Genuine collision risk, loss of localization, emergency abort and hardware faults remain guarded.
// Stationary scans and turn/marker settling remain required by the existing planner.
// Supervised bench and floor testing required; thresholds are not hardware validated.
// V43: axle-centred early arrival, direct turns, and offset-aware U-turns.
// Preserve V42 recovery, BFS/shortest proof, IR, EEPROM and gyro rotation controller.
// Exploration: approach internal cells with axle near centre; replay: do so before turns.
// Known/marked exit and last-cell probes retain original marker approach.
// The 4.7 cm front turn target is based on the existing 2.5 cm reference.
// Supervised floor calibration required; do not treat this as measured braking clearance.
// V42: stationary wall-referenced arrival recovery for bounded encoder under-travel.
// V41: retain conservative fresh side-opening evidence for the selected turn.
// No-echo recovery is bounded; never classify an unknown edge as open from silence.
// V40: stop exploration when confirmed shortest path equals optimistic lower bound
// for every consistent 4x4 placement. Partial-map EEPROM; faster straight replay.
// V37: preemptive close-wall correction during forward compensation; preserve 16-cell BFS.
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
  Fixed U-turn: reverse axle offset (2.2 cm), pivot 180 degrees, forward axle offset (2.2 cm).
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
// Unknown edges are available ONLY to the optimistic lower-bound search.
inline bool optimisticOpen(const Map &m,uint8_t id,uint8_t d){
  int n=neighbor(m.size,id,d);if(n<0)return false;
  uint8_t b=directionBit(d),o=directionBit((d+2)&3);
  return !((m.cell[id].known&m.cell[id].wall&b)||(m.cell[n].known&m.cell[n].wall&o));
}
// FLOOD FILL on the saved 4x4 map: dist[cell] = number of cells from `goal`.
// The wave starts at the goal (0) and spreads through open edges (1, 2, 3...).
// optimistic=true treats unknown edges as open (lower bound used for the proof);
// optimistic=false uses only confirmed-open edges (the route actually driven).
inline void floodFill(const Map &m,uint8_t goal,bool optimistic,uint8_t (&dist)[16]){
  memset(dist,255,16);uint8_t q[16],h=0,t=0;
  if(goal>=16)return;dist[goal]=0;q[t++]=goal;
  while(h<t){uint8_t id=q[h++];for(uint8_t d=0;d<4;d++){
    if(!(optimistic?optimisticOpen(m,id,d):open(m,id,d)))continue;
    uint8_t n=uint8_t(neighbor(4,id,d));if(dist[n]!=255)continue;
    dist[n]=dist[id]+1;q[t++]=n;
  }}
}
inline uint8_t quarterTurns(uint8_t a,uint8_t b){uint8_t d=(a-b)&3;return d==3?1:d;}
// Minimize cell moves first; among equally short routes minimize quarter turns
// (including the final facing direction). Fixed NESW tie order.
inline bool shortestFacing(const Map &m,uint8_t source,uint8_t facing,uint8_t target,Route &out){
  out.length=0;if(m.size!=4||source>=16||target>=16||facing>3||m.goalHeading>3)return false;
  uint8_t dist[16];floodFill(m,target,false,dist);if(dist[source]==255)return false;
  uint8_t turns[16][4];memset(turns,255,sizeof(turns));
  for(uint8_t h=0;h<4;h++)turns[target][h]=quarterTurns(h,m.goalHeading);
  for(uint8_t level=1;level<=15;level++)for(uint8_t id=0;id<16;id++)if(dist[id]==level)
    for(uint8_t h=0;h<4;h++)for(uint8_t d=0;d<4;d++)if(open(m,id,d)){
      uint8_t n=uint8_t(neighbor(4,id,d));if(dist[n]+1!=level)continue;
      uint8_t cost=quarterTurns(h,d)+turns[n][d];if(cost<turns[id][h])turns[id][h]=cost;
    }
  uint8_t id=source,h=facing;
  while(id!=target){bool found=false;for(uint8_t d=0;d<4;d++)if(open(m,id,d)){
    uint8_t n=uint8_t(neighbor(4,id,d));
    if(dist[n]+1!=dist[id]||quarterTurns(h,d)+turns[n][d]!=turns[id][h])continue;
    out.direction[out.length++]=d;id=n;h=d;found=true;break;
  }if(!found)return false;}
  return true;
}
inline bool shortest(const Map &m,uint8_t source,uint8_t target,Route &out){return shortestFacing(m,source,m.startHeading,target,out);}
// Partial maps are valid only when the confirmed route equals the optimistic
// distance. No unknown edge is converted into a wall to force equality.
inline bool validMap(const Map &m,uint8_t expected){
  if(expected!=4||m.size!=4||m.start>=16||m.goal>=16||m.startHeading>3||m.goalHeading>3)return false;
  if(neighbor(4,m.goal,m.goalHeading)>=0)return false;
  uint8_t b=directionBit(m.goalHeading);
  if(!(m.cell[m.goal].known&b)||(m.cell[m.goal].wall&b))return false;
  for(uint8_t id=0;id<16;id++){
    if((m.cell[id].known|m.cell[id].wall)&0xf0)return false;
    if(m.cell[id].wall&~m.cell[id].known)return false;
    for(uint8_t d=0;d<4;d++){
      int n=neighbor(4,id,d);if(n<0)continue;
      uint8_t b=directionBit(d),o=directionBit((d+2)&3);
      if(bool(m.cell[id].known&b)!=bool(m.cell[n].known&o))return false;
      if((m.cell[id].known&b)&&bool(m.cell[id].wall&b)!=bool(m.cell[n].wall&o))return false;
    }
  }
  uint8_t confirmed[16],optimistic[16];floodFill(m,m.goal,false,confirmed);floodFill(m,m.goal,true,optimistic);
  return confirmed[m.start]!=255 && confirmed[m.start]==optimistic[m.start];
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
    if(nextAttempt()!=1||m.start==m.goal||!validMap(m,4))return false;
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
// V58: these were constants; they are now set per section by configureMazeA()/configureMazeB().
// Section A (4x4): 7x7 relative frame, start at (3,3), any start pose.
// Section B (9x9): 9x17 frame. The robot enters through the only opening (bottom edge)
// heading N, so the start is on the bottom row (8) and its column is unknown (+-8).
uint8_t MAZE_SIZE = 4;
uint8_t PHYSICAL_CELLS = 16;
uint8_t ROWS = 7; // relative coordinate storage only
uint8_t COLS = 7;
// Relative north = robot's physical heading when powered on (A) / on entering B.
uint8_t START_ROW = 3;
uint8_t START_COL = 3;
void configureMazeA(){MAZE_SIZE=4;PHYSICAL_CELLS=16;ROWS=7;COLS=7;START_ROW=3;START_COL=3;}
void configureMazeB(){MAZE_SIZE=9;PHYSICAL_CELLS=81;ROWS=9;COLS=17;START_ROW=8;START_COL=8;}
const uint8_t START_HEADING = 0;
// Start solving automatically after power-on calibration and startup delay.
const bool AUTO_START = true;
// V59i: bench testing - after calibration wait for 'g' over serial instead of starting by itself.
// MUST be false for the competition (no PC there, and no reprogramming during trials).
const bool WAIT_FOR_SERIAL_GO = true; // V59ze: bench mode again (wait for g). Set false for the competition.
const unsigned long START_DELAY_MS = 1500; // V59f: was 3000 (gyro calibration already needs stillness)
const unsigned long TRACE_PERIOD_MS = 250;
// New chassis geometry (2026-12-05); motion/control logic retained.
const float FRONT_SENSOR_TO_AXLE_CM = 6.2f;
const float IR_TO_AXLE_CM = 4.7f;
// V57c: was 6.75. Logs show L+R ~= 10 cm in two-wall corridors, so centred ~= 5.0 per side.
const float LEFT_CENTER_WALL_CM = 5.0f; // measure each with robot physically centred
const float RIGHT_CENTER_WALL_CM = 5.0f; // independently adjustable for mounting asymmetry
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
// V59: shorter fixed pauses in the turn sequence (were 50/75 ms, settle 90 ms).
const unsigned long TURN_PAUSE_MS = 25UL;
const unsigned long TURN_SETTLE_MS = 60UL; // yaw must stay inside tolerance this long
const float TURN_FRONT_MIN_CM = 3.0f;
const float TURN_SIDE_MIN_CM = 3.0f;
const float WHEEL_OUTER_WIDTH_CM = 18.0f; // previous measurement; verify
const float WHEEL_DIAMETER_CM = 6.3f;
const float IR_ARRAY_WIDTH_CM = 6.0f; // measured array width
const float FRONT_SENSOR_WIDTH_CM = 5.0f; // assumed envelope; verify
const float FRONT_CENTER_WALL_CM = 2.5f; // measured reference, not safety limit
const float FRONT_WALL_DETECT_CM = 15.0f;
const float WALL_DETECT_CM = 20.0f;
const float SIDE_FOLLOW_CM = 11.5f;
// A sensor gap is NOT wheel clearance. At 7.5 cm centred, the 18 cm
// wheel span in a 24 cm corridor leaves about 3 cm to either wall.
// A 5 cm reading may leave only 0.5 cm at the wheel: keep a hard floor.
const float SIDE_SAFE_GAP_CM = 2.5f; // V3 hard floor; verify actual sensor-to-body clearance
// V57c: shifted down 1.75 cm with the centre reference (were 6.1 / 6.4 / 7.0), so
// recovery starts only when genuinely close, not whenever the robot is centred.
const float SIDE_SOFT_GAP_CM = 4.35f; // slow continuous recovery instead of a centring fault
const float SIDE_RELEASE_GAP_CM = 4.65f; // hysteresis
const uint8_t WALL_RECHECK_LIMIT = 4; // per translation
const uint8_t WALL_RECHECK_PAIRS = 5; // two consecutive valid safe pairs required
const float COMP_RECOVERY_YAW_DEG = 6.0f; // provisional, keep supervised
// V57g: was 5.25, ABOVE the 5.0 centre, so a centred robot was always "near" and slow.
const float SIDE_RECOVER_GAP_CM = 4.5f;
const float SIDE_CENTER_DEADBAND_CM = 0.15f;
const float SIDE_FILTER_ALPHA = 0.55f; // new sample weight; smooth control-only echo noise
const float SIDE_FILTER_JUMP_CM = 2.0f; // bypass smoothing on a geometry change
const float SIDE_YAW_KP = 4.5f; // V59c: was 3.5 (V57c), 5.5 before that. Degrees of requested yaw per cm of lateral error
const float SIDE_MAX_YAW_DEG = 8.0f; // V59c: was 6 (V57c), 10 before; still well below the 15 deg move stop
// Forward travel only; these are conservative initial tuning values, not measured clearance.
const float FORWARD_LOOKAHEAD_CM = 7.0f;
// V57e: shifted down 1.75 cm with the 5.0 cm centre (were 6.6 / 6.0); otherwise a
// centred robot next to ONE wall counted as "danger" and always steered away.
const float FORWARD_CAUTION_CM = 4.85f;
const float FORWARD_URGENT_CM = 4.25f;
// V57e: with one wall only, allow a gentle steer TOWARD it when the robot is farther
// than centre, but only while the wall reading is stable (not a doorway edge).
const float SINGLE_WALL_TOWARD_DEG = 2.5f;
const float SINGLE_WALL_STABLE_CM = 1.0f; // |raw - filtered| for a continuous wall
const float FORWARD_MAX_AWAY_YAW_DEG = 10.0f;
const float FORWARD_ONE_WALL_APPROACH_DEG = 5.0f;
const float FORWARD_MIN_AWAY_TRIM = 8.0f;
// V52: yaw-rate damping (PWM per deg/s), slew limits and smooth clearance demand.
const float WALL_YAW_RATE_KD = 0.10f;
const float WALL_BIAS_SLEW_DEG_S = 30.0f;
const float WALL_CAUTION_SLEW_DEG_S = 75.0f;
const float WALL_OPENING_CAP_DEG = 4.0f;
const float WALL_ARRIVAL_BLEND_CM = 6.0f;
const float WALL_DUAL_CAUTION_CAP_DEG = 6.0f;

const float START_SLOW_DISTANCE_CM = 8.0f;
const float START_MAX_OFFSET_CM = 3.5f;
const float COMP_MAX_YAW_BIAS_DEG = 2.0f; // keep short shifts close to planned path
const unsigned long US_SLOT_MS = 30UL; // F,L,F,R; each side repeats about 120 ms
// V59f: gap after each stationary ping (was 60 ms). Pings time out at 16 ms and a silent
// HC-SR04 is busy ~38 ms, so 40 ms after the timeout keeps >= 56 ms per sensor cycle.
const unsigned long US_PING_GAP_MS = 40UL;
const float AXLE_OFFSET_CM = 2.2f;
// Intentional early arrival: logical chassis centre stays 2.2 cm behind tile centre.
const float FRONT_TURN_TARGET_CM = FRONT_CENTER_WALL_CM + AXLE_OFFSET_CM; // 4.7 cm
const float TURN_ALIGN_TOL_CM = ARRIVAL_TOL_CM; // skip a tiny correction only within 0.35 cm
const float TURN_APPROACH_OFFSET_CM = -AXLE_OFFSET_CM;
const float CHASSIS_LENGTH_CM = 13.4f;
const float CHASSIS_WIDTH_CM = 11.8f; // measured chassis; wheel envelope remains 18 cm
const float FRONT_SENSOR_TO_CHASSIS_CM = AXLE_OFFSET_CM + FRONT_SENSOR_TO_AXLE_CM; // 8.4 cm
const float TURN_MARGIN_CM = 0.6f; // provisional, includes tracking uncertainty

// Automatic close-gap recovery: measured geometry with provisional pulse/coast bounds.
// Supervised floor test required; the numeric bounds are not hardware-verified.
// Positive longitudinal offset is FORWARD of axle. Every pulse is clearance checked.
const float CLOSE_LEFT_SENSOR_FORWARD_CM = 2.7f; // measured
const float CLOSE_RIGHT_SENSOR_FORWARD_CM = 2.7f; // measured
const float CLOSE_LEFT_SENSOR_INBOARD_CM = 2.0f; // measured
const float CLOSE_RIGHT_SENSOR_INBOARD_CM = 2.0f; // measured
const float CLOSE_BODY_FORWARD_CM = 6.2f; // measured frontmost extent
const float CLOSE_BODY_REAR_CM = CHASSIS_LENGTH_CM*0.5f + AXLE_OFFSET_CM; // conservative 8.9 cm; measured rear 7.2 cm
const float CLOSE_BODY_MARGIN_CM = 0.35f; // includes desired reserve; increase after measurement
const float CLOSE_YAW_RESERVE_DEG = 1.0f; // must exceed measured pulse/coast overshoot
const float CLOSE_TRAVEL_RESERVE_CM = 0.8f; // must exceed pulse plus coasting travel
const float CLOSE_PULSE_CM = 0.35f;
const unsigned long CLOSE_PULSE_MS = 80UL;
const float CLOSE_MAX_TRAVEL_CM = 5.0f;
const unsigned long CLOSE_MAX_MS = 14000UL;
const float CLOSE_RELEASE_CM = SIDE_SAFE_GAP_CM + 0.2f; // return to continuous centring as soon as hard gap clears
const int CLOSE_BASE_PWM = 50; // verify both wheels start reliably at this PWM
const int CLOSE_TRIM_MAX = 5;
const float CLOSE_MIN_OPPOSITE_CM = SIDE_RELEASE_GAP_CM;
const uint8_t CLOSE_CONFIRM_PAIRS = 2;


const float LEFT_TICKS_PER_CM = 23.50f;   // verify with CHANGE interrupt
const float RIGHT_TICKS_PER_CM = 23.36f;
// Robot PWM (adjust only after testing straight and turns).
const int NAV_PWM = 84, NAV_SLOW_PWM = 55; // +10% ordinary travel; preserve slow zones
const int NAV_CRUISE_PWM = 91; // +10% stable, clear travel only
const int NORMAL_TRAVEL_MAX_PWM = 83; // original V52 cap for replay and other moves
// Attempt 1 ordinary internal-cell exploration only. Floor-test these values.
const int EXPLORE_NAV_PWM = 115; // V59b: was 100
const int EXPLORE_CRUISE_PWM = 125; // V59b: was 110
const int EXPLORE_CENTERED_PWM = 80; // V59b: was 70
const int EXPLORE_MAX_PWM = 140; // V59b: 125 + MAX_TRIM (13), was 123
const int EXPLORE_MARKER_WINDOW_PWM = 60; // only with fresh clear F/L/R and stable heading
const int NAV_CENTERED_PWM = 55; // nonzero, conservative speed in narrow corridors
const int SHIFT_NAV_PWM = 66; // keep compensated-turn translation at its previous speed
const float SPEED_MIN_SIDE_CM = 4.0f; // V57g: was 6.5 (old 6.75 centre); cruise was never reached
// V57g smooth speed: ramp the base PWM instead of stepping it; drop instantly only for safety.
const float SPEED_RAMP_UP_PWM_S = 350.0f; // V59b: was 250
const float SPEED_RAMP_DOWN_PWM_S = 600.0f;
const unsigned long SPEED_UP_HOLD_MS = 150UL; // no re-acceleration right after a slow-down (anti-pulsing)
const float ARRIVAL_DECEL_PWM_PER_CM = 6.0f; // base <= 55 + 6*(cm left), replaces the 55 PWM step
const int DOORWAY_ONE_WALL_PWM = 85; // V59b: was 75. One side open, other wall visible, heading good (was 50)
const float SPEED_MIN_FRONT_CM = 15.0f;
const float SPEED_MAX_CENTER_ERROR_CM = 0.5f;
const float SPEED_MAX_YAW_ERROR_DEG = 3.0f;
const int SIDE_RECOVER_PWM = NAV_SLOW_PWM;
const int TURN_PWM = 72, TURN_SLOW_PWM = 45; // V59b: were 63/40
const float TURN_SLOW_ZONE_DEG = 25.0f; // V59b: 90 deg turns slow down inside this error (was 35)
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
// Recovery settings; no blind motion on a confirmed obstruction.
const uint8_t MOTION_RETRY_LIMIT = 3;
const unsigned long RECOVERY_SETTLE_MS = 120UL;
const float FAULT_REVERSE_CM = 1.0f;
const float FAULT_REVERSE_MAX_CM = 1.6f; // includes provisional coast reserve
const int FAULT_REVERSE_PWM = 50;
const uint8_t FAULT_REVERSE_LIMIT = 2; // per cell, not reset by forward progress
const unsigned long FAULT_REVERSE_TIMEOUT_MS = 350UL;
const float FAULT_REVERSE_YAW_DEG = 4.0f;
const float FAULT_REVERSE_SLOW_CM = 4.0f;

// =============== PINS (OUR TESTED WIRING) ===============
const uint8_t LEFT_RPWM=2, LEFT_LPWM=3, RIGHT_RPWM=4, RIGHT_LPWM=5;
const uint8_t LEFT_REN=22, LEFT_LEN=23, RIGHT_REN=24, RIGHT_LEN=25;
const bool LEFT_REVERSED=false, RIGHT_REVERSED=true;
const uint8_t FRONT_TRIG=30, FRONT_ECHO=31;
const uint8_t LEFT_TRIG=32, LEFT_ECHO=33, RIGHT_TRIG=34, RIGHT_ECHO=35;
const uint8_t LEFT_ENC_A=18, LEFT_ENC_B=10;
const uint8_t RIGHT_ENC_A=19, RIGHT_ENC_B=11;
const uint8_t IR_PINS[8]={A0,A1,A2,A3,A4,A5,A6,A7};
// V57f (2026-12-08): per-sensor midpoints of measured white START tile (max 567-677)
// and black floor (min 942-976). Shared by marker detection and the line follower.
// V59h (2026-12-09): midpoints of today's readings, white marker / black floor:
// A0 417/863 A1 445/855 A2 496/856 A3 526/858 A4 490/754 A5 898/1003 A6 477/814 A7 466/871.
// (V57f values 797..826 sat just under the black level, so wall glare read as white.)
// A5 is weak (white 898): it is not used as marker evidence (markerSignature).
// V59p (2026-12-09): powered readings: marker white 42-68 while driving (morning worst 417-526),
// black floor 984-1005, wall-glare black down to ~690. 600 sits between the worst white and the glare.
// A5 (weak, saturates 1023 on black, white 705-898) keeps 950.
// V59y (2026-12-09): IR array lifted (it touched the floor when braking). Stationary readings on the
// Section A exit white A0..A7 = 629/625/651/667/655/635/663/707 (max), black floor = 1023 on all.
// Midpoints. Shared with the 4x4 exit-marker stage, the line follower and the 9x9 floor test.
const int IR_THRESHOLDS[8]={826,824,836,845,839,829,843,865};
// V59za (user): the 4x4 end point is ONLY white 3.5 / black 11.5 / white 3.5 cm. Grey floor patches
// and wall glare read 785-884 (v59z_run2: false exit commit in a normal cell, 4.7 cm from the wall).
// For the end point a sensor counts as WHITE only below IR_WHITE_MAX (midpoint of real white max
// 629..707 and the grey/glare min 785..884); between IR_WHITE_MAX and IR_THRESHOLDS = grey = not white.
const int IR_WHITE_MAX[8]={707,714,738,744,730,730,760,795};
inline bool irRealWhite(uint8_t i){return analogRead(IR_PINS[i])<IR_WHITE_MAX[i];}
// V59t (2026-12-09): Section B start marker, stationary readings white / black box:
// A0 350/1014 A1 376/1007 A2 404/1006 A3 389/1006 A4 348/1003 A5 265/997 A6 325/1002 A7 406/1009.
// Midpoints; used for the 9x9 entry and inside the 9x9 (A5 950 sat only ~50 below black there).
// V59u: hand-push readings: B white up to ~673 (height/angle), black down to ~922 -> 800 (A5 kept 632).
const int IR_THRESHOLDS_B[8]={800,800,800,800,800,632,800,800};
const uint8_t FINAL_WHITE_SAMPLES=4; // initial sample + three confirmations
const unsigned long FINAL_WHITE_SAMPLE_MS=15UL;

void setMotor(int rpwm,int lpwm,int pwm,bool reverse) {
  pwm=constrain(pwm,-255,255);
  if(reverse) pwm=-pwm;
  if(pwm>0) {analogWrite(lpwm,0); analogWrite(rpwm,pwm);}
  else if(pwm<0) {analogWrite(rpwm,0); analogWrite(lpwm,-pwm);}
  else {analogWrite(rpwm,0); analogWrite(lpwm,0);}
}
// Tracks whether a cell-move attempt issued any nonzero motor command.
bool cellMovePowerIssued=false;
void drive(int l,int r) {
  if(l!=0 || r!=0)cellMovePowerIssued=true;
  setMotor(LEFT_RPWM,LEFT_LPWM,l,LEFT_REVERSED);
  setMotor(RIGHT_RPWM,RIGHT_LPWM,r,RIGHT_REVERSED);
}
void haltMotors() {drive(0,0);}

// Startup only: keep the early wheel from travelling far while the lagging
// wheel starts. Counts are never reset; normal safety checks stay active.
// No boost once both wheels have reported travel. A stalled wheel still faults.
struct StartSync { bool complete; };
struct MotorPair { int l,r; };
MotorPair translationPWM(StartSync &sync,int sign,int base,float trim,float dl,float dr,int maxPwm=75){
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
  int l=constrain(base+sign*t,MIN_MOVING_PWM,maxPwm);
  int r=constrain(base-sign*t,MIN_MOVING_PWM,maxPwm);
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
float gyroBias=0.0f, yawDeg=0.0f, gyroRateDps=0.0f;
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
  yawDeg=0;gyroRateDps=0;lastGyroUs=micros();gyroGood=true;return true;
}
void updateGyro() {
  if(!gyroGood)return;
  int16_t z;
  if(!gyroRead(z)) {gyroGood=false;return;}
  uint32_t t=micros();float dt=float(uint32_t(t-lastGyroUs))*1e-6f;
  lastGyroUs=t;
  const float rate=YAW_SIGN*(z-gyroBias)/GYRO_LSB;
  if(dt>0.0f && dt<0.10f){
    yawDeg+=rate*dt;
    gyroRateDps+=(rate-gyroRateDps)*(dt/(0.055f+dt));
  }else if(dt>=0.10f)gyroRateDps=rate;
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
  for(int k=0;k<3;k++) {float d=singlePing(trig,echo);if(d>1.0f&&d<250.0f)a[n++]=d;delay(US_PING_GAP_MS);updateGyro();}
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
bool fastAttemptScan();
bool lastScanAllMissing=false;
float lastScanMinEcho=-1.0f;
uint8_t lastScanClearCount=0;
bool lastScanNearEcho=false;
// Clearance remaining at current pose, for the NEXT straight cell move only.
// Reset on cell scan or any compensation translation; no reuse across turns.
float nextFrontClearCm=0.0f;
// Current stationary scan only: minimum of >=2 clear returns, no wall return.
// Indexed by absolute grid direction. Consumed on a turn; never across cells.
float liveOpeningRange[4]={};
// Provisional conservative allowance for the changed sensor origin, yaw,
// and pose after reverse/pivot. Static supervised maze only. Not a front ray.
const float TURN_SIDE_RANGE_ALLOWANCE_CM=12.0f;
float sideOpeningCredit(float range,bool authorized){
  if(!authorized || range<=0 || range>=250.0f)return 0;
  return max(0.0f,range-TURN_SIDE_RANGE_ALLOWANCE_CM-FRONT_SAFE_GAP_CM-1.0f);
}
float stationaryOpeningRange(){
  return lastScanClearCount>=2 && !lastScanNearEcho && lastScanMinEcho>0 ? lastScanMinEcho:0.0f;
}
float scanPassage(uint8_t trig,uint8_t echo,float threshold,char name){
  float samples[5];
  lastScanAllMissing=true;lastScanMinEcho=-1;lastScanClearCount=0;lastScanNearEcho=false;
  Serial.print(name);Serial.print(F(" raw cm:"));
  uint8_t sampleCount=0;
  for(uint8_t k=0;k<5;k++){
    samples[k]=singlePing(trig,echo);
    ++sampleCount;
    if(samples[k]>0){
      lastScanAllMissing=false;
      if(lastScanMinEcho<0 || samples[k]<lastScanMinEcho)lastScanMinEcho=samples[k];
      if(samples[k]<threshold)lastScanNearEcho=true;
      else if(samples[k]<250.0f)++lastScanClearCount;
    }
    Serial.print(' ');Serial.print(samples[k]);
    delay(US_PING_GAP_MS);updateGyro();
    // Three unambiguous valid echoes are enough for ordinary mapping.
    // Preserve the original 5-sample classifier for borderline/no-echo/conflicting readings.
    if(k==2 && fastAttemptScan()){
      float lo=min(samples[0],min(samples[1],samples[2]));
      float hi=max(samples[0],max(samples[1],samples[2]));
      if(lo>1.0f && hi<250.0f &&
         ((hi<threshold-2.0f && hi-lo<=1.5f) || lo>threshold+3.0f))break;
    }
  }
  float d=classifySamples(samples,sampleCount,threshold);
  Serial.print(F(" | threshold="));Serial.print(threshold);
  Serial.print(F(" | result="));Serial.print(d);
  Serial.print(F(" | "));
  Serial.println(d<=0?F("UNKNOWN"):d<threshold?F("WALL"):F("OPEN"));
  return d;
}

// =============== FIXED GRID MAP (NO DYNAMIC MEMORY) ===============
// V58: array size for the largest frame (B: 9x17 = 153). Cells outside the
// active ROWS x COLS frame are never in bounds, so loops over N_CELLS skip them.
const uint16_t N_CELLS=153;
static_assert(N_CELLS<255,"cell ids must fit uint8_t");
const int8_t DR[4]={-1,0,1,0}, DC[4]={0,1,0,-1};
const char DIR_LABEL[5]="NESW";
uint8_t rowPos=START_ROW,colPos=START_COL,heading=START_HEADING;
// V59f: the last stationary front scan (cell scan or post-turn scan) with its sample
// statistics. While the robot has not moved since (same encoder counts and heading,
// <= 1.5 s), it is reused instead of pinging again: the post-turn front check when
// going straight, and the wall-anchor reference at the start of a move.
struct FrontSnap {
  float cm,minEcho; uint8_t clearCount; bool nearEcho,allMissing,valid;
  uint8_t head; uint32_t l,r; unsigned long ms;
};
FrontSnap frontSnap={-1,-1,0,false,false,false,0,0,0,0};
void saveFrontSnap(float cm){
  frontSnap.cm=cm;frontSnap.minEcho=lastScanMinEcho;frontSnap.clearCount=lastScanClearCount;
  frontSnap.nearEcho=lastScanNearEcho;frontSnap.allMissing=lastScanAllMissing;
  frontSnap.head=heading;frontSnap.ms=millis();takeTicks(frontSnap.l,frontSnap.r);frontSnap.valid=true;
}
bool frontSnapFresh(){
  uint32_t l,r;takeTicks(l,r);
  return frontSnap.valid && frontSnap.head==heading && l==frontSnap.l && r==frontSnap.r &&
         millis()-frontSnap.ms<=1500UL;
}
// Put the snapshot's statistics back, as if scanPassage() had just measured the front.
void restoreFrontSnapStats(){
  lastScanMinEcho=frontSnap.minEcho;lastScanClearCount=frontSnap.clearCount;
  lastScanNearEcho=frontSnap.nearEcho;lastScanAllMissing=frontSnap.allMissing;
}
// V59f: the stationary start-up wall check (5 pings per sensor) is reused as the first
// cell scan when the robot has not moved since, instead of scanning everything again.
struct StartupScan {
  bool valid; float f,l,r,rangeF,rangeL,rangeR; bool fSilent,lSilent,rSilent; uint32_t tl,tr;
};
StartupScan startupScan={false,-1,-1,-1,0,0,0,false,false,false,0,0};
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
// The cell+heading BFS fallback is 4x4-only (B would need 612 states > uint8_t).
const uint16_t NAV_STATES=49*4;
uint8_t navQueue[NAV_STATES], navSeen[NAV_STATES], navFirst[NAV_STATES];
static_assert(NAV_STATES<255,"navigation state indices must fit uint8_t");
uint8_t queueArr[N_CELLS],seen[N_CELLS];
int8_t parentCell[N_CELLS],fromDirection[N_CELLS];
uint8_t route[N_CELLS];
char optimizedMoves[N_CELLS+1];
uint8_t optimizedLength=0;
uint8_t visitedCount=0;
uint16_t completedMoves=0;
const uint16_t MAX_CELL_MOVES=400; // V58: was 256; 9x9 exploration needs more
int minRow=START_ROW,maxRow=START_ROW,minCol=START_COL,maxCol=START_COL;
bool inferredStartRear=false;
// Signed displacement of chassis centre along current heading from logical cell centre.
float cellOffsetCm=0.0f;
uint8_t liveOpenMask=0, liveUnknownMask=0;
bool started=false, done=false, failed=false;
bool motionHold=false; // unresolved physical pose; requires reposition/restart
bool destinationReached=false;
bool traceEnabled=true;
MazeMemory4::Store memory4;
MazeMemory4::Map learned4{};
MazeMemory4::Route plannedRoute{};
uint8_t runAttempt=0,routeIndex=0;
// V58 Section B state. The B finish is a CELL (full white tile), not an exit edge.
bool mazeB=false;          // true after the line bridge hands off into the 9x9
int goalRow=-1,goalCol=-1; // B finish cell, once IR-confirmed
bool bGoalRoute=false;     // B shortest path proven: drive to the finish on confirmed edges
uint8_t bShortest=0;       // proven B route length (cells)
bool exploring(){return runAttempt==1 || mazeB;}
// V59zb (9x9 only, user 2026-12-09): B cells are not exactly 25 x 25 cm, so the robot is centred in
// every cell while exploring. Side sensors are 14 cm apart: corridor width = L + R + 14.
const float B_ONE_WALL_BAND_CM=0.5f;     // one wall: gap kept within 5.0 +- 0.5 (4.5-5.5 cm)
const float B_TWO_WALL_CENTRE_CM=1.0f;   // two walls: re-centre when |L-R|/2 >= 1 cm
const float B_HEADING_FIX_DEG=3.0f;      // stationary heading fix to the grid above this error
const uint8_t B_ALIGN_PER_CELL=2;        // heading fix + lateral re-centre, at most once each per cell
uint16_t bAlignMoves=0xFFFF;uint8_t bAlignCount=0;
bool fastAttemptScan(){return started && exploring();}
uint8_t preMoveRetries=0;
uint8_t rollingCells=1; // only replay, at most 3, never includes exit cell
bool routeActive=false,exitFacing=false,exitVerified=false;
int exitRow=-1,exitCol=-1;
uint8_t exitDir=0;
uint8_t observedOpen[N_CELLS]={};
uint32_t runStartMs=0;
// Logical centre is chassis centre; marker offset follows the measured axle and IR positions.
// Photo: square marker lies INSIDE exit cell, not on external boundary.
const float MARKER_FORWARD_CM=AXLE_OFFSET_CM+IR_TO_AXLE_CM;
const float MARKER_EDGE_WINDOW_CM=5.0f; // legacy bounded probe limit
const float MARKER_CELL_HALF_WINDOW_CM=11.0f; // provisional, inside 12.5 cm tile half-width
bool markerSeen[N_CELLS]={}; // evidence during exploration
bool frontScanAllMissing=false; // current stationary front scan only
float lastStationaryFront=-1;
// Last-cell exception: a connected, static 4x4 with exactly one missing cell
// and exactly one not-closed entrance. Not a general no-echo-is-open rule.
bool finalCellProbe=false,finalCellNoEcho=false;
bool startupRecoveryPending=false;
uint8_t finalProbeTried[N_CELLS]={};
uint8_t markerVisitCell=255; // fresh evidence for current visit only
uint8_t movingMarkerCell=255; // evidence during current encoder-tracked move

bool markerForward=false,markerStationary=false;
bool exitInterruptedMove=false,exitProbe=false;
// Boundary candidate is a physical opening, NOT a BFS edge. Only the probe
// operation may temporarily face it. Never record a goal without white IR.
bool boundaryProbe=false;
int8_t probeDirection=-1;
uint8_t boundaryProbed[N_CELLS]={};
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
int markedExitDirection(uint8_t id,int r,int c);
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
  // A false start marker must never constrain the maze boundary or reach EEPROM.
  if(r==START_ROW && c==START_COL)return false;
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
    if(!irRealWhite(i))++count; // V59za: grey is not white
  }
  return count;
}
// Outer white ring (actual photo) OR optional white centre with dark flanks. Do not require a full
// white-black-white temporal sequence: array width/marker dimensions not measured.
// Bit i = sensor A<i> reads black. Returns 0 for normal floor, otherwise a marker pattern:
//   1 = all white       (white band of the marker square)
//   2 = white centre, dark flanks
//   3 = dark centre, white outer sensors (3 cm black centre of the spec 9 cm
//       approach-marker square; also the bridge line itself)
// The robot sweeps white band -> black centre -> white band while crossing the
// spec marker, so accepting pattern 3 makes the detection window continuous.
uint8_t markerSignature(uint8_t blackMask){
  if(blackMask==0)return 1;
  // V59h: A5 is not used as evidence (weak sensor, reads high on white).
  if((blackMask&0x18)==0 && (blackMask&0x07) && (blackMask&0xC0))return 2;
  // V59h: pattern 3 needs 4 outer sensors white (A0,A1,A6,A7) and a black centre (A3 or A4).
  // It was A0+A7 white and any of A2..A5 black, which wall glare near a front wall matched.
  if((blackMask&0xC3)==0 && (blackMask&0x18))return 3;
  return 0;
}
uint8_t readMarkerSignature(){
  uint8_t mask=0;
  // V59t: B thresholds in the 9x9. V59za: in the 4x4 only real white counts as white (grey = black).
  const int *th=mazeB?IR_THRESHOLDS_B:IR_WHITE_MAX;
  for(uint8_t i=0;i<8;i++)if(analogRead(IR_PINS[i])>=th[i])mask|=uint8_t(1u<<i);
  return markerSignature(mask);
}
// Qualification state belongs only to attempt 1, not to the BFS graph.
// A continuous all-white reading is not evidence of a marker transition.
bool markerArmed=false,startMarkerReported=false;
// V58f: continuous all-white run for the 9x9 finish
const float B_FINISH_WHITE_CM=10.0f;
bool bWhiteActive=false;uint32_t bWhiteL0=0;float bWhiteFrom=0;
uint8_t normalFloorSamples=0;
unsigned long lastNormalFloorSample=0;
void printIRRaw(){
  Serial.print(F("IR RAW: "));
  for(uint8_t i=0;i<8;i++){
    int v=analogRead(IR_PINS[i]);
    Serial.print(v);Serial.print(v>=IR_THRESHOLDS[i]?F("(B) "):v<IR_WHITE_MAX[i]?F("(W) "):F("(G) "));
  }
  Serial.println();
}
void observeNormalFloor(uint8_t signature){
  if(markerArmed)return;
  if(signature!=0){normalFloorSamples=0;return;}
  unsigned long now=millis();
  if(normalFloorSamples==0 || now-lastNormalFloorSample>=FINAL_WHITE_SAMPLE_MS){
    lastNormalFloorSample=now;
    if(++normalFloorSamples>=FINAL_WHITE_SAMPLES){
      markerArmed=true;
      Serial.println(F("IR ARMED: normal floor observed"));
    }
  }
}
int markerCellStep(float sensor){
  int step=int(floorf((sensor+CELL_CM*0.5f)/CELL_CM));
  if(step<0 || step>1 || fabs(sensor-step*CELL_CM)>MARKER_CELL_HALF_WINDOW_CM)return -1;
  return step;
}
// Associate the IR footprint with the cell under the array, not with the axle
// or the next outer edge. Marker evidence alone cannot change map boundaries.
void beginExitMarkerCommit(int r,int c,float irPos); // V59g, defined with the line bridge
bool stopAtFinalWhite(){
  if(destinationReached||failed){haltMotors();return true;}
  if(!markerForward&&!markerStationary)return false;
  if(rollingCells>1){
    // Intermediate replay cells cannot be the saved goal. Unexpected full
    // white is checked rather than incorrectly assigned to the first cell.
    if(irBlackCount()==0){haltMotors();bool white=true;
      for(uint8_t k=1;k<FINAL_WHITE_SAMPLES;k++){delay(FINAL_WHITE_SAMPLE_MS);updateGyro();if(serialAbort()||!gyroGood)return true;if(irBlackCount()!=0)white=false;}
      if(white){die(F("Unexpected white marker during rolling replay"));return true;}
    }
    return false;
  }
  // Sample normal floor even during the short gap between cell-association
  // windows; a marker is still recorded ONLY inside the original window.
  uint8_t sig=readMarkerSignature();
  if(exploring())observeNormalFloor(sig);
  // V58: in B only the full-white finish tile counts (start tile has the approach marker).
  if(mazeB && sig!=1)sig=0;
  float displacement=cellOffsetCm;
  if(markerForward){uint32_t l,r;takeTicks(l,r);displacement=markerOffset+((l-markerL0)/LEFT_TICKS_PER_CM+(r-markerR0)/RIGHT_TICKS_PER_CM)*0.5f;}
  if(mazeB){
    // V58f: the 9x9 finish is a full 25 cm white tile; marker borders are < 4 cm wide.
    // Count it only after continuous all-white over B_FINISH_WHITE_CM of one move.
    if(!markerForward || sig!=1){bWhiteActive=false;return false;}
    if(!bWhiteActive || markerL0!=bWhiteL0){bWhiteActive=true;bWhiteL0=markerL0;bWhiteFrom=displacement;}
    if(displacement-bWhiteFrom<B_FINISH_WHITE_CM)return false;
  }
  int step=markerCellStep(displacement+MARKER_FORWARD_CM);
  if(step<0 || ((exitProbe||boundaryProbe||markerStationary)&&step!=0))return false;
  int r=int(rowPos)+step*DR[heading],c=int(colPos)+step*DC[heading];
  if(!possibleCell(r,c))return false;
  uint8_t id=idAt(r,c);
  if(exitRow>=0 && (r!=exitRow||c!=exitCol))return false;
  if(markerForward && movingMarkerCell==id && !exitProbe && !boundaryProbe)return false;
  if(markerStationary && markerVisitCell==id && !exitFacing)return false;
  if(mazeB && goalRow>=0)return false; // B finish already recorded
  if(exploring()){
    // Ignore the start cell on every visit. Do not mask the first destination
    // cell when the IR array has already entered it during the first move.
    if(r==START_ROW && c==START_COL){
      if(sig && !startMarkerReported){
        startMarkerReported=true;
        Serial.println(F("START IR MARKER IGNORED: start and exit must differ"));
        printIRRaw();
      }
      return false;
    }
    if(!markerArmed)return false;
  }
  if(!sig)return false;
  haltMotors();
  for(uint8_t i=1;i<FINAL_WHITE_SAMPLES;i++){
    delay(FINAL_WHITE_SAMPLE_MS);updateGyro();
    if(serialAbort()||!gyroGood){die(F("Marker confirmation interrupted"));return true;}
    // Any marker pattern confirms: coasting may carry the array from a white
    // band onto the black centre between samples. B needs all-white every sample.
    const uint8_t again=readMarkerSignature();
    // V59s (4x4): the first sample on the white band, then coasting onto the marker's black box
    // reads plain black (signature 0). Centre A3+A4 black after an all-white sample = the box.
    const bool boxAfterWhite=!mazeB && sig==1 && again==0 &&
      analogRead(IR_PINS[3])>=IR_THRESHOLDS[3] && analogRead(IR_PINS[4])>=IR_THRESHOLDS[4];
    if((again==0 && !boxAfterWhite) || (mazeB && again!=1)){
      Serial.print(F("MARKER CONFIRM REJECTED sample "));Serial.print(i);Serial.print(F(" first pattern="));Serial.println(sig);
      printIRRaw();return false;
    }
  }
  // Re-evaluate after coasting. Do not attach a sample to the wrong tile.
  if(markerForward){uint32_t l,q;takeTicks(l,q);displacement=markerOffset+((l-markerL0)/LEFT_TICKS_PER_CM+(q-markerR0)/RIGHT_TICKS_PER_CM)*0.5f;
    if(markerCellStep(displacement+MARKER_FORWARD_CM)!=step)return false;}
  // V59g: 4x4 exit = marker tile + ramp. The front echo is meaningless there (open end,
  // ramp echoes), so once a marker is confirmed while entering a cell: commit, ignore the
  // front no-echo rules, drive on slowly, confirm white-black-white, then follow the line.
  // V59h: only after the FINAL_WHITE_SAMPLES confirmation above (was: first sample).
  if(!mazeB && markerForward && step==1 && rollingCells==1 && !exitProbe && !boundaryProbe &&
     (exitRow<0 || heading==exitDir)){
    // IR position relative to the marker cell centre (+ = toward the exit edge).
    beginExitMarkerCommit(r,c,displacement+MARKER_FORWARD_CM-CELL_CM);return true;
  }
  markerSeen[id]=true;
  if(markerForward)movingMarkerCell=id;
  if(step==0)markerVisitCell=id;
  Serial.print(F("IR MARKER IN CELL ("));Serial.print(r-START_ROW);Serial.print(',');Serial.print(c-START_COL);
  Serial.print(F(") pattern="));
  Serial.println(sig==1?F("white border"):sig==2?F("white centre / dark flanks"):F("dark centre / white flanks"));
  if(mazeB){
    // Record the finish and keep driving; exploration continues until the
    // shortest start->finish path is proven.
    goalRow=r;goalCol=c;
    Serial.print(F("9x9 FINISH FOUND (relative): "));Serial.print(r-START_ROW);Serial.print(',');Serial.println(c-START_COL);
    return false;
  }
  if(exitProbe){exitVerified=true;return true;}
  if(boundaryProbe){
    if(!(observedOpen[id]&dirBit(heading))||!rememberExit(r,c,heading,true))return false;
    exitInterruptedMove=true;return true;
  }
  // An early sample on the CURRENT cell can also occur just as the robot
  // starts moving outward. Interrupt only a uniquely supported exit edge.
  if(markerForward && step==0 && runAttempt==1 && !routeActive && exitRow<0 &&
     displacement<=EXIT_PROBE_MAX_OFFSET_CM && markedExitDirection(id,r,c)==heading &&
     rememberExit(r,c,heading,true)){
    exitInterruptedMove=true;return true;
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
void holdMotion(const __FlashStringHelper *msg){
  haltMotors();
  if(failed||done||destinationReached)return;
  motionHold=true;
  Serial.print(F("MOTION HOLD: "));Serial.println(msg);
  Serial.println(F("Pose or hardware not verified; reposition at start and restart if necessary"));
}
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
  if(probeDirection==d && r==rowPos && c==colPos &&
     (observedOpen[idAt(r,c)]&dirBit(d)))return true;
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
  preMoveRetries=0;motionHold=false;
  markerArmed=false;startMarkerReported=false;normalFloorSamples=0;lastNormalFloorSample=0;
  nextFrontClearCm=0;memset(liveOpeningRange,0,sizeof(liveOpeningRange));
  memset(travelled,0,sizeof(travelled));memset(rejectedTurns,0,sizeof(rejectedTurns));
  memset(scanAttempts,0,sizeof(scanAttempts));
  memset(grid,0,sizeof(grid));rowPos=START_ROW;colPos=START_COL;heading=START_HEADING;
  visitedCount=0;completedMoves=0;done=false;failed=false;started=false;destinationReached=false;cellOffsetCm=0;liveOpenMask=liveUnknownMask=0;
  minRow=maxRow=START_ROW;minCol=maxCol=START_COL;
  inferredStartRear=false;optimizedLength=0;optimizedMoves[0]=0;
  exitRow=exitCol=-1;exitDir=0;exitFacing=exitVerified=routeActive=false;
  markerForward=markerStationary=exitInterruptedMove=exitProbe=boundaryProbe=false;routeIndex=0;
  rollingCells=1;probeDirection=-1;memset(boundaryProbed,0,sizeof(boundaryProbed));
  memset(observedOpen,0,sizeof(observedOpen));
  memset(markerSeen,0,sizeof(markerSeen));markerVisitCell=movingMarkerCell=255;frontScanAllMissing=false;
  goalRow=goalCol=-1;bGoalRoute=false;bShortest=0;
  lastStationaryFront=-1;finalCellProbe=finalCellNoEcho=false;memset(finalProbeTried,0,sizeof(finalProbeTried));
  // No physical boundaries are presumed at power-on.
  // Virtual limits and inferred 4-cell extents are enforced by possibleCell().
}

// +yaw means RIGHT / clockwise based on gyro calibration sign.
bool lastTurnGuardStop=false; // V57: last turnBy() stopped only by the close-clearance guard
bool turnBy(float degrees, bool guardCorner=false, bool gridTarget=false, bool uturnControl=false) {
  lastTurnGuardStop=false;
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
  float lastWindowError=fabs(goal-yawDeg);
  const unsigned long turnWindow=TURN_TIMEOUT_MS*(fabs(degrees)>=180.0f?2UL:1UL);
  while(true){
    if(millis()-t0>=turnWindow){
      float currentError=fabs(goal-yawDeg);
      if(lastWindowError-currentError>=5.0f){
        lastWindowError=currentError;t0=millis();
        Serial.println(F("TURN RECOVERY: angle progressing, renew timer"));
      }else{haltMotors();Serial.println(F("TURN STOP: gyro angle timeout"));return false;}
    }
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
        haltMotors();settling=0;
        unsigned long pausedAt=millis();
        float confirmed=-1.0f;uint8_t good=0,checks=0;
        while(good<2 && checks<4){
          delay(RECOVERY_SETTLE_MS);updateGyro();
          if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
          confirmed=filteredPing(trig,echo);
          if(!gyroGood||serialAbort())return false;
          Serial.print(F("TURN AUTO RECHECK sensor/cm="));Serial.print(guardSensor);Serial.print('/');Serial.println(confirmed);
          if(confirmed>=limit && confirmed<250.0f){if(++good>=2)break;}else good=0;
          ++checks;
        }
        if(good<2){
          haltMotors();t0+=millis()-pausedAt;
          Serial.println(F("TURN STOP: persistent close clearance"));
          lastTurnGuardStop=true;
          return false;
        }
        t0+=millis()-pausedAt;
        Serial.println(F("TURN RECOVERED: resume original gyro target"));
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
      if(millis()-settling>TURN_SETTLE_MS){Serial.print(F("TURN OK final yaw="));Serial.println(yawDeg);return true;}
    }else{
      settling=0;int pwm=(fabs(error)>(uturnControl?22.0f:TURN_SLOW_ZONE_DEG))?TURN_PWM:TURN_SLOW_PWM;
      if(stopAtFinalWhite())return false;
      if(error>0)drive(pwm,-pwm);else drive(-pwm,pwm);
    }
    delay(3);
  }
  // All exits handled by the target and protection checks above.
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
  if(isExitEdge(r,c,d) || !possibleCell(r+DR[d],c+DC[d]))
    return (observedOpen[idAt(r,c)]&dirBit(d))!=0;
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
// Forward declaration; defaults remain on the original definition below.
bool shiftForTurn(float signedCm,bool uturnControl,bool verifiedRear,float initialFrontCredit);
bool rotateCornerWithRetry(float degrees,bool rearOpen);
// Signed actual pre-turn translation: positive = forward, negative = reverse.
float preTurnShiftCm(){
  float shift=-(AXLE_OFFSET_CM+cellOffsetCm);
  return fabs(shift)<=TURN_ALIGN_TOL_CM ? 0.0f : shift;
}
bool alignAxleForTurn(float shift,bool uturnControl,bool verifiedRear){
  if(fabs(shift)<0.01f){
    Serial.print(F("AXLE ALIGNED: skip pre-turn shift; residual cm="));
    Serial.println(AXLE_OFFSET_CM+cellOffsetCm,2);
    return gyroGood && !serialAbort();
  }
  Serial.print(F("AXLE ALIGN: signed correction cm="));Serial.println(shift,2);
  return shiftForTurn(shift,uturnControl,verifiedRear,0.0f);
}
bool directTurnClear(float degrees){
  float a=heading*90.0f,t=radiansLocal(a),u=radiansLocal(a+degrees);
  Pose p={cellX()+(AXLE_OFFSET_CM+cellOffsetCm)*sinf(t),cellY()-(AXLE_OFFSET_CM+cellOffsetCm)*cosf(t),a};
  const float shift=preTurnShiftCm();
  Pose q={p.x+shift*sinf(t),p.y-shift*cosf(t),a};
  Pose r={q.x,q.y,a+degrees};
  Pose z={q.x+AXLE_OFFSET_CM*sinf(u),q.y-AXLE_OFFSET_CM*cosf(u),a+degrees};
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
      if(a==1)continue; // Do not reverse beyond the verified entry path.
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
bool executePlannedTurn(uint8_t wanted){
  if(!planTurn(wanted))return false;
  if(planEntryCm < -0.01f &&
     (!wasTraversed(rowPos,colPos,opp(heading)) ||
      fabs(planEntryCm)>AXLE_OFFSET_CM+1.0f)){
    Serial.println(F("PLAN REJECT: reverse entry is not a short verified path"));
    return false;
  }
  Serial.print(F("TURN PLAN: reverse entry cm="));Serial.println(planEntryCm,2);
  if(fabs(planEntryCm)>=0.01f &&
     !shiftForTurn(planEntryCm,true,planEntryCm<0.0f,0.0f)){
    holdMotion(F("Planned turn entry translation failed"));return false;
  }
  for(uint16_t i=planLength;i>0;i--){
    const uint8_t action=uint8_t(work[i-1]);
    bool ok=false;
    if(action==0)ok=shiftForTurn(STEP_CM,true,false,0.0f);
    else if(action==2)ok=turnBy(45.0f,true,false);
    else if(action==3)ok=turnBy(-45.0f,true,false);
    if(!ok){
      holdMotion(F("Planned turn action failed; pose uncertain"));
      return false;
    }
  }
  float headingTarget=wanted*90.0f;
  headingTarget+=360.0f*roundf((yawDeg-headingTarget)/360.0f);
  const float headingError=headingTarget-yawDeg;
  if(fabs(headingError)>TURN_ANGLE_TOL_DEG && !turnBy(headingError,true,false)){
    holdMotion(F("Planned turn heading correction failed"));return false;
  }
  if(fabs(headingTarget-yawDeg)>TURN_ANGLE_TOL_DEG){
    holdMotion(F("Planned turn heading not verified"));return false;
  }
  cellOffsetCm=2.0f*STEP_CM-AXLE_OFFSET_CM;
  Serial.print(F("TURN PLAN COMPLETE: offset cm="));Serial.println(cellOffsetCm,2);
  return true;
}
// Translation safety for compensation. No advance into an obstacle.
// 4 cm is the operational front stop; 2.5 cm is only the centre reference.
// A missing side echo is not a wall. Permit authorized translation with
// one or both sides unavailable, provided any actual close return is safe.
// This is motion policy only; no observation is added to the maze map.
// V58b: if the bounded close recovery cannot plan during a forward CELL move, the
// rest of that cell is driven slowly (steering away) with a 2.0 cm side floor
// instead of stopping. Reset at the start and end of every cell move.
const float CLOSE_BYPASS_MIN_CM = 2.0f;
bool cellMoveActive=false, closeBypass=false;
bool closeRecoveryUsed=false; // V59c: a close-wall recovery ran during the current cell move
bool needRecentre=false;      // V59c: centre recovery requested for the cell just reached
float sideHardFloorCm(){return closeBypass?CLOSE_BYPASS_MIN_CM:SIDE_SAFE_GAP_CM;}
bool openingSideClear(float l,float r){
  const float floorCm=sideHardFloorCm();
  return (l<=0 || (l>=floorCm && l<250.0f)) &&
         (r<=0 || (r>=floorCm && r<250.0f));
}
// The topological inference does not establish physical obstacle clearance.
// Require at least one actual side echo, nominal yaw and normal close-gap guards.
bool finalCellEchoOK(float yawError,float l,float r){
  return finalCellProbe && finalCellNoEcho && gyroGood && fabs(yawError)<=6.0f &&
         openingSideClear(l,r) && (l>0 || r>0);
}
bool missingSideOpening(float l,float r){
  return (l<=0 || r<=0) && openingSideClear(l,r);
}
bool frontApproachOK(float front){
  return front>=FRONT_SAFE_GAP_CM && front<250.0f;
}
// V34: a 73 cm and a 36 cm echo both establish CLEAR for a 5 cm shift.
// Track the conservative lower-bound clearance at the encoder origin.
// This is not a fresh echo when a ping is missing; it grants only a small,
// slow completion of the already verified segment in a static maze.
const float COMP_NO_ECHO_MAX_CM=5.1f; // only the already measured short compensation
struct CompFrontEvidence { float clearUntil; uint8_t consecutive; };
void noteCompFront(CompFrontEvidence &e,float front,float progress,float goal){
  if(front<=0)return;
  if(front>=250.0f || front<FRONT_SAFE_GAP_CM+1.0f+max(0.0f,goal-progress)){
    e.consecutive=0;e.clearUntil=0;return;
  }
  float limit=progress+front-FRONT_SAFE_GAP_CM-1.0f;
  e.clearUntil=e.consecutive?min(e.clearUntil,limit):limit;
  if(e.consecutive<2)++e.consecutive;
}
bool compMissingAllowed(const CompFrontEvidence &e,float progress,float goal,
                        float yawError,float left,float right){
  return e.consecutive>=2 && goal-progress>=0 && goal-progress<=COMP_NO_ECHO_MAX_CM &&
         e.clearUntil>=goal && fabs(yawError)<=3.0f &&
         openingSideClear(left,right);
}
// Stationary passage-style confirmation. Two successive clear readings
// suffice even when ranges differ. Any actual close reading revokes prior credit.
// Two independent clear readings in the same stopped batch are sufficient,
// even with missing echoes between them. Any close reading vetoes the batch.
bool recheckCompFront(float &front,bool &allMissing){
  allMissing=front<=0;uint8_t clear=0;float nearest=250.0f;
  bool near=front>0 && front<FRONT_SAFE_GAP_CM+1.0f;
  float nearMin=near?front:250.0f;
  for(uint8_t i=0;i<6;i++){
    delay(US_PING_GAP_MS);updateGyro();if(!gyroGood||serialAbort())return false;
    float f=singlePing(FRONT_TRIG,FRONT_ECHO);updateGyro();
    if(!gyroGood||serialAbort())return false;
    Serial.print(F("COMP FRONT RECHECK cm="));Serial.println(f);
    if(f>0){
      allMissing=false;
      if(f<FRONT_SAFE_GAP_CM+1.0f){near=true;nearMin=min(nearMin,f);}
      else if(f<250.0f){nearest=min(nearest,f);++clear;}
    }
    front=f;
  }
  if(near){front=nearMin;return false;}
  if(clear>=2){front=nearest;return true;}
  return false;
}
float remainingFrontCredit(const CompFrontEvidence &e,float progress){
  return e.consecutive>=2?max(0.0f,e.clearUntil-progress):0.0f;
}
bool creditCoversCell(float credit,float target){return target>0 && credit>=target;}
// Side error uses forward-facing sensor coordinates. Reverse travel negates yaw bias.
// Positive yaw/trim steers right. A close left wall must yield positive bias.
struct SideCorrection { float errorCm, yawBias; bool slow; };
// Do not smooth raw readings used for collision checks, mapping, or recovery.
// Reset on openings, missing echoes and large jumps; never carry a wall across a doorway.
float updateSideEstimate(float previous,float raw){
  if(raw<=0 || raw>=SIDE_FOLLOW_CM)return raw;
  if(previous<=0 || previous>=SIDE_FOLLOW_CM || fabs(raw-previous)>=SIDE_FILTER_JUMP_CM)return raw;
  // Respond immediately to a close wall; smooth ordinary measurement noise.
  if(raw<SIDE_SOFT_GAP_CM && raw<previous)return raw;
  return previous+SIDE_FILTER_ALPHA*(raw-previous);
}
// Convert a side ray to the perpendicular clearance at the AXLE, expressed
// as an equivalent zero-yaw sensor gap. For rightward yaw the front-mounted
// left sensor reads farther from the left wall, and the right reads closer.
// This is a local parallel-wall model, not a new physical safety measurement.
float perpendicularSideGap(float d,bool left,float yawError){
  if(d<=0.0f || d>=SIDE_FOLLOW_CM)return d;
  float a=constrain(yawError,-15.0f,15.0f)*0.01745329252f;
  float inboard=left?CLOSE_LEFT_SENSOR_INBOARD_CM:CLOSE_RIGHT_SENSOR_INBOARD_CM;
  float along=left?CLOSE_LEFT_SENSOR_FORWARD_CM:CLOSE_RIGHT_SENSOR_FORWARD_CM;
  float lateral=WHEEL_OUTER_WIDTH_CM*0.5f-inboard;
  return (d+lateral)*cosf(a)+(left?-1.0f:1.0f)*along*sinf(a)-lateral;
}
SideCorrection sideCorrection(float left,float right,float yawError=0.0f){
  bool lw=left>0 && left<SIDE_FOLLOW_CM;
  bool rw=right>0 && right<SIDE_FOLLOW_CM;
  float l=perpendicularSideGap(left,true,yawError);
  float r=perpendicularSideGap(right,false,yawError);
  float error=0;
  // Common-mode gap error is corridor width, NOT lateral error. Do not chase
  // both walls when they are equally close. Asymmetric calibrated refs remain.
  if(lw && rw)error=((LEFT_CENTER_WALL_CM-l)+(r-RIGHT_CENTER_WALL_CM))*0.5f;
  else if(lw)error=LEFT_CENTER_WALL_CM-l;
  else if(rw)error=r-RIGHT_CENTER_WALL_CM;
  // V59zb (9x9 only, user): one wall -> keep that gap within 4.5-5.5 cm (no steering inside the band).
  // Two walls -> error = (R-L)/2 above, i.e. equal gaps = centred for any corridor width.
  const float deadband=(mazeB && lw!=rw)?B_ONE_WALL_BAND_CM:SIDE_CENTER_DEADBAND_CM;
  float effective=max(0.0f,fabs(error)-deadband);
  if(error<0)effective=-effective;
  bool near=(lw && left<SIDE_RECOVER_GAP_CM)||(rw && right<SIDE_RECOVER_GAP_CM);
  float bias=constrain(SIDE_YAW_KP*effective,-SIDE_MAX_YAW_DEG,SIDE_MAX_YAW_DEG);
  return {error,bias,near};
}

// Continuous correction uses the existing translation, not extra untracked moves.
// A fluctuating or slowly improving centre error is NOT a motion fault.
// Hard gaps and unavailable recovery readings remain guarded.
// Two soft-close walls use slow, symmetric centring, not a stop.
struct WallRecovery {
  bool active;
  bool leftSide;
  uint8_t rechecks;
};
enum WallIssue : uint8_t { WALL_OK, WALL_HARD, WALL_UNKNOWN, WALL_BOTH_CLOSE };
WallIssue wallIssue(const WallRecovery &w,float left,float right){
  const float floorCm=sideHardFloorCm();
  if((left>0 && left<floorCm) || (right>0 && right<floorCm))return WALL_HARD;
  const bool closeL=left>0 && left<SIDE_SOFT_GAP_CM;
  const bool closeR=right>0 && right<SIDE_SOFT_GAP_CM;
  // Both soft-close readings are valid; the existing hard floor still applies.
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
  // Two close walls: use the existing symmetric sideCorrection rather than
  // alternating unilateral recovery. Raw proximity still selects slow PWM.
  if(closeL && closeR){w.active=false;return true;}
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
bool recheckWallPair(float &l,float &r,bool allowOpening=false){
  uint8_t good=0;
  for(uint8_t i=0;i<WALL_RECHECK_PAIRS;i++){
    delay(US_PING_GAP_MS);updateGyro();if(serialAbort()||!gyroGood)return false;
    l=singlePing(LEFT_TRIG,LEFT_ECHO);updateGyro();
    delay(US_PING_GAP_MS);updateGyro();if(serialAbort()||!gyroGood)return false;
    r=singlePing(RIGHT_TRIG,RIGHT_ECHO);updateGyro();
    if(serialAbort()||!gyroGood)return false;
    Serial.print(F("WALL RECHECK L/R="));Serial.print(l);Serial.print('/');Serial.println(r);
    if((allowOpening && missingSideOpening(l,r)) ||
       (l>=SIDE_SAFE_GAP_CM && r>=SIDE_SAFE_GAP_CM && l<250.0f && r<250.0f)){
      if(++good>=2)return true;
    }else good=0;
  }
  return false;
}
// Only a safety-relevant reading can pause motion. A safe pair automatically
// resumes the SAME encoder move; no user command and no reset of the map.
// Wait without motor power; only fresh clearance permits resumption.
// Do not issue additional recovery pulses or reset encoder distance.
bool waitWallClear(float &l,float &r,bool allowOpening){
  haltMotors();
  Serial.println(F("WALL AUTO WAIT: recheck until clearance returns"));
  while(!failed && gyroGood && !destinationReached){
    if(serialAbort()||stopAtFinalWhite())return false;
    if(recheckWallPair(l,r,allowOpening) && (l>0 || r>0))return true;
    if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
    delay(RECOVERY_SETTLE_MS);updateGyro();
  }
  return false;
}
bool updateOpeningRecovery(WallRecovery &w,float l,float r){
  if(!missingSideOpening(l,r))return false;
  bool nearL=l>0 && l<SIDE_SOFT_GAP_CM,nearR=r>0 && r<SIDE_SOFT_GAP_CM;
  if(nearL || nearR){if(!w.active || w.leftSide!=nearL)beginWallRecovery(w,nearL);}
  else w.active=false;
  w.rechecks=0;
  return true;
}
bool serviceWallRecovery(WallRecovery &w,float &l,float &r,float progress,bool &paused,bool allowOpening=false,bool deferHard=false){
  (void)progress; // encoder progress is still supervised by the motion loops
  paused=false;
  if(allowOpening && updateOpeningRecovery(w,l,r))return true;
  WallIssue issue=wallIssue(w,l,r);
  if(issue==WALL_OK)return updateWallRecovery(w,l,r);
  haltMotors();paused=true;
  Serial.print(F("WALL SAFETY RECHECK reason="));Serial.println((int)issue);
  if(w.rechecks>=WALL_RECHECK_LIMIT){Serial.println(F("WALL RECOVERY STOP: safety retry budget exhausted"));return false;}
  ++w.rechecks;
  if(!recheckWallPair(l,r,allowOpening)){
    Serial.println(deferHard && wallIssue(w,l,r)==WALL_HARD ? F("COMP CLOSE GAP: try bounded forward correction") : F("WALL RECOVERY STOP: persistent unsafe or unknown gap"));return false;
  }
  if(!(allowOpening && updateOpeningRecovery(w,l,r)) && !updateWallRecovery(w,l,r))return false;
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
// A reverse opening is permitted only on a short segment authorized by the
// caller's known rear path or existing swept-footprint check. No new rear
// clearance is inferred from missing side echoes.
bool compensationAllowsOpening(int sign,float goal,bool verifiedRear){
  return sign>0 || (sign<0 && verifiedRear && goal<=AXLE_OFFSET_CM+1.0f);
}
float openingCompBias(int sign,float bias,float left,float right){
  if(left>0 && right<=0 && left<SIDE_SOFT_GAP_CM)
    return sign*constrain(sign*bias,0.0f,3.0f);
  if(right>0 && left<=0 && right<SIDE_SOFT_GAP_CM)
    return sign*constrain(sign*bias,-3.0f,0.0f);
  return 0.0f;
}
int capSignedPWM(int pwm,int cap){return constrain(pwm,-cap,cap);}
// Start slowing before the 4.5 cm hard floor. Distant echoes are not walls
// for centering. This branch is limited to forward compensation, not rotation.
const float COMP_CAUTION_GAP_CM=7.0f;
const float COMP_AWAY_BIAS_MAX_DEG=4.0f;
const int COMP_CAUTION_PWM=50, COMP_CAUTION_PWM_MAX=55;
int compNearSide(float l,float r){
  bool nearL=l>0 && l<COMP_CAUTION_GAP_CM;
  bool nearR=r>0 && r<COMP_CAUTION_GAP_CM;
  if(nearL==nearR)return 0;
  return nearL?1:-1;
}
float compAwayBias(int side,float l,float r,float yawError){
  if(!side)return 0;
  float gap=side>0?l:r;
  // Predict approach over the remaining short shift, using grid-relative yaw.
  float approaching=max(0.0f,-side*yawError);
  float predicted=gap-5.0f*sinf(approaching*0.01745329252f);
  float correction=constrain((SIDE_RELEASE_GAP_CM-predicted)*5.0f,0.0f,COMP_AWAY_BIAS_MAX_DEG);
  return side*correction;
}
// Automatic, bounded close-gap recovery. Keep the SAME encoder origin.
// The pulse/coast allowance is provisional; supervise floor testing.
bool recoverCloseForward(float &l,float &r,float targetYaw,float cm,uint32_t L0,uint32_t R0);
bool serviceCompWall(WallRecovery &w,float &l,float &r,float progress,bool &paused,
                     bool allowOpening,int sign,float targetYaw,float goal,uint32_t l0,uint32_t r0){
  if(serviceWallRecovery(w,l,r,progress,paused,allowOpening,sign>0))return true;
  if(failed||destinationReached||!gyroGood||stopAtFinalWhite())return false;
  if(sign>0 && wallIssue(w,l,r)==WALL_HARD){
    Serial.println(F("COMP CLOSE RECOVERY: clearance-checked pulses on same encoder target"));
    if(!recoverCloseForward(l,r,targetYaw,goal,l0,r0))return false;
  }else if(!waitWallClear(l,r,allowOpening))return false;
  w={};paused=true;
  return (allowOpening && updateOpeningRecovery(w,l,r)) || updateWallRecovery(w,l,r);
}

// V59: fast stationary side check for the short turn shifts. A clear reading is used
// directly; a missing echo is retried once; a close reading falls back to the
// 3-ping median, so safety decisions near a wall are unchanged.
float quickSidePing(uint8_t trig,uint8_t echo){
  float d=singlePing(trig,echo);delay(30);updateGyro();
  if(d<=0){d=singlePing(trig,echo);delay(30);updateGyro();}
  if(d>0 && d<=SIDE_SOFT_GAP_CM)return filteredPing(trig,echo);
  return (d>1.0f && d<250.0f)?d:-1.0f;
}
bool shiftForTurn(float signedCm, bool uturnControl=false, bool verifiedRear=false, float initialFrontCredit=0.0f) {
  nextFrontClearCm=0;
  if(fabs(signedCm)<0.01f)return true;
  if(!gyroGood || stopAtFinalWhite())return false;
  const int sign=(signedCm>0)?1:-1;
  const float goal=fabs(signedCm);
  const bool allowOpening=compensationAllowsOpening(sign,goal,verifiedRear);
  bool openingLogged=false;
  haltMotors();updateGyro();
  // V59: one ping per side (was a 3-ping median each); close readings still get the median.
  float left=quickSidePing(LEFT_TRIG,LEFT_ECHO);
  float right=quickSidePing(RIGHT_TRIG,RIGHT_ECHO);
  if(!gyroGood || serialAbort())return false;
  WallRecovery recovery={};
  bool initialRetry=false;
  const float targetYaw=uturnControl?yawDeg:90.0f*roundf(yawDeg/90.0f);
  const float startYaw=yawDeg;
  uint32_t l0,r0; takeTicks(l0,r0);
  if(!serviceCompWall(recovery,left,right,0,initialRetry,allowOpening,sign,targetYaw,goal,l0,r0))return false;
  float leftEstimate=left,rightEstimate=right;
  StartSync motorStart={false};
  bool cautionLogged=false;
  uint32_t prevL=l0,prevR=r0;
  unsigned long t0=millis(),lastL=t0,lastR=t0,lastPing=0,lastTrace=0;
  Serial.print(F("SHIFT BEGIN signed cm="));Serial.println(signedCm);
  float frontLog=-1;
  const bool sideSeeded=sign>0 && initialFrontCredit>=goal;
  // V59n: a short forward shift into a passage the robot has already driven through is safe
  // without a front echo (log: 9x9, turned back south into a long open corridor, no echo -> hold).
  const uint8_t shiftDir=uint8_t(((int)lroundf(targetYaw/90.0f)%4+4)%4);
  // V59q: also a passage already MEASURED open from this cell. Toward the open end of the 4x4
  // the front sees past the maze (people / objects outside): no echo or random far echoes.
  // Those values are ignored; the end cell is checked with the IR instead.
  const bool traversedAhead=sign>0 && goal<=CELL_CM*0.5f &&
    (wasTraversed(rowPos,colPos,shiftDir) || (observedOpen[idAt(rowPos,colPos)]&dirBit(shiftDir)));
  CompFrontEvidence compEvidence={sideSeeded?initialFrontCredit:0.0f,uint8_t(sideSeeded?2:0)};
  if(sideSeeded){Serial.print(F("COMP TURN: recent side-opening credit cm="));Serial.println(initialFrontCredit);}

  bool finishWithoutEcho=false;
  uint8_t frontWaitBatches=0;
  uint8_t sensorSlot=0,stallRetries=0;
  float timeoutProgress=0;
  while(true) {
    if(serialAbort() || stopAtFinalWhite())return false;
    updateGyro(); if(!gyroGood){haltMotors();return false;}
    uint32_t l,r; takeTicks(l,r);
    float dl=(l-l0)/LEFT_TICKS_PER_CM,dr=(r-r0)/RIGHT_TICKS_PER_CM;
    float progress=(dl+dr)*0.5f;
    if(progress>=goal){haltMotors();if(sign>0)nextFrontClearCm=remainingFrontCredit(compEvidence,progress);Serial.print(F("SHIFT OK cm="));Serial.println(sign*progress);return true;}
    if(l!=prevL){lastL=millis();prevL=l;}
    if(r!=prevR){lastR=millis();prevR=r;}
    const float shiftYawError=fabs(targetYaw-yawDeg);
    const float shiftResidual=fabs(encoderResidual(dl,dr,sign,yawDeg-startYaw));
    if(shiftResidual>3.0f || shiftYawError>15.0f){haltMotors();Serial.println(F("COMP SHIFT FAULT: pose outside recoverable range"));return false;}
    const bool shiftCorrect=shiftResidual>1.5f || shiftYawError>=7.0f;
    if(millis()-lastL>STALL_TIMEOUT_MS || millis()-lastR>STALL_TIMEOUT_MS){
      haltMotors();
      if(stallRetries>=MOTION_RETRY_LIMIT){Serial.println(F("COMP SHIFT FAULT: persistent encoder stall"));return false;}
      ++stallRetries;unsigned long pausedAt=millis();delay(RECOVERY_SETTLE_MS);updateGyro();
      if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
      left=filteredPing(LEFT_TRIG,LEFT_ECHO);right=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
      if(!gyroGood||serialAbort()||!openingSideClear(left,right)||(left<=0&&right<=0))return false;
      if(sign>0){float f=filteredPing(FRONT_TRIG,FRONT_ECHO);if(!gyroGood||serialAbort()||!frontApproachOK(f))return false;}
      else if(!verifiedRear)return false;
      motorStart.complete=false;lastL=lastR=millis();t0+=millis()-pausedAt;lastPing=0;sensorSlot=0;
      Serial.println(F("COMP SHIFT AUTO RETRY: same encoder target"));continue;
    }
    if(millis()-t0>=MOVE_TIMEOUT_MS){
      if(progress-timeoutProgress<0.5f){haltMotors();Serial.println(F("COMP SHIFT STOP: no useful progress"));return false;}
      timeoutProgress=progress;t0=millis();Serial.println(F("COMP SHIFT: progress confirmed, renew timer"));
    }
    // Time-multiplex ultrasonic triggers during compensation; front gets
    // every second slot on forward movement. Side checks remain active in reverse.
    if(lastPing==0 || millis()-lastPing>=US_SLOT_MS){
      bool readFront=sign>0 && (sensorSlot%2==0);
      if(readFront){
        float front=singlePing(FRONT_TRIG,FRONT_ECHO);frontLog=front;
        if(frontApproachOK(front)){
          finishWithoutEcho=false;noteCompFront(compEvidence,front,progress,goal);
          if(front<FRONT_SAFE_GAP_CM+1.0f+max(0.0f,goal-progress))finalCellNoEcho=false;
        }else if(front<=0 && traversedAhead && fabs(targetYaw-yawDeg)<=8.0f && openingSideClear(left,right)){
          // V59n: driven-through passage ahead; no echo is expected (long open corridor).
        }else if(front<=0 && finishWithoutEcho &&
                 ((compMissingAllowed(compEvidence,progress,goal,targetYaw-yawDeg,left,right) && (!sideSeeded || left>0 || right>0)) ||
                  (goal<=AXLE_OFFSET_CM+0.1f && finalCellEchoOK(targetYaw-yawDeg,left,right)))){
          // Still within the same short, previously verified remainder.
        }else{
          haltMotors();unsigned long pauseStart=millis();
          if(front>0){compEvidence={0,0};finishWithoutEcho=false;finalCellNoEcho=false;}
          bool allMissing=false;
          bool clear=recheckCompFront(front,allMissing);
          if(!gyroGood||serialAbort())return false;
          if(!clear && !allMissing){compEvidence={0,0};finishWithoutEcho=false;finalCellNoEcho=false;}
          takeTicks(l,r);dl=(l-l0)/LEFT_TICKS_PER_CM;dr=(r-r0)/RIGHT_TICKS_PER_CM;
          progress=(dl+dr)*0.5f;
          if(progress>=goal){haltMotors();if(sign>0)nextFrontClearCm=remainingFrontCredit(compEvidence,progress);Serial.print(F("SHIFT OK cm="));Serial.println(sign*progress);return true;}
          if(clear){
            frontWaitBatches=0;
            finishWithoutEcho=false;noteCompFront(compEvidence,front,progress,goal);noteCompFront(compEvidence,front,progress,goal);
          if(front<FRONT_SAFE_GAP_CM+1.0f+max(0.0f,goal-progress))finalCellNoEcho=false;
            Serial.println(F("COMP FRONT CLEAR: resume remaining shift"));
          }else if(allMissing && ((compMissingAllowed(compEvidence,progress,goal,targetYaw-yawDeg,left,right) && (!sideSeeded || left>0 || right>0)) ||
                    (goal<=AXLE_OFFSET_CM+0.1f && finalCellEchoOK(targetYaw-yawDeg,left,right)))){
            frontWaitBatches=0;
            finishWithoutEcho=true;front=-1;
            Serial.println(F("COMP OPEN GAP: short verified remainder; slow finish"));
          }else{
            haltMotors();Serial.print(F("COMP FRONT WAIT: cm="));Serial.println(front);
            if(serialAbort()||stopAtFinalWhite()||!gyroGood)return false;
            if(++frontWaitBatches>=3){
              Serial.println(front<=0?F("COMP FRONT STOP: no front echo (no clearance evidence)"):F("COMP FRONT STOP: persistent close obstacle"));
              return false;
            }
            t0+=millis()-pauseStart;lastL=lastR=millis();sensorSlot=0;lastPing=0;continue;
          }
          frontLog=front;t0+=millis()-pauseStart;lastL=lastR=millis();prevL=l;prevR=r;
        }
      }else{
        bool leftSide=sign>0 ? sensorSlot==1 : sensorSlot%2==0;
        uint8_t trig=leftSide?LEFT_TRIG:RIGHT_TRIG,echo=leftSide?LEFT_ECHO:RIGHT_ECHO;
        float sideGap=singlePing(trig,echo);
        bool paused=false;
        if(leftSide)left=sideGap;else right=sideGap;
        unsigned long checkStart=millis();
        if(!serviceCompWall(recovery,left,right,progress,paused,allowOpening,sign,targetYaw,goal,l0,r0))return false;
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
    const float gridYawError=yawDeg-90.0f*roundf(yawDeg/90.0f);
    SideCorrection wall=sideCorrection(leftEstimate,rightEstimate,gridYawError);
    // Raw proximity still determines slow speed.
    wall.slow=wall.slow || sideCorrection(left,right).slow || recovery.active;
    int base=(wall.slow || shiftCorrect || goal-progress<1.5f || (frontLog>0 && frontLog<10.0f))?NAV_SLOW_PWM:SHIFT_NAV_PWM;
    // Keep V3 sync on the U-turn reverse unless soft recovery needs steering.
    // Ordinary wall centring is also enabled on the forward U-turn exit.
    // Reverse motion inverts lateral steering, not heading feedback.
    float limit=recovery.active?COMP_RECOVERY_YAW_DEG:COMP_MAX_YAW_BIAS_DEG;
    float requestedBias=recovery.active?sideCorrection(left,right,gridYawError).yawBias:wall.yawBias;
    float bias=compensationWallBias(uturnControl,sign,recovery.active,requestedBias,limit);
    const bool shiftOpening=allowOpening && missingSideOpening(left,right);
    if(shiftOpening){
      if(!openingLogged){
        Serial.println(sign<0?F("REVERSE OPEN SIDE: continue verified compensation"):F("FORWARD OPEN SIDE: continue compensation"));
        openingLogged=true;
      }
      base=min(base,50);
      // Reverse yaw sign is opposite to forward for the same wall clearance.
      bias=openingCompBias(sign,bias,left,right);
    }else openingLogged=false;
    int cautionSide=sign>0?compNearSide(left,right):0;
    if(cautionSide){
      base=min(base,COMP_CAUTION_PWM);
      bias=compAwayBias(cautionSide,left,right,yawDeg-targetYaw);
      if(!cautionLogged){Serial.print(F("COMP EARLY WALL CORRECTION: away from "));Serial.println(cautionSide>0?F("LEFT"):F("RIGHT"));}
      cautionLogged=true;
    }else cautionLogged=false;
    // Compare encoder motion with gyro rotation to avoid cancelling intentional steering.
    float residual=encoderResidual(dl,dr,sign,yawDeg-startYaw);
    float trim=HEADING_KP*(targetYaw+bias-yawDeg)
               -ENC_RESIDUAL_KP*residual-WALL_YAW_RATE_KD*gyroRateDps;
    trim=constrain(trim,-10.0f,10.0f);
    updateGyro();if(!gyroGood || serialAbort()){haltMotors();return false;}
    if(finishWithoutEcho){
      // Re-evaluate immediately before commanding motors, including after side pings.
      takeTicks(l,r);float now=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
      if(now>=goal){haltMotors();if(sign>0)nextFrontClearCm=remainingFrontCredit(compEvidence,now);Serial.print(F("SHIFT OK cm="));Serial.println(sign*now);return true;}
      if(!(compMissingAllowed(compEvidence,now,goal,targetYaw-yawDeg,left,right) && (!sideSeeded || left>0 || right>0)) &&
         !(goal<=AXLE_OFFSET_CM+0.1f && finalCellEchoOK(targetYaw-yawDeg,left,right))){haltMotors();Serial.println(F("COMP OPEN GAP: refresh front clearance"));finishWithoutEcho=false;sensorSlot=0;lastPing=0;continue;}
      base=min(base,50);trim=constrain(trim,-5.0f,5.0f);
    }
    MotorPair cmd=translationPWM(motorStart,sign,base,trim,dl,dr);
    if(cautionSide){
      // Suppress 70 PWM startup boost close to a wall. Preserve the
      // startup wheel-lead inhibit, but apply steering when both are powered.
      if(!motorStart.complete && cmd.l>0 && cmd.r>0){
        int t=constrain((int)roundf(trim),-5,5);
        cmd.l=COMP_CAUTION_PWM+t;cmd.r=COMP_CAUTION_PWM-t;
      }
      cmd.l=capSignedPWM(cmd.l,COMP_CAUTION_PWM_MAX);
      cmd.r=capSignedPWM(cmd.r,COMP_CAUTION_PWM_MAX);
    }
    if(shiftCorrect){cmd.l=capSignedPWM(cmd.l,55);cmd.r=capSignedPWM(cmd.r,55);}
    if(finishWithoutEcho || shiftOpening || (finalCellProbe && sign>0)){
      // Signed PWM: min(pwm,50) does not cap reverse motor magnitude.
      const int cap=sign<0?60:50;
      cmd.l=capSignedPWM(cmd.l,cap);cmd.r=capSignedPWM(cmd.r,cap);
    }
    if(traceEnabled && (lastTrace==0 || millis()-lastTrace>=TRACE_PERIOD_MS)){
      lastTrace=millis();Serial.print(F("SHIFT L/R/goal cm="));Serial.print(dl);Serial.print('/');Serial.print(dr);Serial.print('/');Serial.print(goal);
      Serial.print(F(" F/L/R="));Serial.print(frontLog);Serial.print('/');Serial.print(left);Serial.print('/');Serial.print(right);Serial.print(F(" wall bias="));Serial.print(bias);Serial.print(F(" pwm L/R="));Serial.print(cmd.l);Serial.print('/');Serial.println(cmd.r);
    }
    if(stopAtFinalWhite())return false;
    drive(cmd.l,cmd.r);
    delay(4);
  }
  // All exits are handled inside the progress and recovery loop.
}
// Return false without moving when no candidate fits. Any failure after
// motion begins is latched, because the cell pose may no longer be valid.
// Only use a fresh measurement from the intended direction and a selected
// mapped opening. Never use unrelated turn-guard samples or an unknown edge.
float consumeTurnOpeningCredit(float degrees){
  uint8_t d=(heading+(degrees>0?1:3))&3;
  bool authorized=fabs(degrees)==90.0f && isOpen(rowPos,colPos,d) &&
                  (liveOpenMask&dirBit(d)) && !(liveUnknownMask&dirBit(d));
  float credit=sideOpeningCredit(liveOpeningRange[d],authorized);
  memset(liveOpeningRange,0,sizeof(liveOpeningRange));
  return credit;
}
bool checkedTurn(float degrees){
  buildTurnWalls();
  const float preShift=preTurnShiftCm();
  bool usePlan=!directTurnClear(degrees);
  if(!usePlan && preShift>TURN_ALIGN_TOL_CM){
    const float front=filteredPing(FRONT_TRIG,FRONT_ECHO);
    if(!gyroGood||serialAbort())return false;
    if(!frontApproachOK(front) || front<FRONT_SAFE_GAP_CM+1.0f+preShift){
      Serial.print(F("TURN PLAN SELECTED: front cm="));Serial.println(front,2);
      usePlan=true;
    }
  }
  if(usePlan){
    Serial.println(F("CHECKED TURN: use verified retreat and pose-space re-plan"));
    const uint8_t wanted=(heading+(degrees>0?1:3))&3;
    return executePlannedTurn(wanted);
  }
  float turnCredit=consumeTurnOpeningCredit(degrees);
  if(!alignAxleForTurn(preShift,false,true) || !turnBy(degrees,true,true) || !shiftForTurn(AXLE_OFFSET_CM,false,false,turnCredit)){
    holdMotion(F("Compensated turn execution failed"));return false;
  }
  cellOffsetCm=0;return true;
}
// V54: use the two measured corner walls to locate the axle before a 90-degree
// pivot. The encoder-only early arrival can be too far forward. The existing
// 3 cm guard stays active; a confirmed obstruction is never ignored.
const float CORNER_AXLE_FRONT_CM=CELL_CM*0.5f-WALL_THICK_CM*0.5f-FRONT_SENSOR_TO_AXLE_CM;
const float CORNER_ALIGN_TOL_CM=0.45f;
const float CORNER_MAX_REVERSE_CM=AXLE_OFFSET_CM+1.0f;
const float CORNER_MAX_YAW_DEG=6.0f;
const float CORNER_WALL_REPEAT_CM=1.5f;

// x/y use maze coordinates, and heading is clockwise from north.
// With the front and outside walls known, estimate both axle coordinates.
struct CornerWallPose { float along,lateral,yaw; };
bool estimateCornerWallPose(float front,float outside,bool outsideLeft,float yawError,CornerWallPose &out){
  if(front<TURN_FRONT_MIN_CM || front>=FRONT_WALL_DETECT_CM){
    Serial.print(F("CORNER REJECT REASON: front cm out of range="));Serial.println(front,2);return false;
  }
  if(outside<TURN_SIDE_MIN_CM || outside>=SIDE_FOLLOW_CM){
    Serial.print(F("CORNER REJECT REASON: outside wall cm out of range="));Serial.println(outside,2);return false;
  }
  if(fabs(yawError)>CORNER_MAX_YAW_DEG){
    Serial.print(F("CORNER REJECT REASON: yaw error deg="));Serial.println(yawError,2);return false;
  }
  const float a=radiansLocal(yawError),half=(CELL_CM-WALL_THICK_CM)*0.5f;
  const float sensorLateral=WHEEL_OUTER_WIDTH_CM*0.5f-
      (outsideLeft?CLOSE_LEFT_SENSOR_INBOARD_CM:CLOSE_RIGHT_SENSOR_INBOARD_CM);
  const float sensorAlong=outsideLeft?CLOSE_LEFT_SENSOR_FORWARD_CM:CLOSE_RIGHT_SENSOR_FORWARD_CM;
  const float sideAxle=(outside+sensorLateral)*cosf(a)+(outsideLeft?-1.0f:1.0f)*sensorAlong*sinf(a);
  out.along=half-(front+FRONT_SENSOR_TO_AXLE_CM)*cosf(a);
  out.lateral=outsideLeft?sideAxle-half:half-sideAxle;
  out.yaw=yawError;
  if(fabs(out.along)>START_MAX_OFFSET_CM || fabs(out.lateral)>START_MAX_OFFSET_CM){
    Serial.print(F("CORNER REJECT REASON: axle offset along/lateral cm="));
    Serial.print(out.along,2);Serial.print('/');Serial.println(out.lateral,2);return false;
  }
  return true;
}
Pose cornerModelPose(const CornerWallPose &w){
  const float a=heading*90.0f,t=radiansLocal(a);
  return {cellX()+w.along*sinf(t)+w.lateral*cosf(t),
          cellY()-w.along*cosf(t)+w.lateral*sinf(t),a+w.yaw};
}
// V59: F/L/R of the last cell scan. Reused while the robot has not moved since
// (same encoder counts, same heading): by the next move (L/R) and as the first frame
// of the corner wall alignment (F + outside wall). Saves ~0.36 s each.
float scanFrontCm=-1,scanLeftCm=-1,scanRightCm=-1;
uint32_t scanTicksL=0,scanTicksR=0;
unsigned long scanDoneMs=0;
uint8_t scanHeading=0;
bool scanSidesValid=false;
bool scanStillFresh(){
  uint32_t tl,tr;takeTicks(tl,tr);
  return scanSidesValid && scanHeading==heading && tl==scanTicksL && tr==scanTicksR &&
         millis()-scanDoneMs<=1500UL;
}
// V59c: lateral axle offset from the cell centre line, from the last cell scan
// (+ = right of centre). Same wall model as the driving controller; 0 if the scan
// is stale (robot moved since) or no side wall is within range.
float scanLateralCm(){
  if(!scanStillFresh())return 0.0f;
  float e=yawDeg-heading*90.0f;e-=360.0f*roundf(e/360.0f);
  return constrain(-sideCorrection(scanLeftCm,scanRightCm,e).errorCm,-START_MAX_OFFSET_CM,START_MAX_OFFSET_CM);
}
bool readCornerWallPose(bool outsideLeft,CornerWallPose &w){
  // Two independent frames; no movement while collecting them.
  // V59: the first frame is the cell scan when the robot has not moved since.
  float f1,s1;
  const float scanSide=outsideLeft?scanLeftCm:scanRightCm;
  if(scanStillFresh() && scanFrontCm>0 && scanSide>0){
    f1=scanFrontCm;s1=scanSide;haltMotors();updateGyro();
  }else{
    haltMotors();delay(60);updateGyro();
    f1=filteredPing(FRONT_TRIG,FRONT_ECHO);
    s1=filteredPing(outsideLeft?LEFT_TRIG:RIGHT_TRIG,outsideLeft?LEFT_ECHO:RIGHT_ECHO);
  }
  if(!gyroGood||serialAbort())return false;
  float f2=filteredPing(FRONT_TRIG,FRONT_ECHO);
  float s2=filteredPing(outsideLeft?LEFT_TRIG:RIGHT_TRIG,outsideLeft?LEFT_ECHO:RIGHT_ECHO);
  updateGyro();if(!gyroGood||serialAbort())return false;
  float a=heading*90.0f; a+=360.0f*roundf((yawDeg-a)/360.0f);
  Serial.print(F("CORNER WALL POSE F1/F2/outside1/outside2="));Serial.print(f1,2);Serial.print('/');Serial.print(f2,2);Serial.print('/');Serial.print(s1,2);Serial.print('/');Serial.println(s2,2);
  if(f1<TURN_FRONT_MIN_CM||f2<TURN_FRONT_MIN_CM||s1<TURN_SIDE_MIN_CM||s2<TURN_SIDE_MIN_CM||
     fabs(f1-f2)>CORNER_WALL_REPEAT_CM||fabs(s1-s2)>CORNER_WALL_REPEAT_CM){
    Serial.println(F("CORNER REJECT REASON: readings too close or not repeatable"));return false;
  }
  // Use the closer front reading for conservative reverse alignment.
  // V59u: average (was the closer reading: one low ping caused over-reverses).
  return estimateCornerWallPose((f1+f2)*0.5f,(s1+s2)*0.5f,outsideLeft,yawDeg-a,w);
}
bool cornerWallSweep(const CornerWallPose &w,float degrees,float reverse){
  Pose p=cornerModelPose(w);float a=radiansLocal(p.a),end=heading*90.0f+degrees,u=radiansLocal(end);
  Pose q={p.x-reverse*sinf(a),p.y+reverse*cosf(a),p.a};
  Pose r={q.x,q.y,end};
  Pose z={r.x+AXLE_OFFSET_CM*sinf(u),r.y-AXLE_OFFSET_CM*cosf(u),end};
  return sweepClear(p,q)&&sweepClear(q,r)&&sweepClear(r,z);
}
// Applies only where both reference walls and a physically traversed rear
// passage exist. Never authorize a retreat at an unverified starting pose.
bool wallReferencedCornerAvailable(float degrees){
  if(fabs(degrees)!=90.0f || !wasTraversed(rowPos,colPos,opp(heading)))return false;
  uint8_t outside=(heading+(degrees<0?1:3))&3;
  uint8_t bits=dirBit(heading)|dirBit(outside);
  const Cell &c=grid[idAt(rowPos,colPos)];
  return !(liveUnknownMask&bits) && (c.known&bits)==bits && (c.wall&bits)==bits &&
         !(observedOpen[idAt(rowPos,colPos)]&bits);
}
bool wallReferencedCorner(float degrees){
  const bool outsideLeft=degrees>0;
  CornerWallPose w={};
  if(!readCornerWallPose(outsideLeft,w)){
    Serial.println(F("CORNER WALL ALIGN REJECT: reference readings unavailable"));return false;
  }
  buildTurnWalls();
  float retreat=w.along>CORNER_ALIGN_TOL_CM?w.along/cosf(radiansLocal(w.yaw)):0.0f;
  Serial.print(F("CORNER WALL ALIGN axle along/lateral/reverse="));Serial.print(w.along,2);Serial.print('/');Serial.print(w.lateral,2);Serial.print('/');Serial.println(retreat,2);
  // A small rearward axle error is fine only when the complete sweep fits.
  if(retreat>CORNER_MAX_REVERSE_CM || !cornerWallSweep(w,degrees,retreat)){
    Serial.println(F("CORNER WALL ALIGN REJECT: measured pose/sweep not clear"));return false;
  }
  // The measured front wall supersedes the encoder-only offset (V59u: also before moving).
  cellOffsetCm=w.along-AXLE_OFFSET_CM;
  // V59u: axle BEHIND the pivot point (log: -3.46 / -2.91 accepted as OK; the 3 cm error became a
  // sideways error after the turn and the next move stopped at 15 deg yaw). Drive forward toward the
  // measured front wall first; the shift keeps its own front checks.
  if(w.along<-CORNER_ALIGN_TOL_CM){
    const float fwd=-w.along/cosf(radiansLocal(w.yaw));
    const float frontNow=CORNER_AXLE_FRONT_CM-w.along; // model front reading at this pose
    if(fwd>START_MAX_OFFSET_CM || frontNow-fwd<FRONT_SAFE_GAP_CM+1.0f){
      Serial.println(F("CORNER FORWARD ALIGN SKIPPED: standard corner turn"));return false;
    }
    Serial.print(F("CORNER FORWARD ALIGN cm="));Serial.println(fwd,2);
    uint32_t l0,r0,l,r;takeTicks(l0,r0);
    const bool ok=shiftForTurn(fwd,false,false,0.0f);
    delay(60);updateGyro();takeTicks(l,r);
    cellOffsetCm+=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
    if(!ok || failed || !gyroGood){
      if(!failed && gyroGood)Serial.println(F("CORNER FORWARD ALIGN incomplete: standard corner turn"));
      return false;
    }
    if(!readCornerWallPose(outsideLeft,w)){Serial.println(F("CORNER FORWARD ALIGN: pose not re-read; standard corner turn"));return false;}
    cellOffsetCm=w.along-AXLE_OFFSET_CM;
    retreat=w.along>CORNER_ALIGN_TOL_CM?w.along/cosf(radiansLocal(w.yaw)):0.0f;
    if(retreat>CORNER_MAX_REVERSE_CM || fabs(w.along)>CORNER_ALIGN_TOL_CM+1.0f || !cornerWallSweep(w,degrees,retreat)){
      Serial.println(F("CORNER FORWARD ALIGN: pose not inside tolerance; standard corner turn"));return false;
    }
  }
  float totalReverse=0.0f;
  for(uint8_t i=0;i<2 && retreat>0.01f;i++){
    uint32_t l0,r0,l,r;takeTicks(l0,r0);
    if(!shiftForTurn(-retreat,false,true,0.0f)){
      holdMotion(F("Corner wall-referenced reverse failed"));return false;
    }
    delay(60);updateGyro();takeTicks(l,r);
    float dl=(l-l0)/LEFT_TICKS_PER_CM,dr=(r-r0)/RIGHT_TICKS_PER_CM;
    totalReverse+=(dl+dr)*0.5f;
    cellOffsetCm-=(dl+dr)*0.5f; // V59u: encoder estimate if the re-read below fails
    // V59u: no hold before the rotation: the pose is known, so use the standard corner turn.
    if(totalReverse>CORNER_MAX_REVERSE_CM+0.3f || !readCornerWallPose(outsideLeft,w)){
      Serial.println(F("CORNER: reverse pose not re-read; standard corner turn"));return false;
    }
    // Keep the current heading and map; the measured front position now
    // supersedes the stale encoder-only cell offset.
    cellOffsetCm=w.along-AXLE_OFFSET_CM;
    retreat=w.along>CORNER_ALIGN_TOL_CM?w.along/cosf(radiansLocal(w.yaw)):0.0f;
    if(totalReverse+retreat>CORNER_MAX_REVERSE_CM || !cornerWallSweep(w,degrees,retreat)){
      Serial.println(F("CORNER: corrected sweep not verified; standard corner turn"));return false; // V59u: was a hold
    }
  }
  if(w.along>CORNER_ALIGN_TOL_CM || !cornerWallSweep(w,degrees,0.0f)){
    if(totalReverse>0.0f)Serial.println(F("CORNER: alignment outside tolerance; standard corner turn")); // V59u: was a hold
    return false;
  }
  Serial.print(F("CORNER ALIGN OK front target cm="));Serial.println(CORNER_AXLE_FRONT_CM,2);
  // Stale side-opening credit from before the retreat is deliberately not used.
  memset(liveOpeningRange,0,sizeof(liveOpeningRange));nextFrontClearCm=0;
  const float pivotAlongNew=w.lateral*(degrees>0?1.0f:-1.0f);
  Serial.print(F("CORNER: rotate deg="));Serial.println(degrees);
  if(!rotateCornerWithRetry(degrees,true)){ // rear passage was traversed (checked by caller)
    holdMotion(F("Corner rotation failed after wall alignment"));return false;
  }
  delay(TURN_PAUSE_MS);updateGyro();
  uint32_t l0,r0,l,r;takeTicks(l0,r0);
  Serial.println(F("CORNER: forward compensation"));
  if(!shiftForTurn(AXLE_OFFSET_CM,false,false,0.0f)){
    holdMotion(F("Corner forward compensation failed"));return false;
  }
  delay(60);updateGyro();takeTicks(l,r);
  if(!gyroGood||serialAbort())return false;
  const float actualForward=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
  cellOffsetCm=pivotAlongNew+actualForward-AXLE_OFFSET_CM;
  if(fabs(cellOffsetCm)>START_MAX_OFFSET_CM){
    holdMotion(F("Corner final offset outside verified range"));return false;
  }
  Serial.print(F("CORNER WALL ALIGN COMPLETE: new cell offset cm="));Serial.println(cellOffsetCm,2);
  return true;
}

// V57 (B): rotate a 90-degree corner; if ONLY the close-clearance guard stops
// it, rotate back to the grid heading (retracing the swept, clear path), reverse
// a little along the verified-open rear passage and try again.
const uint8_t CORNER_TURN_RETRIES=2;
const float CORNER_RETRY_REVERSE_CM=1.5f;
bool rotateCornerWithRetry(float degrees,bool rearOpen){
  if(turnBy(degrees,true,true))return true;
  for(uint8_t attempt=1;attempt<=CORNER_TURN_RETRIES;attempt++){
    if(!lastTurnGuardStop||!rearOpen||failed||motionHold||!gyroGood||serialAbort())return false;
    Serial.print(F("CORNER TURN RETRY "));Serial.print(attempt);Serial.println(F(": rotate back, reverse, retry"));
    delay(RECOVERY_SETTLE_MS);updateGyro();
    if(!turnBy(0.0f,false,true))return false;        // back to current grid heading
    delay(TURN_PAUSE_MS);updateGyro();
    if(!shiftForTurn(-CORNER_RETRY_REVERSE_CM,false,true,0.0f))return false;
    delay(TURN_PAUSE_MS);updateGyro();
    if(turnBy(degrees,true,true)){Serial.println(F("CORNER TURN RETRY OK"));return true;}
  }
  return false;
}
// Compensated 90-degree turn. Use the previously tested motion sequence
// with runtime guards; the unknown-rear startup exception is configurable.
bool turnWithPositionCompensation(float degrees){
  if(wallReferencedCornerAvailable(degrees)){
    if(wallReferencedCorner(degrees))return true;
    // V57: a rejected alignment check (before any movement) no longer blocks
    // the turn; use the standard corner turn below. If the robot already moved
    // (motionHold) or was aborted, still stop.
    if(failed||motionHold||!gyroGood)return false;
    Serial.println(F("CORNER WALL ALIGN SKIPPED: using standard corner turn"));
  }
  const float preShift=preTurnShiftCm();
  const float reverseCm=-preShift;
  const uint8_t back=opp(heading);
  const bool rearOpen=isOpen(rowPos,colPos,back);
  const bool rearUnknown=!(grid[idAt(rowPos,colPos)].known & dirBit(back));
  const bool freshCorner=completedMoves==0 && rowPos==START_ROW && colPos==START_COL &&
                         rearUnknown && START_CORNER_REVERSE_CLEAR && USE_TESTED_TURN_FALLBACK;
  // V59v: a robot that arrived SHORT needs a small forward alignment. This branch only allowed a
  // reverse, so any forward need > 0.35 cm went to the strict planner, which refused near a front wall
  // (logs: 0.44 cm at (-5,1) and 2.9 cm ended two 9x9 runs). Allow up to START_MAX_OFFSET_CM forward
  // when a fresh front echo still leaves >= 5 cm after the shift (the shift keeps its own front checks).
  bool forwardOK=false;
  if(reverseCm<0 && reverseCm>=-START_MAX_OFFSET_CM){
    const float f=filteredPing(FRONT_TRIG,FRONT_ECHO);
    if(!gyroGood||serialAbort())return false;
    forwardOK=f>0 && f<250.0f && f+reverseCm>=FRONT_SAFE_GAP_CM+1.0f;
    Serial.print(F("CORNER: forward alignment cm="));Serial.print(-reverseCm,2);
    Serial.print(F(" front cm="));Serial.print(f,2);Serial.println(forwardOK?F(" OK"):F(" not allowed"));
  }
  if(USE_TESTED_TURN_FALLBACK && USE_MANUAL_CORNER_TURN && fabs(degrees)==90.0f && (rearOpen || freshCorner) &&
     (reverseCm>=0 || forwardOK) && reverseCm<=AXLE_OFFSET_CM+1.0f){
    buildTurnWalls();
    if(!directTurnClear(degrees))Serial.println(F("CORNER MODEL WARNING: supervised V3 fallback; actual sweep must be clear"));
    if(freshCorner)Serial.println(F("START CORNER: assumed verified reverse/sweep clearance; rear remains unknown"));
    const float turnCredit=consumeTurnOpeningCredit(degrees);
    // V59c: the side offset now (before any motion) becomes the along-track offset
    // after the pivot; the next cell move absorbs it at no extra time.
    const float turnLateral=scanLateralCm();
    Serial.print(F("CORNER: reverse cm="));Serial.println(reverseCm);
    haltMotors();delay(TURN_PAUSE_MS);updateGyro();
    if(!alignAxleForTurn(preShift,false,rearOpen)){holdMotion(F("Corner pre-turn alignment failed"));return false;}
    delay(TURN_PAUSE_MS);updateGyro();
    Serial.print(F("CORNER: rotate deg="));Serial.println(degrees);
    if(!rotateCornerWithRetry(degrees,rearOpen)){holdMotion(F("Corner rotation failed"));return false;}
    delay(TURN_PAUSE_MS);updateGyro();
    Serial.println(F("CORNER: forward compensation"));
    if(!shiftForTurn(AXLE_OFFSET_CM,false,false,turnCredit)){holdMotion(F("Corner forward compensation failed"));return false;}
    cellOffsetCm=(degrees>0?1.0f:-1.0f)*turnLateral;
    if(fabs(turnLateral)>=0.3f){Serial.print(F("TURN CENTRE FIX: side offset -> along offset cm="));Serial.println(cellOffsetCm,2);}
    return true;
  }
  // A mapped rear wall or unapproved startup geometry uses the strict planner.
  Serial.println(F("CHECKED TURN: strict mapped clearance"));
  return checkedTurn(degrees);
}
// A dead end is three positively classified walls, not three missing echoes.
bool atDeadEnd(){
  const uint8_t sides=dirBit(heading)|dirBit((heading+1)&3)|dirBit((heading+3)&3);
  const Cell &c=grid[idAt(rowPos,colPos)];
  return !liveUnknownMask && !(observedOpen[idAt(rowPos,colPos)]&sides) && (c.known&sides)==sides && (c.wall&sides)==sides;
}
// Check the same reverse / 180 deg pivot / forward path with the new axle offset.
// The pre-turn alignment uses the actual offset; the forward shift restores centre.
const float UTURN_SHIFT_CM=AXLE_OFFSET_CM; // forward compensation after pivot
bool fixedUTurnClear(){
  buildTurnWalls();
  float a=heading*90.0f,t=radiansLocal(a);
  float fx=sinf(t),fy=-cosf(t);
  Pose p={cellX()+(AXLE_OFFSET_CM+cellOffsetCm)*fx,
          cellY()+(AXLE_OFFSET_CM+cellOffsetCm)*fy,a};
  const float preShift=preTurnShiftCm();
  Pose q={p.x+preShift*fx,p.y+preShift*fy,a};
  Pose r={q.x,q.y,a+180.0f};
  Pose z={r.x-UTURN_SHIFT_CM*fx,r.y-UTURN_SHIFT_CM*fy,a+180.0f};
  return sweepClear(p,q)&&sweepClear(q,r)&&sweepClear(r,z);
}
// Offset-aware U-turn with optional supervised V3 fallback and runtime guards.
bool automaticUTurn(){
  memset(liveOpeningRange,0,sizeof(liveOpeningRange));
  const uint8_t back=opp(heading);
  if(!isOpen(rowPos,colPos,back) || !(liveOpenMask&dirBit(back)))return false;
  if(!gyroGood || serialAbort())return false;
  // Model failure is advisory only in the explicit supervised fallback mode.
  if(!fixedUTurnClear()){
    if(!USE_TESTED_TURN_FALLBACK){
      die(F("U-TURN STOP: compensated sweep does not fit modeled geometry"));return false;
    }
    Serial.println(F("U-TURN MODEL WARNING: supervised V3 fallback; actual sweep must be clear"));
  }
  if(!gyroGood || serialAbort())return false;
  Serial.println(F("AUTO U-TURN V43: offset-aware alignment / 180 / forward compensation"));
  const float oldOffset=cellOffsetCm;
  const float preShift=preTurnShiftCm();
  const float pivotResidual=AXLE_OFFSET_CM+oldOffset+preShift;
  haltMotors();delay(TURN_PAUSE_MS);updateGyro();
  Serial.print(F("U-TURN: signed pre-turn alignment cm="));Serial.println(preShift,2);
  if(!alignAxleForTurn(preShift,true,!inferredStartRear && isOpen(rowPos,colPos,back))){holdMotion(F("U-turn pre-turn alignment failed"));return false;}
  delay(TURN_PAUSE_MS);updateGyro();
  Serial.println(F("U-TURN: rotate 180 degrees"));
  if(!turnBy(180.0f,true,false,true)){holdMotion(F("U-turn rotation failed; pose uncertain"));return false;}
  delay(TURN_PAUSE_MS);updateGyro();
  // At a starting dead end the rear exit was inferred, not measured.
  // Now facing it, verify passage before the forward compensation.
  if(inferredStartRear){
    const float threshold=FRONT_WALL_DETECT_CM+AXLE_OFFSET_CM+pivotResidual;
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
  Serial.print(F("U-TURN: forward cm="));Serial.print(UTURN_SHIFT_CM,2);Serial.println(F(" in new heading, wall centring enabled"));
  if(!shiftForTurn(UTURN_SHIFT_CM,true)){holdMotion(F("U-turn forward compensation failed"));return false;}
  // After the pivot, the residual projects with the opposite sign.
  // Forward compensation restores the nominal chassis-centred reference.
  cellOffsetCm=-pivotResidual;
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
      if(!failed&&!motionHold)holdMotion(F("Automatic U-turn failed: rear passage or motion fault"));
      return false;
    }
    Serial.println(F("U-TURN OK: exit by forward motion"));
  }else if(!turnWithPositionCompensation(angle))return false;
  heading=wanted;delay(TURN_PAUSE_MS);return true;
}
void recordObservation(uint8_t d,float cm,float threshold) {
  if(cm<=0){
    liveUnknownMask|=dirBit(d);
    // Keep prior classified internal passage available; face() is followed by
    // fresh front confirmation. Do not classify a new passage from no echo.
    if(d!=heading && isOpen(rowPos,colPos,d))liveOpenMask|=dirBit(d);
    return;
  }
  if(cm>=threshold)observedOpen[idAt(rowPos,colPos)]|=dirBit(d);
  else observedOpen[idAt(rowPos,colPos)]&=uint8_t(~dirBit(d));
  if(routeActive){
    int rr=int(rowPos)-minRow,cc=int(colPos)-minCol;
    if(rr>=0&&rr<4&&cc>=0&&cc<4){
      uint8_t id=rr*4+cc;
      if(MazeMemory4::neighbor(4,id,d)>=0 && (learned4.cell[id].known&dirBit(d)) && (bool(cm<threshold)!=bool(learned4.cell[id].wall&dirBit(d)))){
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
// V57d: per-visit count of scans in which a direction returned NO echo at all
// (all 5 pings missing) while the robot was aligned. A wall within range always
// echoes in these logs, so repeated total silence = passage toward the open end.
uint8_t noEchoCell=255;
uint8_t noEchoCount[4]={};
bool noEchoOthersValid=false; // the other sensors returned real echoes (sensors work)
// V59f: rescanMask = absolute directions to measure again (0 = full scan). The other
// directions keep the values of the previous scan from this same pose (only used by
// the rescan loop right after a full scan, so nothing has moved in between).
bool lastLeftSilent=false,lastRightSilent=false;
bool scanCell(uint8_t rescanMask=0){
  float prevRange[4];memcpy(prevRange,liveOpeningRange,sizeof(prevRange));
  nextFrontClearCm=0;memset(liveOpeningRange,0,sizeof(liveOpeningRange));
  uint8_t id=idAt(rowPos,colPos);
  if(!grid[id].visited){grid[id].visited=1;visitedCount++;}
  if(grid[id].scans<255)grid[id].scans++;
  if(scanAttempts[id][heading]<255)++scanAttempts[id][heading];
  if(serialAbort())return false;
  const uint8_t fd=heading,ld=(heading+3)&3,rd=(heading+1)&3;
  const bool full=rescanMask==0;
  // V59f (F): first scan of the run = the start-up wall check, if the robot has not moved.
  bool useStartup=false;
  if(full && startupScan.valid && completedMoves==0){
    uint32_t tl,tr;takeTicks(tl,tr);
    useStartup=tl==startupScan.tl && tr==startupScan.tr;
  }
  startupScan.valid=false;
  // The start-up front used a threshold without the offset; re-measure if it is near it.
  const bool startupFrontOK=useStartup && fabs(startupScan.f-(FRONT_WALL_DETECT_CM-cellOffsetCm))>=4.0f;
  const bool doF=(useStartup && !startupFrontOK) || (!useStartup && (full||(rescanMask&dirBit(fd))));
  const bool doL=!useStartup && (full||(rescanMask&dirBit(ld)));
  const bool doR=!useStartup && (full||(rescanMask&dirBit(rd)));
  if(useStartup)Serial.println(F("SCAN: reuse start-up wall check (robot not moved)"));
  else if(!full){Serial.print(F("RESCAN only unknown:"));if(doF)Serial.print(F(" F"));if(doL)Serial.print(F(" L"));if(doR)Serial.print(F(" R"));Serial.println();}
  float f=scanFrontCm,l=scanLeftCm,r=scanRightCm;
  if(useStartup){
    f=startupScan.f;frontScanAllMissing=startupScan.fSilent;lastStationaryFront=f;
    liveOpeningRange[fd]=startupScan.rangeF;
    l=startupScan.l;r=startupScan.r;lastLeftSilent=startupScan.lSilent;lastRightSilent=startupScan.rSilent;
    liveOpeningRange[ld]=startupScan.rangeL;liveOpeningRange[rd]=startupScan.rangeR;
    frontSnap.valid=false;
  }
  if(doF){
    f=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
    frontScanAllMissing=lastScanAllMissing;lastStationaryFront=f;
    liveOpeningRange[fd]=stationaryOpeningRange();
    saveFrontSnap(f); // V59f: before the L/R scans overwrite the sample statistics
  }else if(!useStartup)liveOpeningRange[fd]=prevRange[fd];
  if(doL){
    l=scanPassage(LEFT_TRIG,LEFT_ECHO,WALL_DETECT_CM,'L');
    lastLeftSilent=lastScanAllMissing;
    liveOpeningRange[ld]=stationaryOpeningRange();
  }else if(!useStartup)liveOpeningRange[ld]=prevRange[ld];
  if(doR){
    r=scanPassage(RIGHT_TRIG,RIGHT_ECHO,WALL_DETECT_CM,'R');
    lastRightSilent=lastScanAllMissing;
    liveOpeningRange[rd]=stationaryOpeningRange();
  }else if(!useStartup)liveOpeningRange[rd]=prevRange[rd];
  const bool leftSilent=lastLeftSilent,rightSilent=lastRightSilent;
  {
    if(noEchoCell!=id){noEchoCell=id;memset(noEchoCount,0,sizeof(noEchoCount));}
    float e=yawDeg-heading*90.0f;e-=360.0f*roundf(e/360.0f);
    const bool aligned=fabs(e)<=5.0f;
    // Count only sides actually measured in this scan (start-up readings count as a scan).
    if(doL||useStartup)noEchoCount[ld]=(aligned&&leftSilent)?uint8_t(min(255,noEchoCount[ld]+1)):0;
    if(doR||useStartup)noEchoCount[rd]=(aligned&&rightSilent)?uint8_t(min(255,noEchoCount[rd]+1)):0;
    // Front must echo, plus the side opposite any silent one, so the sensors are proven working.
    noEchoOthersValid=f>0 && ((leftSilent&&!rightSilent&&r>0)||(rightSilent&&!leftSilent&&l>0));
  }
  liveOpenMask=0;liveUnknownMask=0;
  // A short arrival shifts the front wall reference by -cellOffsetCm.
  recordObservation(heading,f,FRONT_WALL_DETECT_CM-cellOffsetCm);
  recordObservation((heading+3)&3,l,WALL_DETECT_CM);
  recordObservation((heading+1)&3,r,WALL_DETECT_CM);
  // V57 (A): a measured front wall gives the true along-track position, which
  // replaces the encoder estimate (drift / coasting). The existing pre-turn
  // alignment then backs up to the correct distance before any turn.
  // along = axle position ahead of cell centre (same model as the corner alignment).
  if(completedMoves>0 && f>=TURN_FRONT_MIN_CM && f<FRONT_WALL_DETECT_CM-cellOffsetCm){
    const float along=CORNER_AXLE_FRONT_CM-f;
    const float measured=along-AXLE_OFFSET_CM;
    if(fabs(along)<=START_MAX_OFFSET_CM && fabs(measured-cellOffsetCm)>ARRIVAL_TOL_CM){
      Serial.print(F("FRONT WALL POSITION FIX: offset encoder/front cm="));
      Serial.print(cellOffsetCm,2);Serial.print('/');Serial.println(measured,2);
      cellOffsetCm=measured;
    }
  }else if(mazeB && f>=FRONT_WALL_DETECT_CM-cellOffsetCm && f<60.0f &&
           frontSnap.valid && frontSnap.cm==f && fabs(f-frontSnap.minEcho)<=1.0f){
    // V59u: 9x9 GRID SNAP. Every front wall lies a whole number of cells beyond the nearest one,
    // so a clean echo 1-2 cells away also gives the along-track position (log v59s: the entry
    // left the robot ~10 cm off; walls read 70/45/20 instead of ~80/55/30, and it drove into one).
    const float k=roundf((f-CORNER_AXLE_FRONT_CM)/CELL_CM);
    const float along=CORNER_AXLE_FRONT_CM-(f-k*CELL_CM);
    const float measured=along-AXLE_OFFSET_CM;
    if(k>=1.0f && fabs(along)<=CELL_CM*0.5f-1.0f && fabs(measured-cellOffsetCm)>1.0f){
      Serial.print(F("9x9 GRID SNAP: front cm="));Serial.print(f,2);Serial.print(F(" cells="));Serial.print((int)k);
      Serial.print(F(" offset encoder/wall cm="));Serial.print(cellOffsetCm,2);Serial.print('/');Serial.println(measured,2);
      cellOffsetCm=measured;
    }
  }
  // Rear is known after arrival; at initial placement it may be unknown.
  if(isOpen(rowPos,colPos,(heading+2)&3))liveOpenMask|=dirBit((heading+2)&3);
  scanFrontCm=f;scanLeftCm=l;scanRightCm=r;scanHeading=heading;scanDoneMs=millis();
  takeTicks(scanTicksL,scanTicksR);scanSidesValid=true;
  if(failed || serialAbort() || !gyroGood)return false;
  Serial.print(F("EXPLORE visited="));Serial.print(visitedCount);Serial.print('/');Serial.print(PHYSICAL_CELLS);
  Serial.print(F(" moves="));Serial.println(completedMoves);
  Serial.print(F("CELL ("));Serial.print(int(rowPos)-START_ROW);Serial.print(',');
  Serial.print(int(colPos)-START_COL);Serial.print(F(") heading="));Serial.print(DIR_LABEL[heading]);
  Serial.print(F(" F/L/R cm="));Serial.print(f);Serial.print('/');Serial.print(l);Serial.print('/');Serial.println(r);
  if(traceEnabled){Serial.print(F("SCAN openMask/unknownMask/offset="));Serial.print(liveOpenMask);Serial.print('/');Serial.print(liveUnknownMask);Serial.print('/');Serial.println(cellOffsetCm);}
  return true;
}

// Exact 15/16 recovery. The observed four-by-four rectangle must contain
// exactly 15 visited cells and exactly one possible entrance to its missing
// cell. Unknown is not a wall. A known wall cannot be selected.
int lastCellEntrance(uint8_t &source){
  if(mazeB || runAttempt!=1 || routeActive || visitedCount!=15 || maxRow-minRow!=3 || maxCol-minCol!=3)return -1;
  int mr=-1,mc=-1;uint8_t count=0;
  for(int r=minRow;r<=maxRow;r++)for(int c=minCol;c<=maxCol;c++){
    if(grid[idAt(r,c)].visited)++count;
    else {if(mr>=0)return -1;mr=r;mc=c;}
  }
  if(count!=15||mr<0||!possibleCell(mr,mc))return -1;
  int found=-1;
  for(uint8_t d=0;d<4;d++){
    int r=mr-DR[d],c=mc-DC[d];
    if(r<minRow||r>maxRow||c<minCol||c>maxCol)continue;
    uint8_t id=idAt(r,c),ni=idAt(mr,mc),b=dirBit(d),ob=dirBit(opp(d));
    if(!grid[id].visited||isExitEdge(r,c,d))continue;
    if(((grid[id].known&b)&&(grid[id].wall&b)) || ((grid[ni].known&ob)&&(grid[ni].wall&ob)))continue;
    if(found>=0)return -1;
    found=d;source=id;
  }
  return found;
}
// If the unknown edge is not logically unique, inspect a side passage with
// the front sensor without guessing that a missing echo means open.
int localUnknownInspection(){
  if(!exploring() || routeActive || startupRecoveryPending)return -1;
  uint8_t id=idAt(rowPos,colPos);
  for(uint8_t d=0;d<4;d++){
    int r=int(rowPos)+DR[d],c=int(colPos)+DC[d];
    // V58c: an unknown FRONT is inspected too (re-ping, no turn); never the rear.
    if(d==opp(heading)||!possibleCell(r,c)||isExitEdge(rowPos,colPos,d))continue;
    if((grid[id].known&dirBit(d)) || !(liveUnknownMask&dirBit(d)) || (finalProbeTried[id]&dirBit(d)))continue;
    return d;
  }
  return -1;
}

// Resolve the direction only from a marked cell and a unique measured open
// exterior-compatible edge. Incoming/traversed edges cannot be the exit.
int markedExitDirection(uint8_t id,int r,int c){
  if(!markerSeen[id])return -1;
  int candidate=-1;
  for(uint8_t d=0;d<4;d++){
    if(!(observedOpen[id]&dirBit(d)) || (travelled[id]&dirBit(d)) || !exitConsistent(r,c,d))continue;
    if(candidate>=0)return -1;
    candidate=d;
  }
  return candidate;
}
void resolveMarkerAtCurrentCell(){
  if(mazeB||runAttempt!=1||routeActive||exitRow>=0)return;
  uint8_t id=idAt(rowPos,colPos);
  int d=markedExitDirection(id,rowPos,colPos);
  if(d>=0){rememberExit(rowPos,colPos,uint8_t(d),true);return;}
  // Once the relevant extent is known, a fresh marker and exactly one
  // non-walled, unresolved outer edge can identify the exit from any approach.
  // No movement outside the rectangle is authorized by this inference.
  if(markerVisitCell==id && maxRow-minRow==3 && maxCol-minCol==3){
    int candidate=-1;uint8_t count=0;
    for(uint8_t k=0;k<4;k++){
      if(possibleCell(int(rowPos)+DR[k],int(colPos)+DC[k]) || !exitConsistent(rowPos,colPos,k))continue;
      if((travelled[id]&dirBit(k)) || !(liveUnknownMask&dirBit(k)))continue;
      if((grid[id].known&dirBit(k)) && (grid[id].wall&dirBit(k)))continue;
      candidate=k;++count;
    }
    if(count==1 && rememberExit(rowPos,colPos,uint8_t(candidate),true)){
      observedOpen[id]|=dirBit(candidate);liveUnknownMask&=uint8_t(~dirBit(candidate));
      Serial.println(F("WHITE MARKER: unique unresolved exterior edge recorded"));return;
    }
  }
  // A white ring, verified incoming path, two measured side walls and a
  // completely absent outward echo are consistent with the open end corridor.
  // No missing-echo observation alone creates an exit or authorizes motion.
  uint8_t sides=dirBit((heading+1)&3)|dirBit((heading+3)&3);
  if(frontScanAllMissing && markerVisitCell==id && (liveUnknownMask&dirBit(heading)) &&
     !(liveUnknownMask&sides) && (grid[id].known&sides)==sides && (grid[id].wall&sides)==sides &&
     wasTraversed(rowPos,colPos,opp(heading)) && exitConsistent(rowPos,colPos,heading)){
    if(rememberExit(rowPos,colPos,heading,true)){
      observedOpen[id]|=dirBit(heading); // IR + topology evidence, NOT a range measurement
      liveUnknownMask&=uint8_t(~dirBit(heading));
      Serial.println(F("WHITE RING + EXIT CORRIDOR: no outward echo; record exit"));
    }
  }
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
  uint8_t srcCell=idAt(rowPos,colPos);
  if(mazeB){
    // V58: no cell+heading BFS in B (uint8_t states). Only offer a rescan here.
    return ((liveUnknownMask || observableUnknown(srcCell,heading)) && scanAttempts[srcCell][heading]<SCAN_RETRIES)?-2:-1;
  }
  memset(navSeen,0,sizeof(navSeen));
  uint8_t src=srcCell*4+heading;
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
// =============== FLOOD FILL EXPLORATION (attempt 1) ===============
// Every TARGET cell gets distance 0; the wave spreads outward so each cell
// holds its distance (in cells) to the nearest target. The robot then simply
// steps to the open neighbour with the lowest number. Walls found on the way
// are added to the map and the flood is recomputed at the next cell.
//
// Targets:
//  Phase 1 (exit unknown): unvisited cells. The spec places the bridge exit at
//          a CORNER tile, so once the 4x4 extent is known, unvisited corners
//          are explored first.
//  Phase 2 (exit known, shortest path not yet proven): unresolved cells lying
//          on an optimistic shortest start->exit path, i.e. the only cells that
//          could still make the route shorter. Others are never visited.
const bool EXIT_AT_CORNER = true;   // spec: bridge-out is a corner tile of Section A
const uint8_t FLOOD_INF = 255;
const uint8_t MAX_CELL_SCANS = 2 * SCAN_RETRIES; // stop chasing unreadable edges
uint8_t floodDist[N_CELLS];
uint8_t floodQueue[N_CELLS];
bool floodTarget[N_CELLS];
// V58: confirmed-only flood (B proof and B route): an edge counts only when it
// is measured open AND both of its cells have been visited and scanned.
bool floodConfirmedOnly=false;

// Can the flood cross edge (r,c)->d? Unknown edges count as open (optimistic
// planning), except at the robot's own cell when robotStrict: the robot only
// drives through edges it has measured open.
bool floodPassable(int r,int c,uint8_t d,bool robotStrict){
  int nr=r+DR[d],nc=c+DC[d];
  if(!possibleCell(r,c)||!possibleCell(nr,nc)||isExitEdge(r,c,d))return false;
  uint8_t id=idAt(r,c),bit=dirBit(d);
  if(floodConfirmedOnly)
    return (grid[id].known&bit) && !(grid[id].wall&bit) && grid[id].visited && grid[idAt(nr,nc)].visited;
  if(grid[id].known&bit)return !(grid[id].wall&bit);
  bool touchesRobot=(r==rowPos&&c==colPos)||(nr==rowPos&&nc==colPos);
  return !(robotStrict&&touchesRobot);
}

// Multi-source flood fill from every cell with floodTarget[id]==true.
void floodFromTargets(bool robotStrict){
  memset(floodDist,FLOOD_INF,sizeof(floodDist));
  uint8_t head=0,tail=0;
  for(uint8_t id=0;id<N_CELLS;id++)
    if(floodTarget[id]){floodDist[id]=0;floodQueue[tail++]=id;}
  while(head<tail){
    uint8_t id=floodQueue[head++];
    int r=id/COLS,c=id%COLS;
    for(uint8_t d=0;d<4;d++){
      if(!floodPassable(r,c,d,robotStrict))continue;
      uint8_t n=idAt(r+DR[d],c+DC[d]);
      if(floodDist[n]!=FLOOD_INF)continue;
      floodDist[n]=floodDist[id]+1;
      floodQueue[tail++]=n;
    }
  }
}

// Single-source optimistic flood fill, copied into `out`.
void floodFromCell(uint8_t source,uint8_t (&out)[N_CELLS]){
  memset(floodTarget,0,sizeof(floodTarget));
  floodTarget[source]=true;
  floodFromTargets(false);
  memcpy(out,floodDist,sizeof(out));
}

// A cell still worth visiting: never scanned, or has an unmeasured edge.
bool cellUnresolved(uint8_t id){
  if(!grid[id].visited)return true;
  if(grid[id].scans>=MAX_CELL_SCANS)return false;
  int r=id/COLS,c=id%COLS;
  for(uint8_t d=0;d<4;d++){
    if(possibleCell(r+DR[d],c+DC[d]) && !isExitEdge(r,c,d) && !(grid[id].known&dirBit(d)))return true;
  }
  return false;
}

// Fill floodTarget[]; returns the number of targets.
uint8_t chooseFloodTargets(){
  memset(floodTarget,0,sizeof(floodTarget));
  const uint8_t robot=idAt(rowPos,colPos);
  uint8_t count=0;
  // A: goal = exit cell. B: goal = IR-confirmed full-white finish cell.
  const int gr=mazeB?goalRow:exitRow, gc=mazeB?goalCol:exitCol;
  if(gr<0){
    // Phase 1: corners first, once the 4x4 extent is fully known (A only).
    if(EXIT_AT_CORNER && !mazeB && maxRow-minRow==MAZE_SIZE-1 && maxCol-minCol==MAZE_SIZE-1){
      const int rows[2]={minRow,maxRow},cols[2]={minCol,maxCol};
      for(uint8_t i=0;i<2;i++)for(uint8_t j=0;j<2;j++){
        uint8_t id=idAt(rows[i],cols[j]);
        if(id!=robot && !grid[id].visited){floodTarget[id]=true;++count;}
      }
      if(count)return count;
    }
    for(uint8_t id=0;id<N_CELLS;id++){
      if(id!=robot && possibleCell(id/COLS,id%COLS) && !grid[id].visited){floodTarget[id]=true;++count;}
    }
    return count;
  }
  // Phase 2: cells on an optimistic shortest start->exit path.
  // V58: the exit-side distances stay in floodDist (saves 153 B of stack).
  uint8_t fromStart[N_CELLS];
  floodFromCell(idAt(START_ROW,START_COL),fromStart);
  memset(floodTarget,0,sizeof(floodTarget));
  floodTarget[idAt(gr,gc)]=true;floodFromTargets(false);
  const uint8_t *fromExit=floodDist;
  const uint8_t bound=fromExit[idAt(START_ROW,START_COL)];
  memset(floodTarget,0,sizeof(floodTarget));
  if(bound==FLOOD_INF)return 0;
  for(uint8_t id=0;id<N_CELLS;id++){
    if(id==robot || fromStart[id]==FLOOD_INF || fromExit[id]==FLOOD_INF)continue;
    if(fromStart[id]+fromExit[id]!=bound || !cellUnresolved(id))continue;
    floodTarget[id]=true;++count;
  }
  return count;
}

// Returns a direction (0..3), or -1 when flood fill has no move.
int floodFillDirection(uint8_t blocked){
  if(!exploring() || routeActive)return -1;
  if(mazeB && bGoalRoute){
    // V58: proven route to the B finish over confirmed edges only.
    memset(floodTarget,0,sizeof(floodTarget));
    floodTarget[idAt(goalRow,goalCol)]=true;
    floodConfirmedOnly=true;floodFromTargets(true);floodConfirmedOnly=false;
  }else{
    if(!chooseFloodTargets())return -1;
    floodFromTargets(true);
  }
  const uint8_t robot=idAt(rowPos,colPos);
  const uint8_t here=floodDist[robot];
  if(here==FLOOD_INF || here==0)return -1;
  // Tie-break (V57c left-hand rule): left, straight, right, back.
  const uint8_t order[4]={uint8_t((heading+3)&3),heading,uint8_t((heading+1)&3),uint8_t((heading+2)&3)};
  int best=-1;uint8_t bestDist=here;
  for(uint8_t k=0;k<4;k++){
    uint8_t d=order[k];
    if((blocked&dirBit(d)) || (rejectedTurns[robot][heading]&dirBit(d)))continue;
    if(!isOpen(rowPos,colPos,d))continue;
    uint8_t n=idAt(int(rowPos)+DR[d],int(colPos)+DC[d]);
    if(floodDist[n]<bestDist){bestDist=floodDist[n];best=d;}
  }
  if(best>=0){
    Serial.print((mazeB&&bGoalRoute)?F("FLOOD 9x9 finish"):(mazeB?goalRow:exitRow)<0?F("FLOOD explore"):F("FLOOD prove"));
    Serial.print(F(" dist="));Serial.print(here);
    Serial.print(F(" -> "));Serial.println(DIR_LABEL[best]);
  }
  return best;
}

// V58: B start->finish distance, confirmed edges only or optimistic (unknown = open).
// Leaves the distances to the finish in floodDist.
uint8_t floodDistanceB(bool confirmed){
  memset(floodTarget,0,sizeof(floodTarget));
  floodTarget[idAt(goalRow,goalCol)]=true;
  floodConfirmedOnly=confirmed;floodFromTargets(false);floodConfirmedOnly=false;
  return floodDist[idAt(START_ROW,START_COL)];
}
// V58: B is proven when the confirmed shortest start->finish route is as short as
// the optimistic one (no unknown edge could shorten it), or when no cell that
// could shorten it is left to visit. Prints the route as compass letters.
bool provenShortestB(){
  if(goalRow<0)return false;
  const bool noTargets=chooseFloodTargets()==0;
  const uint8_t lo=floodDistanceB(false);
  const uint8_t hi=floodDistanceB(true); // floodDist now holds confirmed distances
  if(hi==FLOOD_INF || (hi!=lo && !noTargets))return false;
  bShortest=hi;
  Serial.print(hi==lo?F("9x9 SHORTEST PROVEN: "):F("9x9 BEST CONFIRMED (no cells left to check): "));
  Serial.print(hi);Serial.print(F(" cells; optimistic="));Serial.print(lo);Serial.print(F("; route="));
  int r=START_ROW,c=START_COL;
  for(uint8_t step=0;step<hi;step++){
    for(uint8_t d=0;d<4;d++){
      floodConfirmedOnly=true;const bool ok=floodPassable(r,c,d,false);floodConfirmedOnly=false;
      if(ok && floodDist[idAt(r+DR[d],c+DC[d])]==floodDist[idAt(r,c)]-1){Serial.print(DIR_LABEL[d]);r+=DR[d];c+=DC[d];break;}
    }
  }
  Serial.println();
  return true;
}

int selectNextDirection(uint8_t blockedFirst){
  uint8_t mask=blockedFirst | (uint8_t)(~liveOpenMask & 0x0f);
  int d=floodFillDirection(mask);
  if(d>=0)return d;
  // Fallback (unreadable edges, rejected turns): original nearest-unvisited BFS.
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

// V57g: slew-limit the forward base PWM so speed glides between levels.
// A stationary pause (>100 ms without a command) restarts from <= START_PWM.
struct SpeedRamp { float value; unsigned long last,holdUntil; };
int rampBasePWM(SpeedRamp &s,int target,bool immediate){
  const unsigned long now=millis();
  if(s.value<=0.0f || now-s.last>100UL){
    s.value=float(min(target,START_PWM));s.last=now;s.holdUntil=now;return int(s.value);
  }
  const float dt=float(now-s.last)*0.001f;s.last=now;
  if(target<s.value){
    s.holdUntil=now+SPEED_UP_HOLD_MS;
    s.value=immediate?float(target):max(float(target),s.value-SPEED_RAMP_DOWN_PWM_S*dt);
  }else if(now>=s.holdUntil){
    s.value=min(float(target),s.value+SPEED_RAMP_UP_PWM_S*dt);
  }
  return int(roundf(s.value));
}
// Preserve all original slow zones and recovery speeds. Boost only when
// both raw and filtered side readings and the forward reading support it.
int travelBasePWM(bool startupSlow, bool arrivalSlow, bool recovering,
                  bool sideSlow, float front, float left, float right,
                  float leftFiltered, float rightFiltered, float centerError,
                  float yawError,bool fastExplore){
  // V57g: the old front<10 cm step to 55 PWM is replaced by the distance curve in driveDistanceCm().
  if(startupSlow || arrivalSlow || recovering)
    return SIDE_RECOVER_PWM;
  bool stable=front>SPEED_MIN_FRONT_CM && left>=SPEED_MIN_SIDE_CM &&
              right>=SPEED_MIN_SIDE_CM && leftFiltered>=SPEED_MIN_SIDE_CM &&
              rightFiltered>=SPEED_MIN_SIDE_CM &&
              fabs(centerError)<=SPEED_MAX_CENTER_ERROR_CM &&
              fabs(sideCorrection(left,right).errorCm)<=SPEED_MAX_CENTER_ERROR_CM &&
              fabs(yawError)<=SPEED_MAX_YAW_ERROR_DEG;
  if(fastExplore){
    if(stable)return sideSlow?EXPLORE_CENTERED_PWM:EXPLORE_CRUISE_PWM;
    return sideSlow?SIDE_RECOVER_PWM:EXPLORE_NAV_PWM;
  }
  int boost=runAttempt==3?9:runAttempt==2?7:0;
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
  const bool lw=left>0 && left<SIDE_FOLLOW_CM;
  const bool rw=right>0 && right<SIDE_FOLLOW_CM;
  float l=perpendicularSideGap(left,true,yawError);
  float r=perpendicularSideGap(right,false,yawError);
  float horizon=min(FORWARD_LOOKAHEAD_CM,max(0.0f,remaining));
  float lateral=horizon*sinf(constrain(yawError,-15.0f,15.0f)*0.01745329252f);
  // Keep the more conservative of the raw ray and the corrected prediction.
  float pl=lw?min(left,l+min(0.0f,lateral)):left;
  float pr=rw?min(right,r-max(0.0f,lateral)):right;
  SideCorrection sc=sideCorrection(leftFiltered,rightFiltered,yawError);
  float bias=sc.yawBias;
  const bool dangerL=lw && pl<FORWARD_CAUTION_CM;
  const bool dangerR=rw && pr<FORWARD_CAUTION_CM;
  int8_t away=0;
  if(dangerL && !dangerR)away=1;
  if(dangerR && !dangerL)away=-1;
  if(away!=0){
    float gap=away>0?pl:pr;
    // Zero at the caution boundary: no old 4-degree step on entry.
    float demand=constrain(5.5f*(FORWARD_CAUTION_CM-gap),0.0f,FORWARD_MAX_AWAY_YAW_DEG);
    bias=away>0?max(bias,demand):min(bias,-demand);
  }else if(dangerL && dangerR){
    // Narrow corridor: steer towards equal clearance, not away from both.
    bias=constrain(bias,-WALL_DUAL_CAUTION_CAP_DEG,WALL_DUAL_CAUTION_CAP_DEG);
  }else{
    // Gradually return to grid yaw near the centre, only when not in danger.
    float blend=constrain(remaining/WALL_ARRIVAL_BLEND_CM,0.0f,1.0f);
    if(front>0 && front<10.0f)blend=min(blend,0.6f);
    bias*=blend;
  }
  if(lw && !rw){
    // One wall: steer away freely; steer toward it only gently and only on a
    // stable reading, so a doorway edge is never chased. (+ = right = away from left)
    const bool stable=leftFiltered>0 && fabs(left-leftFiltered)<=SINGLE_WALL_STABLE_CM;
    bias=constrain(bias,stable?-SINGLE_WALL_TOWARD_DEG:0.0f,l<FORWARD_URGENT_CM?6.0f:WALL_OPENING_CAP_DEG);
  }else if(rw && !lw){
    const bool stable=rightFiltered>0 && fabs(right-rightFiltered)<=SINGLE_WALL_STABLE_CM;
    bias=constrain(bias,r<FORWARD_URGENT_CM?-6.0f:-WALL_OPENING_CAP_DEG,stable?SINGLE_WALL_TOWARD_DEG:0.0f);
  }else if(!lw && !rw)bias=0.0f;
  return {bias,pl,pr,away,dangerL||dangerR};
}
// Slew the ordinary heading target, not raw protection or urgent avoidance.
// Reset after a recheck/pause so stale steering is not replayed.
struct WallBiasState { float value; unsigned long last; bool valid; };
float smoothWallBias(WallBiasState &s,float requested,bool caution,bool wallVisible){
  unsigned long now=millis();
  if(!wallVisible){s={0.0f,now,true};return 0.0f;}
  if(!s.valid || now-s.last>250UL){s={0.0f,now,true};}
  float step=(caution?WALL_CAUTION_SLEW_DEG_S:WALL_BIAS_SLEW_DEG_S)*float(now-s.last)*0.001f;
  // A fresh caution request must be able to override a stale opposite bias.
  if(caution && requested*s.value<0.0f)s.value=0.0f;
  if(caution && fabs(requested)>fabs(s.value))s.value=requested;
  else s.value+=constrain(requested-s.value,-step,step);
  s.last=now;
  return s.value;
}
float forwardAwayTrim(float trim,const ForwardWallControl &w,float yawError){
  // Only reinforce an urgent command if still pointing towards the wall
  // (or essentially parallel), rather than fighting gyro braking on an away yaw.
  if(w.away>0 && w.predictedLeft<FORWARD_URGENT_CM && yawError<=0.5f){
    float floor=constrain(5.0f*(FORWARD_URGENT_CM-w.predictedLeft),0.0f,FORWARD_MIN_AWAY_TRIM);
    trim=max(trim,floor);
  }
  if(w.away<0 && w.predictedRight<FORWARD_URGENT_CM && yawError>=-0.5f){
    float floor=constrain(5.0f*(FORWARD_URGENT_CM-w.predictedRight),0.0f,FORWARD_MIN_AWAY_TRIM);
    trim=min(trim,-floor);
  }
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
    // Separate wheel and chassis envelopes: the full wheel width applies only
    // at the axle, not at the rear corners. Protrusions assumed within body width.
    float wheelExtent=half*cosf(t)+WHEEL_DIAMETER_CM*0.5f*fabs(lateral);
    float bodyExtent=CHASSIS_WIDTH_CM*0.5f*cosf(t)+max(CLOSE_BODY_FORWARD_CM*(left?-lateral:lateral),
                                  CLOSE_BODY_REAR_CM*(left?lateral:-lateral));
    float extent=max(wheelExtent,bodyExtent);
    float toward=max(0.0f,left?-lateral:lateral);
    float clear= axle-extent-CLOSE_TRAVEL_RESERVE_CM*toward;
    worst=min(worst,clear);
  }
  return worst;
}
bool closePlan(float l,float r,float yaw0,float &target){
  if(l<=0 || r<=0 || l>=250 || r>=250)return false;
  // Only a unilateral close wall with room on the opposite side permits a pulse.
  bool left=l<CLOSE_RELEASE_CM && r>=CLOSE_MIN_OPPOSITE_CM;
  bool right=r<CLOSE_RELEASE_CM && l>=CLOSE_MIN_OPPOSITE_CM;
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
  Serial.println(F("AUTO CLOSE RECOVERY: measured geometry; bounded slow forward correction"));
  if(cellMoveActive)closeRecoveryUsed=true; // V59c: re-centre in the next cell
  unsigned long begin=millis();
  uint32_t L,R;takeTicks(L,R);
  float beginProgress=((L-L0)/LEFT_TICKS_PER_CM+(R-R0)/RIGHT_TICKS_PER_CM)*0.5f;
  uint8_t idle=0,clearPairs=0;
  float front=-1.0f;
  // V58b: instead of stopping in the cell, finish it slowly with a 2.0 cm side floor.
  auto fallback=[&](const __FlashStringHelper *why)->bool{
    const float y=yawDeg-targetYaw;
    const bool sidesOK=(l<=0||l>=CLOSE_BYPASS_MIN_CM) && (r<=0||r>=CLOSE_BYPASS_MIN_CM);
    if(!cellMoveActive || !sidesOK || fabs(y)>10.0f || front<FRONT_SAFE_GAP_CM+1.0f || front>=250.0f){
      Serial.print(F("CLOSE RECOVERY STOP: "));Serial.println(why);return false;
    }
    closeBypass=true;
    Serial.print(F("CLOSE RECOVERY FALLBACK ("));Serial.print(why);
    Serial.println(F("): finish this cell slowly, steer away, side floor 2.0 cm"));
    return true;
  };
  while(millis()-begin<CLOSE_MAX_MS){
    if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    delay(60);updateGyro();
    front=filteredPing(FRONT_TRIG,FRONT_ECHO);
    l=filteredPing(LEFT_TRIG,LEFT_ECHO);r=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
    updateGyro();if(serialAbort()||!gyroGood)return false;
    Serial.print(F("CLOSE RECOVERY F/L/R="));Serial.print(front);Serial.print('/');Serial.print(l);Serial.print('/');Serial.println(r);
    if(l>=CLOSE_RELEASE_CM && r>=CLOSE_RELEASE_CM && l<250.0f && r<250.0f){
      if(++clearPairs>=CLOSE_CONFIRM_PAIRS){
        Serial.println(F("CLOSE RECOVERY OK: resume continuous wall centring"));return true;
      }
      continue; // stationary confirmation; no pulse on an already clear gap
    }
    clearPairs=0;
    takeTicks(L,R);
    float dl=(L-L0)/LEFT_TICKS_PER_CM,dr=(R-R0)/RIGHT_TICKS_PER_CM;
    float progress=(dl+dr)*0.5f;
    if(front<8.0f || front>=250.0f || fabs(dl-dr)>3.0f){
      Serial.println(F("CLOSE RECOVERY STOP: insufficient front or encoder mismatch"));return false;
    }
    if(cm-progress<CLOSE_TRAVEL_RESERVE_CM+0.5f ||
       progress-beginProgress+CLOSE_TRAVEL_RESERVE_CM>CLOSE_MAX_TRAVEL_CM)return fallback(F("travel budget"));
    float y0=yawDeg-targetYaw,goal=0;
    if(!closePlan(l,r,y0,goal)){
      Serial.print(F("CLOSE RECOVERY: no clearance-checked forward arc; L/R/yaw="));
      Serial.print(l);Serial.print('/');Serial.print(r);Serial.print('/');Serial.println(y0);
      return fallback(F("no arc"));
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
      if(y<low || y>high || (pl+pr)*0.5f>=CLOSE_PULSE_CM ||
         max(pl,pr)>=CLOSE_PULSE_CM+0.1f)break;
      float trim=constrain(HEADING_KP*(goal-y),-float(CLOSE_TRIM_MAX),float(CLOSE_TRIM_MAX));
      int t=(int)roundf(trim);
      drive(CLOSE_BASE_PWM+t,CLOSE_BASE_PWM-t);
      delay(4);
    }
    haltMotors();delay(60);updateGyro();if(!gyroGood||serialAbort())return false;
    takeTicks(L,R);
    float stepL=(L-pL)/LEFT_TICKS_PER_CM,stepR=(R-pR)/RIGHT_TICKS_PER_CM;
    float yAfter=yawDeg-targetYaw;
    if(max(stepL,stepR)>CLOSE_TRAVEL_RESERVE_CM || yAfter<min(y0,goal)-CLOSE_YAW_RESERVE_DEG || yAfter>max(y0,goal)+CLOSE_YAW_RESERVE_DEG){
      Serial.println(F("CLOSE RECOVERY STOP: pulse overshoot exceeds provisional envelope"));return false;
    }
    if(stopAtFinalWhite())return false;
    if(stepL<0.04f || stepR<0.04f){
      if(++idle>=3){Serial.println(F("CLOSE RECOVERY STOP: motor/encoder pulse stall"));return false;}
    }else idle=0;
  }
  return fallback(F("time budget"));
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
  bool openSide;
};
bool internalForwardOpening(){
  return markerForward && !exitProbe && !boundaryProbe &&
         !isExitEdge(rowPos,colPos,heading) && isOpen(rowPos,colPos,heading) &&
         possibleCell(int(rowPos)+DR[heading],int(colPos)+DC[heading]);
}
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
  if(internalForwardOpening() && updateOpeningRecovery(w,l,r)){
    if(!retry.openSide)Serial.println(F("OPEN SIDE: continue confirmed cell; gyro + visible wall"));
    retry.openSide=true;
    retry.missing=0; // legacy single-wall distance/yaw gates are not used
    return true;
  }
  retry.openSide=false;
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
  uint8_t oneGood=0,hardPairs=0;int8_t lastMissing=0;
  for(uint8_t k=0;k<15;++k){
    delay(US_PING_GAP_MS);updateGyro();if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    l=singlePing(LEFT_TRIG,LEFT_ECHO);updateGyro();
    delay(US_PING_GAP_MS);updateGyro();if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    r=singlePing(RIGHT_TRIG,RIGHT_ECHO);updateGyro();
    if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    Serial.print(F("WALL RECHECK L/R="));Serial.print(l);Serial.print('/');Serial.println(r);
    uint32_t L,R;takeTicks(L,R);
    float p=((L-L0)/LEFT_TICKS_PER_CM+(R-R0)/RIGHT_TICKS_PER_CM)*0.5f;
    rememberValidSidePair(retry,l,r,p);
    if(internalForwardOpening() && updateOpeningRecovery(w,l,r)){
      retry.missing=0;retry.openSide=true;
      Serial.println(F("OPEN SIDE RECOVERED: continue remaining cell distance"));return true;
    }
    if(wallIssue(w,l,r)==WALL_HARD && l>0 && r>0 && l<250.0f && r<250.0f){
      if(++hardPairs>=2){
        retry.missing=0;
        if(!recoverCloseForward(l,r,targetYaw,cm,L0,R0))return false;
        takeTicks(L,R);
        float after=((L-L0)/LEFT_TICKS_PER_CM+(R-R0)/RIGHT_TICKS_PER_CM)*0.5f;
        rememberValidSidePair(retry,l,r,after);
        retry.lastProgress=after;
        w.rechecks=0;
        return updateWallRecovery(w,l,r);
      }
    }else hardPairs=0;
    missing=(l<=0 && r>0)?-1:(r<=0 && l>0)?1:0;
    int8_t candidate=0;
    if(l>=SIDE_SAFE_GAP_CM && r>=SIDE_SAFE_GAP_CM && l<250 && r<250)candidate=2;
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
  bool allMissing=false;
  bool ok=recheckCompFront(front,allMissing);
  if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
  return ok;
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
// Independent longitudinal re-localization for a single internal cell.
// The initial range must already identify a wall near the far end of the
// target tile. Two stable final readings must confirm the same wall and
// its observed displacement; encoder evidence alone cannot grant arrival.
const float WALL_ANCHOR_MAX_SHORT_CM=7.0f;
const float WALL_ANCHOR_START_TOL_CM=2.5f;
const float WALL_ANCHOR_TRAVEL_TOL_CM=2.5f;
const float WALL_ANCHOR_YAW_DEG=5.0f;
const float WALL_ANCHOR_RESIDUAL_CM=1.5f;
bool wallAnchorArrival(float target,float dl,float dr,float yawError,float residual,
                       float startFront,float first,float second,float &offset){
  const float remaining=target-(dl+dr)*0.5f;
  if(!(target>=CELL_CM-START_MAX_OFFSET_CM && target<=CELL_CM+START_MAX_OFFSET_CM &&
       remaining>MAX_EARLY_ARRIVAL_CM && remaining<=WALL_ANCHOR_MAX_SHORT_CM &&
       dl>=target-WALL_ANCHOR_MAX_SHORT_CM && dr>=target-WALL_ANCHOR_MAX_SHORT_CM &&
       dl<=target+ARRIVAL_TOL_CM && dr<=target+ARRIVAL_TOL_CM &&
       fabs(yawError)<=WALL_ANCHOR_YAW_DEG && fabs(residual)<=WALL_ANCHOR_RESIDUAL_CM &&
       startFront>0 && fabs(startFront-(target+FRONT_CENTER_WALL_CM))<=WALL_ANCHOR_START_TOL_CM &&
       first>=2.0f && first<=FRONT_SAFE_GAP_CM+0.8f &&
       second>=2.0f && second<=FRONT_SAFE_GAP_CM+0.8f && fabs(first-second)<=0.6f))return false;
  const float finalFront=(first+second)*0.5f;
  if(fabs((startFront-finalFront)-target)>WALL_ANCHOR_TRAVEL_TOL_CM)return false;
  offset=FRONT_CENTER_WALL_CM-finalFront;
  return fabs(offset)<=START_MAX_OFFSET_CM;
}
bool wallAnchorMapOK(){
  if(!markerForward || rollingCells!=1 || exitProbe || boundaryProbe || exitInterruptedMove ||
     !isOpen(rowPos,colPos,heading) || isExitEdge(rowPos,colPos,heading))return false;
  const int nr=int(rowPos)+DR[heading],nc=int(colPos)+DC[heading];
  if(!possibleCell(nr,nc) || isExitEdge(nr,nc,heading))return false;
  const uint8_t id=idAt(nr,nc),bit=dirBit(heading);
  return !(observedOpen[id]&bit) && !((grid[id].known&bit) && !(grid[id].wall&bit)) && !markerSeen[id];
}
// 0=unresolved, 1=confirmed arrival, 2=front cleared (caller must recheck sides).
uint8_t retryCellArrival(float target,float targetYaw,float startYaw,uint32_t l0,uint32_t r0,float &front,float startFront){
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
      if(markerForward && !exitProbe && !boundaryProbe && isOpen(rowPos,colPos,heading) &&
         recoveredCellArrival(target,dl,dr,yaw,residual,previousClose,front,offset)){
        cellOffsetCm=offset;
        Serial.print(F("ARRIVAL RECOVERED: encoder offset cm="));Serial.println(offset,2);
        return 1;
      }
      // Recover the physical pose, not the missing encoder distance. Never
      // issue forward PWM into a close wall. Confirm both side gaps and
      // recheck the settled encoder/gyro pose before committing the arrival.
      if(wallAnchorMapOK() && wallAnchorArrival(target,dl,dr,yaw,residual,startFront,previousClose,front,offset)){
        const float settledFront=front;
        float left=filteredPing(LEFT_TRIG,LEFT_ECHO);
        float right=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
        front=filteredPing(FRONT_TRIG,FRONT_ECHO);
        updateGyro();
        if(serialAbort()||!gyroGood||stopAtFinalWhite())return 0;
        takeTicks(l,r);dl=(l-l0)/LEFT_TICKS_PER_CM;dr=(r-r0)/RIGHT_TICKS_PER_CM;
        if(wallAnchorMapOK() && left>=SIDE_SAFE_GAP_CM && left<250.0f &&
           right>=SIDE_SAFE_GAP_CM && right<250.0f &&
           wallAnchorArrival(target,dl,dr,targetYaw-yawDeg,encoderResidual(dl,dr,1,yawDeg-startYaw),
                             startFront,settledFront,front,offset)){
          cellOffsetCm=offset;
          Serial.print(F("ARRIVAL WALL ANCHOR RECOVERED: encoder short cm="));Serial.print(target-(dl+dr)*0.5f,2);
          Serial.print(F(" corrected offset cm="));Serial.println(cellOffsetCm,2);
          Serial.println(F("Continue BFS with wall-referenced pose; no forward motion into wall"));
          return 1;
        }
        Serial.println(F("ARRIVAL WALL ANCHOR: independent confirmation failed"));
      }
      previousClose=(front>1.0f && front<=FRONT_SAFE_GAP_CM+1.0f)?front:-1.0f;
    }
  }
  return 0;
}

// A marker-confirmed near-centre arrival may end the current forward move
// without another motor command. It cannot accept a mid-cell obstruction.
bool markedArrivalPosition(float target,float dl,float dr,float yaw,float residual,float &offset){
  float mean=(dl+dr)*0.5f;
  if(target<CELL_CM-START_MAX_OFFSET_CM || target>CELL_CM+START_MAX_OFFSET_CM ||
     dl<target-3.0f || dr<target-3.0f || mean<target-2.0f || mean>target+0.8f ||
     fabs(yaw)>6.0f || fabs(residual)>2.0f)return false;
  offset=mean-target;return true;
}
bool acceptMarkedArrival(float target,uint32_t L0,uint32_t R0,float targetYaw,float startYaw){
  if(failed||!gyroGood||!markerForward||exitProbe||boundaryProbe||exitInterruptedMove)return false;
  int r=int(rowPos)+DR[heading],c=int(colPos)+DC[heading];
  if(!possibleCell(r,c)||movingMarkerCell!=idAt(r,c))return false;
  haltMotors();delay(60);updateGyro();if(!gyroGood||serialAbort())return false;
  uint32_t l,rTicks;takeTicks(l,rTicks);
  float dl=(l-L0)/LEFT_TICKS_PER_CM,dr=(rTicks-R0)/RIGHT_TICKS_PER_CM,off=0;
  if(!markedArrivalPosition(target,dl,dr,yawDeg-targetYaw,encoderResidual(dl,dr,1,yawDeg-startYaw),off))return false;
  cellOffsetCm=off;
  Serial.print(F("MARKER CELL NEAR-CENTRE ARRIVAL: offset cm="));Serial.println(off);
  return true;
}

// V33: a single-wall budget expiring near the centre is not itself a
// failed cell move. First settle and corroborate the encoder position with
// fresh front and visible-side readings. Never drive farther into a wall.
// A known outward-open edge is NOT eligible for wall-based arrival.
bool singleWallArrivalEvidence(float target,float dl,float dr,float yaw,float residual,
                               float front1,float front2,float visible1,float visible2,float &offset){
  if(visible1<SINGLE_SIDE_MIN_CM || visible2<SINGLE_SIDE_MIN_CM ||
     visible1>=SIDE_FOLLOW_CM || visible2>=SIDE_FOLLOW_CM ||
     fabs(visible1-visible2)>1.5f)return false;
  return recoveredCellArrival(target,dl,dr,yaw,residual,front1,front2,offset);
}
bool recoverSingleWallArrival(float target,uint32_t L0,uint32_t R0,float targetYaw,float startYaw,int8_t missing){
  haltMotors();
  if(rollingCells>1||failed||!gyroGood||!markerForward||exitProbe||boundaryProbe||exitInterruptedMove||
     !isOpen(rowPos,colPos,heading))return false;
  int nr=int(rowPos)+DR[heading],nc=int(colPos)+DC[heading];
  if(!possibleCell(nr,nc))return false;
  // Fresh marker confirmation uses the existing marker-specific position rule,
  // not a front-wall requirement. Never reinterpret an exit as a wall.
  if(acceptMarkedArrival(target,L0,R0,targetYaw,startYaw))return true;
  if(failed||!gyroGood||exitInterruptedMove||physicalOpen(nr,nc,heading)||
     markerSeen[idAt(nr,nc)])return false;
  uint32_t l,r;takeTicks(l,r);
  float dl=(l-L0)/LEFT_TICKS_PER_CM,dr=(r-R0)/RIGHT_TICKS_PER_CM;
  if(target-(dl+dr)*0.5f>MAX_EARLY_ARRIVAL_CM+0.5f)return false;
  Serial.println(F("SINGLE WALL ARRIVAL: settle and verify near centre"));
  float previousFront=-1,previousSide=-1;
  for(uint8_t k=0;k<4;k++){
    delay(60);updateGyro();if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
    float f=filteredPing(FRONT_TRIG,FRONT_ECHO);
    delay(60);updateGyro();if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
    float a=filteredPing(LEFT_TRIG,LEFT_ECHO);
    delay(60);updateGyro();if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
    float b=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
    updateGyro();if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
    if(markerSeen[idAt(nr,nc)])return acceptMarkedArrival(target,L0,R0,targetYaw,startYaw);
    if((a>0&&a<SIDE_SAFE_GAP_CM)||(b>0&&b<SIDE_SAFE_GAP_CM))return false;
    float visible=missing<0?b:missing>0?a:(a>0&&a<SIDE_FOLLOW_CM?a:b);
    takeTicks(l,r);dl=(l-L0)/LEFT_TICKS_PER_CM;dr=(r-R0)/RIGHT_TICKS_PER_CM;
    float offset=0;
    if(singleWallArrivalEvidence(target,dl,dr,yawDeg-targetYaw,
           encoderResidual(dl,dr,1,yawDeg-startYaw),previousFront,f,previousSide,visible,offset)){
      cellOffsetCm=offset;
      Serial.print(F("SINGLE WALL ARRIVAL ACCEPTED: encoder offset cm="));Serial.println(offset,2);
      return true;
    }
    previousFront=f;previousSide=visible;
  }
  return false;
}

// =============== MOVEMENT: target chassis-at-tile-center ===============
// Nominal target cm still refers to chassis centre, so all V42 recovery and
// IR association retain the original coordinate convention. Only the commanded
// endpoint changes. No unmeasured position is forced to the nominal centre.
bool finishEncoderArrival(float nominalTarget,float plannedOffset,uint32_t l0,uint32_t r0,
                          float targetYaw,float startYaw){
  haltMotors();
  if(plannedOffset==0.0f){cellOffsetCm=0.0f;return true;} // original normal arrival
  delay(60);updateGyro();
  if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
  uint32_t l,r;takeTicks(l,r);
  float dl=(l-l0)/LEFT_TICKS_PER_CM,dr=(r-r0)/RIGHT_TICKS_PER_CM;
  float actual=(dl+dr)*0.5f-nominalTarget;
  float residual=encoderResidual(dl,dr,1,yawDeg-startYaw);
  if(fabs(actual-plannedOffset)>1.0f || fabs(yawDeg-targetYaw)>7.0f ||
     fabs(residual)>2.0f){
    // The encoder target was reached. Keep the measured offset and let
    // the next scan/motion controller use it; do not abort on this soft check.
    Serial.print(F("AXLE ARRIVAL WARNING: continue; offset/planned/yaw/residual="));
    Serial.print(actual,2);Serial.print('/');Serial.print(plannedOffset,2);
    Serial.print('/');Serial.print(yawDeg-targetYaw,2);Serial.print('/');
    Serial.println(residual,2);
  }
  cellOffsetCm=actual;
  Serial.print(F("AXLE ARRIVAL: encoder offset cm="));Serial.print(cellOffsetCm,2);
  Serial.print(F(" pre-turn correction cm="));Serial.println(preTurnShiftCm(),2);
  return true;
}
// Record two recent clear poses, so a short retreat remains inside the
// previously driven portion of the SAME move. Not a general rear sensor.
struct ReverseAnchor { bool valid; float progress,yaw; };
enum ReverseResult : uint8_t { REVERSE_SKIPPED, REVERSE_OK, REVERSE_FAILED };

bool reverseSideClear(float l,float r){
  return l>=SIDE_SAFE_GAP_CM && r>=SIDE_SAFE_GAP_CM && l<250.0f && r<250.0f;
}

ReverseResult reverseFaultAdjust(uint32_t &l0,uint32_t &r0,float targetYaw,float startYaw,
                                const ReverseAnchor &a,const ReverseAnchor &b,
                                float &front,float &left,float &right,uint8_t &attempts){
  haltMotors();
  if(attempts>=FAULT_REVERSE_LIMIT || !internalForwardOpening() || rollingCells!=1 ||
     finalCellProbe || exitInterruptedMove || movingMarkerCell!=255 ||
     (int(rowPos)+DR[heading]==exitRow && int(colPos)+DC[heading]==exitCol))return REVERSE_SKIPPED;
  delay(RECOVERY_SETTLE_MS);updateGyro();
  if(!gyroGood||serialAbort()||stopAtFinalWhite())return REVERSE_FAILED;
  uint32_t L,R;takeTicks(L,R);
  float dl=(L-l0)/LEFT_TICKS_PER_CM,dr=(R-r0)/RIGHT_TICKS_PER_CM;
  float progress=(dl+dr)*0.5f;
  const float yaw=yawDeg-targetYaw;
  if(min(dl,dr)<FAULT_REVERSE_MAX_CM+0.5f || fabs(yaw)>FAULT_REVERSE_YAW_DEG ||
     fabs(encoderResidual(dl,dr,1,yawDeg-startYaw))>1.0f)return REVERSE_SKIPPED;
  bool recent=false;
  const ReverseAnchor anchors[]={a,b};
  for(uint8_t i=0;i<2;i++){
    const ReverseAnchor &q=anchors[i];
    if(q.valid && progress-q.progress>=FAULT_REVERSE_MAX_CM && progress-q.progress<=4.5f &&
       fabs(q.yaw-yawDeg)<=2.0f)recent=true;
  }
  if(!recent)return REVERSE_SKIPPED;
  left=filteredPing(LEFT_TRIG,LEFT_ECHO);right=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
  if(!gyroGood||serialAbort()||stopAtFinalWhite())return REVERSE_FAILED;
  // Do not authorize a blind reverse from missing side echoes or an actual
  // hard side obstruction. Both local wall gaps and the mapped sweep must fit.
  if(movingMarkerCell!=255 || !reverseSideClear(left,right))return REVERSE_SKIPPED;
  const float actualYaw=yawDeg-targetYaw;
  if(fabs(actualYaw)>FAULT_REVERSE_YAW_DEG || fabs(actualYaw-yaw)>1.0f)return REVERSE_SKIPPED;
  // Only use a straight, two-wall corridor to infer lateral position.
  const float corridorGap=CELL_CM-WALL_THICK_CM-WHEEL_OUTER_WIDTH_CM+
                           CLOSE_LEFT_SENSOR_INBOARD_CM+CLOSE_RIGHT_SENSOR_INBOARD_CM;
  if(left>=SIDE_FOLLOW_CM || right>=SIDE_FOLLOW_CM || fabs(left+right-corridorGap)>2.0f)return REVERSE_SKIPPED;
  float lateral=(left-right)*0.5f*cosf(radiansLocal(actualYaw))-
                CLOSE_LEFT_SENSOR_FORWARD_CM*sinf(radiansLocal(actualYaw));
  buildTurnWalls();
  const float gridAngle=heading*90.0f, t=radiansLocal(gridAngle), u=radiansLocal(gridAngle+actualYaw);
  const float along=markerOffset+AXLE_OFFSET_CM+progress;
  Pose p={cellX()+along*sinf(t)+lateral*cosf(t),cellY()-along*cosf(t)+lateral*sinf(t),gridAngle+actualYaw};
  Pose q={p.x-FAULT_REVERSE_MAX_CM*sinf(u),p.y+FAULT_REVERSE_MAX_CM*cosf(u),p.a};
  if(!sweepClear(p,q))return REVERSE_SKIPPED;
  if(closeClearance(left,true,actualYaw,actualYaw)<CLOSE_BODY_MARGIN_CM ||
     closeClearance(right,false,actualYaw,actualYaw)<CLOSE_BODY_MARGIN_CM)return REVERSE_SKIPPED;
  // A-only encoder counts are unsigned even in reverse. Record reverse counts
  // in isolation, including coast, then subtract them from net forward travel.
  uint32_t rl,rr;takeTicks(rl,rr);
  if(rl!=L || rr!=R)return REVERSE_SKIPPED; // still coasting or pushed during scan
  ++attempts;
  Serial.print(F("FAULT REVERSE BEGIN cm="));Serial.println(FAULT_REVERSE_CM,2);
  const float reverseYaw=yawDeg;
  unsigned long begin=millis(),lastPing=begin;
  bool reached=false,bad=false;
  uint8_t side=0;
  while(millis()-begin<FAULT_REVERSE_TIMEOUT_MS){
    if(serialAbort()){bad=true;break;}
    updateGyro();if(!gyroGood){bad=true;break;}
    takeTicks(L,R);
    float bl=(L-rl)/LEFT_TICKS_PER_CM,br=(R-rr)/RIGHT_TICKS_PER_CM;
    if(fabs(yawDeg-reverseYaw)>2.0f || fabs(bl-br)>0.4f || max(bl,br)>FAULT_REVERSE_MAX_CM){bad=true;break;}
    if((bl+br)*0.5f>=FAULT_REVERSE_CM){reached=true;break;}
    if(millis()-lastPing>=US_SLOT_MS){
      float gap=side?singlePing(RIGHT_TRIG,RIGHT_ECHO):singlePing(LEFT_TRIG,LEFT_ECHO);
      if(gap<SIDE_SAFE_GAP_CM || gap>=250.0f){bad=true;break;}
      if(side)right=gap;else left=gap;
      side^=1;lastPing=millis();
    }
    // Equal reverse PWM, with a small gyro correction to retrace the heading.
    int trim=constrain((int)roundf(HEADING_KP*(reverseYaw-yawDeg)),-4,4);
    drive(-FAULT_REVERSE_PWM+trim,-FAULT_REVERSE_PWM-trim);
    delay(4);
  }
  haltMotors();delay(60);updateGyro();takeTicks(L,R);
  const uint32_t revL=L-rl,revR=R-rr;
  const float backL=revL/LEFT_TICKS_PER_CM,backR=revR/RIGHT_TICKS_PER_CM;
  // Current raw counts include +reverse; moving the origin by twice the
  // reverse count yields forward minus reverse, also for IR association.
  l0+=2UL*revL;r0+=2UL*revR;markerL0=l0;markerR0=r0;
  Serial.print(F("FAULT REVERSE actual L/R cm="));Serial.print(backL,2);Serial.print('/');Serial.println(backR,2);
  if(bad||!reached||!gyroGood||serialAbort()||max(backL,backR)>FAULT_REVERSE_MAX_CM ||
     fabs(backL-backR)>0.4f||fabs(yawDeg-reverseYaw)>2.0f)return REVERSE_FAILED;
  if(stopAtFinalWhite())return REVERSE_FAILED;
  front=filteredPing(FRONT_TRIG,FRONT_ECHO);
  left=filteredPing(LEFT_TRIG,LEFT_ECHO);right=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
  if(!gyroGood||serialAbort()||stopAtFinalWhite()||!reverseSideClear(left,right))return REVERSE_FAILED;
  Serial.print(F("FAULT REVERSE RECHECK F/L/R="));Serial.print(front);Serial.print('/');Serial.print(left);Serial.print('/');Serial.println(right);
  return REVERSE_OK;
}

bool driveDistanceCm(float cm,float plannedOffset=0.0f){
  const bool early=plannedOffset<0.0f;
  const float moveGoal=cm+plannedOffset;
  const float frontStop=early?FRONT_TURN_TARGET_CM:FRONT_SAFE_GAP_CM;
  if(moveGoal<=0.0f)return false;
  uint32_t L0,R0;takeTicks(L0,R0);
  if(markerForward){markerL0=L0;markerR0=R0;}
  if(stopAtFinalWhite())return false;
  if(markerForward && !exitProbe && isExitEdge(rowPos,colPos,heading)){die(F("Exit at move origin; recheck stationary marker before travel"));return false;}
  uint32_t recentL=L0,recentR=R0;
  unsigned long t0=millis(),lastL=t0,lastR=t0,lastPing=0,lastTrace=0;
  uint8_t sensorSlot=0;
  float leftLog=-1,rightLog=-1;
  Serial.print(F("MOVE BEGIN target cm="));Serial.println(moveGoal);
  if(early){Serial.print(F("AXLE APPROACH: nominal cm="));Serial.print(cm,2);
    Serial.print(F(" front target cm="));Serial.println(frontStop,2);}
  float targetYaw=yawDeg,frontLog=-1;
  // Track the nominal grid heading rather than inheriting the last steering bias.
  // Debug forward tests keep their initial heading.
  if(started){
    float nominal=heading*90.0f;
    targetYaw=nominal+360.0f*roundf((yawDeg-nominal)/360.0f);
  }
  SideCorrection side={0,0,false};
  bool wasRecovering=false;
  uint8_t frontRetries=0,arrivalRecoveryAttempts=0,stallRetries=0;
  bool encoderWarning=false,yawRecovering=false;
  float timeoutL=0,timeoutR=0,lastRetryResetProgress=0;
  unsigned long freshF=0,freshL=0,freshR=0;
  CompFrontEvidence cellFront={nextFrontClearCm,uint8_t(nextFrontClearCm>0?2:0)};
  nextFrontClearCm=0; // consume once, never carry into the next cell
  bool openFront=false;
  // V59j: the exit ramp gives short (~17 cm) or no front echoes, which cancel the clear
  // credit and made every missing echo a halt + recheck with no limit (108 rechecks, 9.5 s).
  // After 2 failed silent rechecks in a confirmed-open 4x4 passage, drive on slowly (IR active).
  uint8_t silentStops=0;bool silentTrusted=false;
  ForwardRetry retry={0,0.0f,-1.0f,-1.0f,0.0f,0.0f,0,false};
  haltMotors();
  // Capture a stationary reference before any movement or recovery pulse.
  float startFront=-1.0f;
  if(wallAnchorMapOK()){
    // V59f (B): reuse the last stationary front scan from this exact pose when its
    // samples agreed (classified value within 1.5 cm of the closest echo).
    if(frontSnapFresh() && frontSnap.cm>0 && fabs(frontSnap.cm-frontSnap.minEcho)<=1.5f)
      startFront=frontSnap.cm;
    else startFront=filteredPing(FRONT_TRIG,FRONT_ECHO);
    if(serialAbort()||!gyroGood||stopAtFinalWhite())return false;
    Serial.print(F("ARRIVAL WALL ANCHOR start front cm="));Serial.println(startFront,2);
  }
  {
    // V59: reuse the cell scan's L/R if the robot has not moved or turned since
    // (any wheel motion changes the encoder counts). Unknown readings are re-pinged.
    const bool reuse=scanStillFresh() && scanLeftCm>0 && scanRightCm>0;
    scanSidesValid=false; // use once
    if(reuse){leftLog=scanLeftCm;rightLog=scanRightCm;Serial.println(F("PRE-MOVE: reuse cell scan L/R"));}
    else{leftLog=filteredPing(LEFT_TRIG,LEFT_ECHO);rightLog=filteredPing(RIGHT_TRIG,RIGHT_ECHO);}
  }
  const float startYaw=yawDeg;
  WallRecovery recovery={};
  bool initialRetry=false;
  if(!serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,0,initialRetry,targetYaw,moveGoal,L0,R0))return false;
  float leftEstimate=leftLog,rightEstimate=rightLog;
  side=sideCorrection(leftEstimate,rightEstimate,yawDeg-targetYaw);
  Serial.print(F("PRE-MOVE wall error/yaw bias="));Serial.print(side.errorCm);Serial.print('/');Serial.println(side.yawBias);
  lastL=lastR=t0=millis();
  StartSync motorStart={false};
  WallBiasState wallBiasState={};
  SpeedRamp speedRamp={0.0f,0,0}; // V57g
  ReverseAnchor previousClear={},lastClear={};
  uint8_t reverseAttempts=0;
  float recoverySlowUntil=-1.0f;
  auto reverseAndRetry=[&]()->ReverseResult{
    ReverseResult result=reverseFaultAdjust(L0,R0,targetYaw,startYaw,previousClear,lastClear,
                                          frontLog,leftLog,rightLog,reverseAttempts);
    if(result!=REVERSE_OK)return result;
    uint32_t l,r;takeTicks(l,r);
    float netL=(l-L0)/LEFT_TICKS_PER_CM,netR=(r-R0)/RIGHT_TICKS_PER_CM;
    if(netL>moveGoal+1.0f || netR>moveGoal+1.0f || fabs(encoderResidual(netL,netR,1,yawDeg-startYaw))>3.0f)return REVERSE_FAILED;
    recoverySlowUntil=(netL+netR)*0.5f+FAULT_REVERSE_SLOW_CM;
    previousClear={};lastClear={};wallBiasState={};
    cellFront={0,0};openFront=false;finalCellNoEcho=false;
    recovery={};retry={};leftEstimate=leftLog;rightEstimate=rightLog;
    side=sideCorrection(leftLog,rightLog,yawDeg-targetYaw);
    updateWallRecovery(recovery,leftLog,rightLog);
    motorStart.complete=true;
    recentL=l;recentR=r;lastL=lastR=t0=millis();
    timeoutL=netL;timeoutR=netR;lastRetryResetProgress=(netL+netR)*0.5f;
    freshF=freshL=freshR=0;sensorSlot=0;lastPing=0;
    Serial.print(F("FAULT REVERSE RECOVERED: remaining cm="));Serial.println(moveGoal-(netL+netR)*0.5f,2);
    return REVERSE_OK;
  };
  while(true){
    if(serialAbort() || stopAtFinalWhite())return false;
    updateGyro();if(!gyroGood){haltMotors();return false;}
    uint32_t L,R;takeTicks(L,R);
    float dl=(L-L0)/LEFT_TICKS_PER_CM,dr=(R-R0)/RIGHT_TICKS_PER_CM;
    float progress=(dl+dr)*0.5f;
    if(L!=recentL){lastL=millis();recentL=L;}
    if(R!=recentR){lastR=millis();recentR=R;}
    if(millis()-lastL>STALL_TIMEOUT_MS || millis()-lastR>STALL_TIMEOUT_MS){
      haltMotors();
      if(stallRetries>=MOTION_RETRY_LIMIT){Serial.println(F("MOVE STOP: persistent encoder stall"));return false;}
      ++stallRetries;unsigned long pausedAt=millis();delay(RECOVERY_SETTLE_MS);updateGyro();
      if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
      float f=filteredPing(FRONT_TRIG,FRONT_ECHO);
      leftLog=filteredPing(LEFT_TRIG,LEFT_ECHO);rightLog=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
      if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
      if(f<=frontStop+1.0f || f>=250.0f || !openingSideClear(leftLog,rightLog) || (leftLog<=0&&rightLog<=0)){
        Serial.println(F("MOVE STOP: stall recovery clearance unavailable"));return false;
      }
      frontLog=f;leftEstimate=leftLog;rightEstimate=rightLog;
      motorStart.complete=false;lastL=lastR=millis();t0+=millis()-pausedAt;sensorSlot=0;lastPing=0;
      Serial.println(F("MOVE AUTO RETRY: restart wheels, same encoder origin"));continue;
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
    if(progress-lastRetryResetProgress>=3.0f && !encoderWarning && !yawRecovering){
      frontRetries=0;arrivalRecoveryAttempts=0;stallRetries=0;lastRetryResetProgress=progress;
    }
    if(progress>=moveGoal){Serial.print(F("MOVE OK cm="));Serial.println(progress);return finishEncoderArrival(cm,plannedOffset,L0,R0,targetYaw,startYaw);}
    if(millis()-t0>=MOVE_TIMEOUT_MS*rollingCells){
      if(dl-timeoutL>=2.0f && dr-timeoutR>=2.0f &&
         freshF && freshL && freshR && millis()-freshF<=180UL &&
         millis()-freshL<=240UL && millis()-freshR<=240UL &&
         frontLog>FRONT_SAFE_GAP_CM+1.0f &&
         ((internalForwardOpening() && missingSideOpening(leftLog,rightLog)) ||
          (leftLog>=sideHardFloorCm() && rightLog>=sideHardFloorCm() && wallIssue(recovery,leftLog,rightLog)==WALL_OK)) &&
         !encoderWarning && !yawRecovering){
        timeoutL=dl;timeoutR=dr;t0=millis();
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
      if(front>0){
        noteCompFront(cellFront,front,progress,moveGoal);openFront=false;
        if(front<FRONT_SAFE_GAP_CM+1.0f+max(0.0f,moveGoal-progress))finalCellNoEcho=false;
      }
      if(front<=0 && internalForwardOpening() &&
         ((cellFront.consecutive>=2 && cellFront.clearUntil>=moveGoal && fabs(yawDeg-targetYaw)<=8.0f && openingSideClear(leftLog,rightLog) && (leftLog>0 || rightLog>0)) ||
          (silentTrusted && fabs(yawDeg-targetYaw)<=8.0f && openingSideClear(leftLog,rightLog)) ||
          finalCellEchoOK(yawDeg-targetYaw,leftLog,rightLog))){
        if(!openFront)Serial.println(finalCellNoEcho&&finalCellProbe?F("LAST CELL: topology-supported open front; IR active"):F("OPEN FRONT: previously measured clearance to cell target; IR remains active"));
        openFront=true;
      }else if(front<=0){
        openFront=false;
        haltMotors();unsigned long pauseStart=millis();
        if(frontRetries<255)++frontRetries;
        if(!confirmFrontRecovery(front)){
          if(failed||exitInterruptedMove||(exitProbe&&exitVerified)||!gyroGood)return false;
          if(front<=0 || front>frontStop){
            if(acceptMarkedArrival(cm,L0,R0,targetYaw,startYaw))return true;
            t0+=millis()-pauseStart;lastL=lastR=millis();sensorSlot=0;lastPing=0;
            if(front<=0 && !mazeB && internalForwardOpening() && ++silentStops>=2 &&
               fabs(yawDeg-targetYaw)<=8.0f && openingSideClear(leftLog,rightLog)){
              silentTrusted=true;
              Serial.println(F("FRONT SILENT x2 (ramp/open end): continue slowly to the cell target, IR active"));
              continue;
            }
            ReverseResult retreat=reverseAndRetry();
            if(retreat==REVERSE_FAILED)return false;
            if(retreat==REVERSE_OK)continue;
            Serial.println(F("FRONT AUTO RETRY: stationary recheck"));continue;
          }
          // A confirmed close reading is evaluated by the wall-arrival check below.
        }else{
          frontLog=front;freshF=millis();
          noteCompFront(cellFront,front,progress,moveGoal);noteCompFront(cellFront,front,progress,moveGoal);
          leftLog=filteredPing(LEFT_TRIG,LEFT_ECHO);freshL=millis();
          rightLog=filteredPing(RIGHT_TRIG,RIGHT_ECHO);freshR=millis();
          bool pause=false;
          if(!gyroGood||serialAbort()||stopAtFinalWhite()||
             !serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,progress,pause,targetYaw,moveGoal,L0,R0))return false;
          leftEstimate=leftLog;rightEstimate=rightLog;side=sideCorrection(leftLog,rightLog,yawDeg-targetYaw);
          t0+=millis()-pauseStart;lastL=lastR=millis();sensorSlot=0;lastPing=0;
          Serial.println(F("FRONT ECHO RECOVERED: continue same cell"));continue;
        }
      }
      if(!openFront && front<=frontStop){
        haltMotors();unsigned long pauseStart=millis();
        // Stay at the safe gap instead of demanding the 2.5 cm centre reading.
        // Accept only a wall near the expected next-cell centre; preserve offset.
        delay(60);updateGyro();
        if(stopAtFinalWhite())return false;
        float settled=filteredPing(FRONT_TRIG,FRONT_ECHO);
        if(!gyroGood||serialAbort()||stopAtFinalWhite())return false;
        if(settled<=0||settled>FRONT_SAFE_GAP_CM+1.0f){
          if(frontRetries<255)++frontRetries;
          if(confirmFrontRecovery(settled)){
            frontLog=settled;freshF=millis();
            leftLog=filteredPing(LEFT_TRIG,LEFT_ECHO);freshL=millis();
            rightLog=filteredPing(RIGHT_TRIG,RIGHT_ECHO);freshR=millis();
            bool pause=false;
            if(!gyroGood||serialAbort()||stopAtFinalWhite()||
               !serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,progress,pause,targetYaw,moveGoal,L0,R0))return false;
            leftEstimate=leftLog;rightEstimate=rightLog;side=sideCorrection(leftLog,rightLog,yawDeg-targetYaw);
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
        // V59zf (9x9 only): B cells are not exactly 25 cm, so a front wall can arrive a few cm
        // before the encoder target, sometimes with a large yaw after a wall recovery (log
        // v59ze_run1: remaining 3.54 > 3.5, yaw 13-15 deg -> 30 s of rechecks -> hold). A settled
        // front wall after more than half a cell IS the next cell: accept it, take the position
        // from the wall (corner model, yaw-corrected); the 9x9 heading fix straightens it next.
        if(mazeB && markerForward && rollingCells==1 && !boundaryProbe && !exitProbe &&
           settled>=2.0f && settled<=FRONT_SAFE_GAP_CM+0.8f && progress>=CELL_CM*0.5f &&
           fabs(targetYaw-yawDeg)<=15.0f && isOpen(rowPos,colPos,heading)){
          const float along=CORNER_AXLE_FRONT_CM-settled*cosf(radiansLocal(targetYaw-yawDeg));
          cellOffsetCm=constrain(along-AXLE_OFFSET_CM,-START_MAX_OFFSET_CM,START_MAX_OFFSET_CM);
          Serial.print(F("9x9 FRONT WALL ARRIVAL: progress/yaw/offset cm="));
          Serial.print(progress,2);Serial.print('/');Serial.print(targetYaw-yawDeg,2);Serial.print('/');Serial.println(cellOffsetCm,2);
          return true;
        }
        if(!boundaryProbe && !exitProbe && settled>=2.0f && settled<=FRONT_SAFE_GAP_CM+0.8f && remaining>=-WALL_ARRIVAL_ERROR_CM && remaining<=MAX_EARLY_ARRIVAL_CM){
          float wallOffset=FRONT_CENTER_WALL_CM-settled;
          if(fabs(wallOffset+remaining)<=WALL_ARRIVAL_ERROR_CM){
            cellOffsetCm=wallOffset;
            Serial.print(early?F("AXLE WALL ARRIVAL offset cm="):F("MOVE WALL ARRIVAL offset cm="));
            Serial.println(cellOffsetCm,2);return true;
          }
        }
        // A nearly completed cell is not automatically a navigation fault.
        // Recheck while stationary; do not drive into the detected obstacle.
        // Never use this recovery to mark an exit probe as a cell arrival.
        if(markerForward && !exitProbe && !boundaryProbe && isOpen(rowPos,colPos,heading) &&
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
        {
          if(arrivalRecoveryAttempts<255)++arrivalRecoveryAttempts;
          Serial.println(F("ARRIVAL AUTO RECOVERY: recheck before continuing"));
          float recoveredFront=-1;
          uint8_t result=retryCellArrival(cm,targetYaw,startYaw,L0,R0,recoveredFront,startFront);
          if(result==1)return true;
          if(failed||exitInterruptedMove||!gyroGood)return false;
          if(result==2){
            frontLog=recoveredFront;freshF=millis();
            leftLog=filteredPing(LEFT_TRIG,LEFT_ECHO);freshL=millis();
            rightLog=filteredPing(RIGHT_TRIG,RIGHT_ECHO);freshR=millis();
            bool paused=false;
            if(!gyroGood||serialAbort()||stopAtFinalWhite()||
               !serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,progress,paused,targetYaw,moveGoal,L0,R0))return false;
            leftEstimate=leftLog;rightEstimate=rightLog;side=sideCorrection(leftLog,rightLog,yawDeg-targetYaw);
            t0+=millis()-pauseStart;lastL=lastR=millis();sensorSlot=0;lastPing=0;
            Serial.println(F("ARRIVAL ECHO CLEARED: resume original cell target"));
            continue;
          }
        }
        haltMotors();
        if(failed||!gyroGood||serialAbort()||stopAtFinalWhite())return false;
        takeTicks(L,R);
        const float checkL=(L-L0)/LEFT_TICKS_PER_CM,checkR=(R-R0)/RIGHT_TICKS_PER_CM;
        if(fabs(targetYaw-yawDeg)>15.0f || fabs(encoderResidual(checkL,checkR,1,yawDeg-startYaw))>3.0f)return false;
        // Retain the same target and re-enter at a fresh front ping, no PWM.
        ReverseResult retreat=reverseAndRetry();
        if(retreat==REVERSE_FAILED)return false;
        if(retreat==REVERSE_OK)continue;
        Serial.println(F("ARRIVAL AUTO WAIT: obstacle or arrival not verified"));
        t0+=millis()-pauseStart;lastL=lastR=millis();sensorSlot=0;lastPing=0;continue;
      }
      }else {
      bool leftSide=slot==1;
      uint8_t trig=leftSide?LEFT_TRIG:RIGHT_TRIG;
      uint8_t echo=leftSide?LEFT_ECHO:RIGHT_ECHO;
      float gap=singlePing(trig,echo);
      bool paused=false;
      if(leftSide){leftLog=gap;freshL=millis();}else {rightLog=gap;freshR=millis();}
      unsigned long checkStart=millis();
       if(!serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,progress,paused,targetYaw,moveGoal,L0,R0,leftSide?1:2)){
         if(recoverSingleWallArrival(cm,L0,R0,targetYaw,startYaw,retry.missing))return true;
         if(failed||!gyroGood||exitInterruptedMove||(exitProbe&&exitVerified))return false;
         // Reconfirm the stationary gap before abandoning the move. Do not
         // authorize a new hard-gap pulse or reset the distance travelled.
         ReverseResult retreat=reverseAndRetry();
         if(retreat==REVERSE_FAILED)return false;
         if(retreat==REVERSE_OK)continue;
         if(!waitWallClear(leftLog,rightLog,internalForwardOpening()))return false;
         if(!(internalForwardOpening()&&updateOpeningRecovery(recovery,leftLog,rightLog)) &&
            !updateWallRecovery(recovery,leftLog,rightLog))return false;
         recovery.rechecks=0;retry.total=0;retry.missing=0;retry.openSide=internalForwardOpening()&&missingSideOpening(leftLog,rightLog);
         leftEstimate=leftLog;rightEstimate=rightLog;
         t0+=millis()-checkStart;lastL=lastR=millis();sensorSlot=0;lastPing=0;
         Serial.println(F("SIDE AUTO RETRY: fresh clearance, resume same cell"));continue;
       }
      if(paused){t0+=millis()-checkStart;leftEstimate=leftLog;rightEstimate=rightLog;}
      else if(leftSide)leftEstimate=updateSideEstimate(leftEstimate,leftLog);
      else rightEstimate=updateSideEstimate(rightEstimate,rightLog);
      if(paused){lastL=lastR=millis();sensorSlot=0;lastPing=0;delay(60);updateGyro();}
      side=sideCorrection(leftEstimate,rightEstimate,yawDeg-targetYaw);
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
                                                     yawDeg-targetYaw,moveGoal-progress,frontLog);
    side=sideCorrection(leftEstimate,rightEstimate,yawDeg-targetYaw);
    side.slow=side.slow||sideCorrection(leftLog,rightLog).slow||recovery.active;
    const bool wallVisible=(leftLog>0 && leftLog<SIDE_FOLLOW_CM)||(rightLog>0 && rightLog<SIDE_FOLLOW_CM);
    float requestedBias=((yawRecovering && !predictive.caution)?0.4f:1.0f)*predictive.bias;
    float desiredYaw=targetYaw+smoothWallBias(wallBiasState,requestedBias,predictive.caution,wallVisible);
    // V57e: one wall may now be approached gently (limited in forwardWallControl).
    if(leftLog>0 && leftLog<SIDE_FOLLOW_CM && !(rightLog>0 && rightLog<SIDE_FOLLOW_CM))
      desiredYaw=targetYaw+max(-SINGLE_WALL_TOWARD_DEG,desiredYaw-targetYaw);
    else if(rightLog>0 && rightLog<SIDE_FOLLOW_CM && !(leftLog>0 && leftLog<SIDE_FOLLOW_CM))
      desiredYaw=targetYaw+min(SINGLE_WALL_TOWARD_DEG,desiredYaw-targetYaw);
    if(retry.openSide){
      // Use a visible close wall only to steer away, otherwise follow grid yaw.
      float bias=0;
      if(leftLog>0 && leftLog<SIDE_SOFT_GAP_CM)bias=constrain(predictive.bias,0.0f,4.0f);
      if(rightLog>0 && rightLog<SIDE_SOFT_GAP_CM)bias=constrain(predictive.bias,-4.0f,0.0f);
      desiredYaw=targetYaw+bias;
    }
    if(retry.missing){
      if(!singleSideEligible(retry,retry.missing,leftLog,rightLog,progress,targetYaw)){
        haltMotors();
        if(recoverSingleWallArrival(cm,L0,R0,targetYaw,startYaw,retry.missing))return true;
        if(failed||!gyroGood||exitInterruptedMove||(exitProbe&&exitVerified))return false;
        // Fresh echoes may restore normal recovery. Keep the original move
        // origin and re-enter the sensor loop before issuing any motor command.
        unsigned long pausedAt=millis();bool paused=false;
        if(serviceForwardWallRecovery(recovery,retry,leftLog,rightLog,progress,paused,targetYaw,moveGoal,L0,R0,0)){
          leftEstimate=leftLog;rightEstimate=rightLog;side=sideCorrection(leftLog,rightLog,yawDeg-targetYaw);
          t0+=millis()-pausedAt;lastL=lastR=millis();sensorSlot=0;lastPing=0;continue;
        }
        if(recoverSingleWallArrival(cm,L0,R0,targetYaw,startYaw,retry.missing))return true;
        if(failed||!gyroGood||exitInterruptedMove||(exitProbe&&exitVerified))return false;
        ReverseResult retreat=reverseAndRetry();
        if(retreat==REVERSE_OK)continue;
        return false;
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
    // V59: the proven replay route (runs 2-3, and the run-1 return to the exit) uses the
    // exploration speeds too (was capped at 83 PWM), except for the move into the exit cell.
    const bool intoExitCell=int(rowPos)+int(rollingCells)*DR[heading]==exitRow &&
                            int(colPos)+int(rollingCells)*DC[heading]==exitCol;
    const bool fastExplore=(exploring() || (routeActive && !intoExitCell)) &&
                           internalForwardOpening() && !finalCellProbe;
    // V57g: arrival slow-down is a distance curve below, not a 55 PWM step at 6/9 cm.
    int base=travelBasePWM(completedMoves==0 && progress<START_SLOW_DISTANCE_CM,
                           false,recovery.active||predictive.caution||encoderWarning||yawRecovering,side.slow,frontLog,
                           leftLog,rightLog,leftEstimate,rightEstimate,side.errorCm,
                           targetYaw-yawDeg,fastExplore);
    // V57g: decelerate smoothly toward the cell target and toward a front wall.
    base=min(base,int(float(SIDE_RECOVER_PWM)+ARRIVAL_DECEL_PWM_PER_CM*max(0.0f,moveGoal-progress)));
    if(frontLog>0 && frontLog<250.0f)
      base=min(base,int(float(SIDE_RECOVER_PWM)+ARRIVAL_DECEL_PWM_PER_CM*max(0.0f,frontLog-frontStop)));
    if(yawRecovering || (leftLog>0 && leftLog<SIDE_SOFT_GAP_CM) || (rightLog>0 && rightLog<SIDE_SOFT_GAP_CM))base=min(base,50);
    // Slow before a new wall appears, not only after a close echo arrives.
    const bool doorway=leftLog<=0 || rightLog<=0 || leftLog>WALL_DETECT_CM || rightLog>WALL_DETECT_CM;
    // V57g: the IR marker lies on a boundary tile (exit = corner tile, approach marker
    // next to it), so interior cells of the known extent don't need the marker-window speed.
    const int markerRow=int(rowPos)+DR[heading],markerCol=int(colPos)+DC[heading];
    const bool markerCandidate=markerRow<=minRow || markerRow>=maxRow || markerCol<=minCol || markerCol>=maxCol;
    const bool earlyMarkerWindow=runAttempt==1 && !mazeB && !routeActive && exitRow<0 && markerForward && markerCandidate &&
       (markerOffset+progress+MARKER_FORWARD_CM)>=CELL_CM-MARKER_CELL_HALF_WINDOW_CM;
    if(earlyMarkerWindow){
      const unsigned long now=millis();
      const bool safeMarkerCruise=fastExplore && !doorway && !recovery.active &&
        !predictive.caution && !yawRecovering && !encoderWarning && !openFront &&
        freshF && freshL && freshR && now-freshF<=120UL && now-freshL<=180UL && now-freshR<=180UL &&
        frontLog>=15.0f && leftLog>=SPEED_MIN_SIDE_CM && rightLog>=SPEED_MIN_SIDE_CM &&
        fabs(targetYaw-yawDeg)<=3.0f && fabs(side.errorCm)<=0.5f;
      base=min(base,safeMarkerCruise?EXPLORE_MARKER_WINDOW_PWM:50);
    }
    if(boundaryProbe || exitProbe || openFront)base=min(base,50);
    if(doorway){
      // V57g: one open side with the other wall visible and a good heading is a normal
      // single-wall corridor; keep a moderate speed instead of 50.
      const bool lwVis=leftLog>0 && leftLog<SIDE_FOLLOW_CM, rwVis=rightLog>0 && rightLog<SIDE_FOLLOW_CM;
      const bool oneWallOK=(lwVis!=rwVis) && fabs(targetYaw-yawDeg)<=3.0f &&
                           !recovery.active && !predictive.caution;
      base=min(base,oneWallOK?DOORWAY_ONE_WALL_PWM:50);
    }
    float residual=encoderResidual(dl,dr,1,yawDeg-startYaw);
    float trim=HEADING_KP*(desiredYaw-yawDeg)-ENC_RESIDUAL_KP*residual-WALL_YAW_RATE_KD*gyroRateDps;
    trim=forwardAwayTrim(trim,predictive,yawDeg-targetYaw);
    if(retry.missing){base=min(base,SINGLE_SIDE_PWM);trim=constrain(trim,-5.0f,5.0f);}
    {
      // V57g: glide to the new base. Safety-related slow-downs still apply instantly.
      const bool urgentSlow=recovery.active || encoderWarning || yawRecovering || retry.missing ||
        openFront || boundaryProbe || exitProbe || finalCellProbe ||
        (leftLog>0 && leftLog<SIDE_SOFT_GAP_CM) || (rightLog>0 && rightLog<SIDE_SOFT_GAP_CM) ||
        (frontLog>0 && frontLog<frontStop+3.0f);
      base=rampBasePWM(speedRamp,base,urgentSlow);
    }
    updateGyro();if(!gyroGood || serialAbort()){haltMotors();return false;}
    MotorPair cmd=translationPWM(motorStart,1,base,trim,dl,dr,
                                 fastExplore?EXPLORE_MAX_PWM:NORMAL_TRAVEL_MAX_PWM);
    if(traceEnabled && (lastTrace==0 || millis()-lastTrace>=TRACE_PERIOD_MS)){
      lastTrace=millis();Serial.print(F("MOVE L/R/target cm="));Serial.print(dl);Serial.print('/');Serial.print(dr);Serial.print('/');Serial.print(moveGoal);
      Serial.print(F(" F/L/R="));Serial.print(frontLog);Serial.print('/');Serial.print(leftLog);Serial.print('/');Serial.print(rightLog);
      Serial.print(F(" yaw/trim="));Serial.print(yawDeg);Serial.print('/');Serial.print(trim);
      Serial.print(F(" filtered L/R="));Serial.print(leftEstimate);Serial.print('/');Serial.print(rightEstimate);
      Serial.print(F(" centreError/yawTarget/recover="));Serial.print(side.errorCm);Serial.print('/');Serial.print(desiredYaw);Serial.print('/');Serial.print(side.slow?1:0);Serial.print(F(" base PWM="));Serial.print(base);
      Serial.print(F(" actual PWM L/R="));Serial.print(cmd.l);Serial.print('/');Serial.print(cmd.r);
      Serial.print(F(" startupSync="));Serial.print(motorStart.complete?0:1);
      Serial.print(F(" encoder residual="));Serial.print(residual);
      Serial.print(F(" predicted L/R="));Serial.print(predictive.predictedLeft);Serial.print('/');Serial.print(predictive.predictedRight);
      Serial.print(F(" earlyAway="));Serial.print((int)predictive.away);
      Serial.print(F(" axleGap L/R="));Serial.print(perpendicularSideGap(leftEstimate,true,yawDeg-targetYaw),2);Serial.print('/');Serial.print(perpendicularSideGap(rightEstimate,false,yawDeg-targetYaw),2);
      Serial.print(F(" wallYawRate="));Serial.println(gyroRateDps,2);
    }
    if(stopAtFinalWhite())return false;
    if(!motorStart.complete && (encoderWarning||yawRecovering||predictive.caution||recovery.active||doorway||earlyMarkerWindow||boundaryProbe||exitProbe||openFront)){
      // Startup synchronization must not override clearance-related slowdown.
      cmd.l=min(cmd.l,base);cmd.r=min(cmd.r,base);
    }
    if(retry.missing){
      // Recheck after any blocking work, not just at the last side sample.
      takeTicks(L,R);float nowProgress=((L-L0)/LEFT_TICKS_PER_CM+(R-R0)/RIGHT_TICKS_PER_CM)*0.5f;
      if(nowProgress>=moveGoal)return finishEncoderArrival(cm,plannedOffset,L0,R0,targetYaw,startYaw);
      if(!singleSideEligible(retry,retry.missing,leftLog,rightLog,nowProgress,targetYaw) ||
         frontLog<=frontStop || !freshF || millis()-freshF>180UL){
        haltMotors();
        if(recoverSingleWallArrival(cm,L0,R0,targetYaw,startYaw,retry.missing))return true;
        if(failed||!gyroGood||exitInterruptedMove||(exitProbe&&exitVerified))return false;
        // Re-enter with fresh front data; the earlier eligibility gate will
        // verify the side budget again. No motor command is issued here.
        sensorSlot=0;lastPing=0;continue;
      }
      cmd.l=min(cmd.l,SINGLE_SIDE_PWM+5);cmd.r=min(cmd.r,SINGLE_SIDE_PWM+5);
    }
    if(openFront){
      if(!internalForwardOpening() ||
         (!(cellFront.clearUntil>=moveGoal && fabs(yawDeg-targetYaw)<=8.0f && openingSideClear(leftLog,rightLog) && (leftLog>0 || rightLog>0)) &&
          !(silentTrusted && fabs(yawDeg-targetYaw)<=8.0f && openingSideClear(leftLog,rightLog)) &&
          !finalCellEchoOK(yawDeg-targetYaw,leftLog,rightLog)) || !freshF || millis()-freshF>180UL){
        haltMotors();Serial.println(F("OPEN FRONT: refresh prior clearance"));openFront=false;sensorSlot=0;lastPing=0;continue;
      }
      cmd.l=min(cmd.l,55);cmd.r=min(cmd.r,55);
    }
    if(finalCellProbe){cmd.l=min(cmd.l,50);cmd.r=min(cmd.r,50);}
    if(progress<recoverySlowUntil){cmd.l=min(cmd.l,FAULT_REVERSE_PWM);cmd.r=min(cmd.r,FAULT_REVERSE_PWM);}
    // Record recent clear poses only from a fresh, mutually consistent frame.
    // Do not record a recovery/opening or a sensor-unknown frame as rear evidence.
    if(markerForward && rollingCells==1 && freshF && freshL && freshR &&
       millis()-freshF<=120UL && millis()-freshL<=180UL && millis()-freshR<=180UL &&
       frontLog>frontStop+1.0f && frontLog<250.0f &&
       leftLog>=SIDE_SAFE_GAP_CM+0.6f && rightLog>=SIDE_SAFE_GAP_CM+0.6f &&
       leftLog<SIDE_FOLLOW_CM && rightLog<SIDE_FOLLOW_CM &&
       fabs(yawDeg-targetYaw)<=FAULT_REVERSE_YAW_DEG && fabs(residual)<=1.0f){
      takeTicks(L,R);
      float net=((L-L0)/LEFT_TICKS_PER_CM+(R-R0)/RIGHT_TICKS_PER_CM)*0.5f;
      if(!lastClear.valid || net-lastClear.progress>=1.25f){previousClear=lastClear;lastClear={true,net,yawDeg};}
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
  if(!gyroGood||serialAbort()||(!isExitEdge(rowPos,colPos,heading) && !boundaryProbe))return false;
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
  if(!shiftForTurn(-advance,false,true))return false;
  haltMotors();delay(60);updateGyro();takeTicks(l,r);
  float reverse=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
  if(!gyroGood||serialAbort()||fabs(reverse-advance)>EXIT_RETREAT_TOL_CM)return false;
  cellOffsetCm=offset-reverse;
  Serial.println(F("EXIT PROBE RETREAT OK: resume 16-cell exploration"));return true;
}

// ================= LINE BRIDGE (V55) =================
// Original supplied line-following functions isolated to avoid name collisions.
// Motor pin configuration is shared physically; maze setup initializes everything.
namespace BridgeLine {
/*
   MAZE ROBOT - 8 CHANNEL ANALOG IR LINE FOLLOWER
   WITH SHARP / 90 DEGREE CORNER HANDLING

   Arduino Mega 2560
   8-channel analog IR array
   Black line on white background

   Sensor order:

   LEFT                                RIGHT
   A0   A1   A2   A3   A4   A5   A6   A7

   -3500                            +3500

   BLACK = value >= LINE_THRESHOLD
*/


// ============================================================
// IR SENSOR ARRAY
// ============================================================

const uint8_t LINE_SENSOR_COUNT = 8;

const uint8_t LINE_SENSOR_PINS[LINE_SENSOR_COUNT] =
{
  A0, A1, A2, A3, A4, A5, A6, A7
};


// Adjust this according to your calibration
const int LINE_THRESHOLD = 370;


// Physical sensor positions
const int16_t LINE_POSITIONS[LINE_SENSOR_COUNT] =
{
  -3500,
  -2500,
  -1500,
  -500,
  500,
  1500,
  2500,
  3500
};


// ============================================================
// BTS7960 MOTOR DRIVER PINS
// ============================================================

const int LEFT_RPWM = 2;
const int LEFT_LPWM = 3;

const int LEFT_REN = 22;
const int LEFT_LEN = 23;


const int RIGHT_RPWM = 4;
const int RIGHT_LPWM = 5;

const int RIGHT_REN = 24;
const int RIGHT_LEN = 25;


// ============================================================
// MOTOR DIRECTION
// ============================================================

const bool LEFT_REVERSED = false;
const bool RIGHT_REVERSED = true;


// ============================================================
// NORMAL LINE FOLLOWING SPEEDS
// ============================================================

const int BASE_SPEED = 80; // V59r: was 65 (user: faster line following)

const int CURVE_SPEED = 65; // V59r: was 55

const int MAX_SPEED = 130;

const int MIN_SPEED = 25;


// ============================================================
// PD CONTROL
// ============================================================

const float KP = 0.018;
const float KD = 0.035;


// ============================================================
// SHARP / 90 DEGREE TURN SETTINGS
// ============================================================

// Line position at which sharp-turn mode starts
const int SHARP_TRIGGER_ERROR = 2100;


// Robot must recover closer to centre before
// returning to normal PD control
const int SHARP_EXIT_ERROR = 1000;


// Outer wheel speed
const int SHARP_OUTER_SPEED = 65;


// Inner wheel reverse speed
const int SHARP_INNER_REVERSE = 30;


// Minimum sharp-turn time
const unsigned long SHARP_MIN_TIME = 70;


// Maximum allowed sharp-turn time
const unsigned long SHARP_MAX_TIME = 1300;


// ============================================================
// LOST LINE RECOVERY
// ============================================================

const int SEARCH_OUTER_SPEED = 42;

const int SEARCH_INNER_REVERSE = 18;


// ============================================================
// SENSOR STORAGE
// ============================================================

int sensorValue[LINE_SENSOR_COUNT];

bool sensorBlack[LINE_SENSOR_COUNT];


// ============================================================
// TURN STATE
// ============================================================

enum TurnMode
{
  NORMAL_MODE,
  SHARP_LEFT,
  SHARP_RIGHT
};

TurnMode turnMode = NORMAL_MODE;

unsigned long sharpTurnStart = 0;


// ============================================================
// CONTROL VARIABLES
// ============================================================

int lastError = 0;

/*
   -1 = line was last detected on LEFT
    1 = line was last detected on RIGHT
*/
int lastDirection = 0;

unsigned long lastPrintTime = 0;


// ============================================================
// MOTOR CONTROL
// ============================================================

void setMotor(
  int rpwm,
  int lpwm,
  int speed,
  bool reversed)
{
  speed = constrain(speed, -255, 255);

  if (reversed)
  {
    speed = -speed;
  }

  if (speed > 0)
  {
    analogWrite(lpwm, 0);
    analogWrite(rpwm, speed);
  }
  else if (speed < 0)
  {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, -speed);
  }
  else
  {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
  }
}


// ============================================================
// DRIVE BOTH MOTORS
// ============================================================

void driveMotors(int leftSpeed, int rightSpeed)
{
  setMotor(
    LEFT_RPWM,
    LEFT_LPWM,
    leftSpeed,
    LEFT_REVERSED
  );

  setMotor(
    RIGHT_RPWM,
    RIGHT_LPWM,
    rightSpeed,
    RIGHT_REVERSED
  );
}


// ============================================================
// STOP
// ============================================================

void stopMotors()
{
  driveMotors(0, 0);
}


// ============================================================
// READ THE 8 IR SENSORS
// ============================================================

bool readLine(int &error)
{
  long positionTotal = 0;
  long signalTotal = 0;

  for (uint8_t i = 0; i < LINE_SENSOR_COUNT; i++)
  {
    sensorValue[i] = analogRead(LINE_SENSOR_PINS[i]);

    // BLACK gives value at or above threshold
    sensorBlack[i] =
      sensorValue[i] >= ::IR_THRESHOLDS[i]; // V57f: same per-sensor calibration as the maze

    /*
       Strength of black detection.

       The further above threshold,
       the stronger that sensor contributes.
    */
    int signal =
      sensorBlack[i] ? max(1, sensorValue[i] - ::IR_THRESHOLDS[i]) : 0;

    if (signal > 0)
    {
      positionTotal +=
        (long)signal * LINE_POSITIONS[i];

      signalTotal += signal;
    }
  }


  // No black line detected
  if (signalTotal == 0)
  {
    return false;
  }


  // Weighted line position
  error =
    positionTotal / signalTotal;

  return true;
}


// ============================================================
// DETECT SHARP LEFT
// ============================================================

bool detectSharpLeft(int error)
{
  bool leftEdge =
    sensorBlack[0] ||
    sensorBlack[1];


  bool oppositeEdge =
    sensorBlack[6] ||
    sensorBlack[7];


  bool strongLeft =
    error < -SHARP_TRIGGER_ERROR;


  bool cornerPattern =
    sensorBlack[0] &&
    sensorBlack[1] &&
    !oppositeEdge;


  return
    leftEdge &&
    (strongLeft || cornerPattern);
}


// ============================================================
// DETECT SHARP RIGHT
// ============================================================

bool detectSharpRight(int error)
{
  bool rightEdge =
    sensorBlack[6] ||
    sensorBlack[7];


  bool oppositeEdge =
    sensorBlack[0] ||
    sensorBlack[1];


  bool strongRight =
    error > SHARP_TRIGGER_ERROR;


  bool cornerPattern =
    sensorBlack[6] &&
    sensorBlack[7] &&
    !oppositeEdge;


  return
    rightEdge &&
    (strongRight || cornerPattern);
}


// ============================================================
// CHECK WHETHER LINE HAS RETURNED TO CENTRE
// ============================================================

bool lineCentered(int error)
{
  // At least one center sensor should detect black
  bool centerDetected =
    sensorBlack[3] ||
    sensorBlack[4];


  // Extreme sensors should leave the horizontal line
  bool extremeSensorsClear =
    !sensorBlack[0] &&
    !sensorBlack[7];


  bool errorSmall =
    abs(error) < SHARP_EXIT_ERROR;


  return
    centerDetected &&
    extremeSensorsClear &&
    errorSmall;
}


// ============================================================
// START SHARP LEFT
// ============================================================

void startSharpLeft()
{
  turnMode = SHARP_LEFT;

  sharpTurnStart = millis();

  lastDirection = -1;
}


// ============================================================
// START SHARP RIGHT
// ============================================================

void startSharpRight()
{
  turnMode = SHARP_RIGHT;

  sharpTurnStart = millis();

  lastDirection = 1;
}


// ============================================================
// PERFORM SHARP TURN
// ============================================================

void performSharpTurn(
  bool lineFound,
  int error)
{
  unsigned long turnTime =
    millis() - sharpTurnStart;


  // ----------------------------------------------------------
  // Has the robot found the new direction?
  // ----------------------------------------------------------

  if (turnTime >= SHARP_MIN_TIME)
  {
    if (lineFound && lineCentered(error))
    {
      turnMode = NORMAL_MODE;

      lastError = error;

      return;
    }
  }


  // ----------------------------------------------------------
  // Safety timeout
  // ----------------------------------------------------------

  if (turnTime > SHARP_MAX_TIME)
  {
    turnMode = NORMAL_MODE;

    return;
  }


  // ----------------------------------------------------------
  // SHARP LEFT
  // ----------------------------------------------------------

  if (turnMode == SHARP_LEFT)
  {
    driveMotors(
       SHARP_OUTER_SPEED,
      -SHARP_INNER_REVERSE
    );

    return;
  }


  // ----------------------------------------------------------
  // SHARP RIGHT
  // ----------------------------------------------------------

  if (turnMode == SHARP_RIGHT)
  {
    driveMotors(
      -SHARP_INNER_REVERSE,
       SHARP_OUTER_SPEED
    );

    return;
  }
}


// ============================================================
// SEARCH FOR LOST LINE
// ============================================================

void searchForLine()
{
  /*
     Remember which side the line was
     located before it disappeared.
  */

  if (lastError < -300)
  {
    lastDirection = -1;
  }
  else if (lastError > 300)
  {
    lastDirection = 1;
  }


  // ----------------------------------------------------------
  // Search LEFT
  // ----------------------------------------------------------

  if (lastDirection < 0)
  {
    driveMotors(
      -SEARCH_INNER_REVERSE,
       SEARCH_OUTER_SPEED
    );
  }


  // ----------------------------------------------------------
  // Search RIGHT
  // ----------------------------------------------------------

  else if (lastDirection > 0)
  {
    driveMotors(
       SEARCH_OUTER_SPEED,
      -SEARCH_INNER_REVERSE
    );
  }


  // ----------------------------------------------------------
  // No previous direction known
  // ----------------------------------------------------------

  else
  {
    driveMotors(
      30,
      30
    );
  }
}


// ============================================================
// MAIN LINE FOLLOWING FUNCTION
// ============================================================

void followLine()
{
  int error = 0;

  bool lineFound =
    readLine(error);


  // ==========================================================
  // CURRENTLY DOING SHARP TURN
  // ==========================================================

  if (turnMode != NORMAL_MODE)
  {
    performSharpTurn(
      lineFound,
      error
    );


    // Still turning
    if (turnMode != NORMAL_MODE)
    {
      return;
    }


    // Sharp turn finished but line disappeared
    if (!lineFound)
    {
      searchForLine();

      return;
    }
  }


  // ==========================================================
  // LINE LOST
  // ==========================================================

  if (!lineFound)
  {
    searchForLine();

    return;
  }


  // ==========================================================
  // DETECT SHARP LEFT
  // ==========================================================

  if (detectSharpLeft(error))
  {
    lastError = error;

    startSharpLeft();

    performSharpTurn(
      true,
      error
    );

    return;
  }


  // ==========================================================
  // DETECT SHARP RIGHT
  // ==========================================================

  if (detectSharpRight(error))
  {
    lastError = error;

    startSharpRight();

    performSharpTurn(
      true,
      error
    );

    return;
  }


  // ==========================================================
  // SAVE LAST KNOWN DIRECTION
  // ==========================================================

  if (error < -300)
  {
    lastDirection = -1;
  }
  else if (error > 300)
  {
    lastDirection = 1;
  }


  // ==========================================================
  // SPEED
  // ==========================================================

  int currentBaseSpeed = BASE_SPEED;

  if (abs(error) > 1500)
  {
    currentBaseSpeed = CURVE_SPEED;
  }


  // ==========================================================
  // PD CONTROL
  // ==========================================================

  int derivative =
    error - lastError;


  float correction =
    -((KP * error) +
      (KD * derivative));


  lastError = error;


  // ==========================================================
  // MOTOR SPEED
  // ==========================================================

  int leftSpeed =
    currentBaseSpeed + correction;

  int rightSpeed =
    currentBaseSpeed - correction;


  // Normal line following is forward only
  leftSpeed =
    constrain(
      leftSpeed,
      0,
      MAX_SPEED
    );


  rightSpeed =
    constrain(
      rightSpeed,
      0,
      MAX_SPEED
    );


  // ==========================================================
  // MINIMUM MOTOR PWM
  // ==========================================================

  if (leftSpeed > 0 &&
      leftSpeed < MIN_SPEED)
  {
    leftSpeed = MIN_SPEED;
  }


  if (rightSpeed > 0 &&
      rightSpeed < MIN_SPEED)
  {
    rightSpeed = MIN_SPEED;
  }


  // ==========================================================
  // DRIVE
  // ==========================================================

  driveMotors(
    leftSpeed,
    rightSpeed
  );
}


// ============================================================
// SERIAL MONITOR
// ============================================================

void printSensorStatus()
{
  if (millis() - lastPrintTime < 150)
  {
    return;
  }

  lastPrintTime = millis();


  Serial.print("IR: ");


  for (uint8_t i = 0;
       i < LINE_SENSOR_COUNT;
       i++)
  {
    Serial.print(sensorValue[i]);

    Serial.print("(");

    if (sensorBlack[i])
    {
      Serial.print("B");
    }
    else
    {
      Serial.print("W");
    }

    Serial.print(")");

    if (i < LINE_SENSOR_COUNT - 1)
    {
      Serial.print(" ");
    }
  }


  Serial.print("   Mode=");

  if (turnMode == NORMAL_MODE)
  {
    Serial.print("NORMAL");
  }
  else if (turnMode == SHARP_LEFT)
  {
    Serial.print("SHARP_LEFT");
  }
  else
  {
    Serial.print("SHARP_RIGHT");
  }


  Serial.print("   Error=");

  Serial.println(lastError);
}


// ============================================================
// SETUP
// ============================================================


} // namespace BridgeLine

enum BridgeStage : uint8_t { BRIDGE_OFF, BRIDGE_ACQUIRE, BRIDGE_FOLLOW, BRIDGE_ENTER_B, BRIDGE_EXIT_MARKER };
BridgeStage bridgeStage=BRIDGE_OFF;
// V58 hand-off: the bridge is white with a black line, the 9x9 floor is black. When
// nearly the whole IR array reads black for several samples (after some line travel),
// the array has crossed the edge of the 9x9 start tile. Drive straight on from there
// to the axle-centred pose and start exploring.
const float BRIDGE_B_MIN_LINE_CM=20.0f;   // ignore the floor test for the first 20 cm of line
const uint8_t BRIDGE_B_BLACK_SENSORS=7;   // of 8
const uint8_t BRIDGE_B_BLACK_SAMPLES=4;
// V58e: a sharp line corner also lights up 7-8 sensors while the robot pivots on it.
// The real floor must be seen while driving straight, along a grid axis, for >= 6 cm
// (the line is only 3 cm wide).
// V58f: was 6.0. The black strip before the start marker's white border can be only ~3 cm,
// so detect early (the straight/axis/rate/mode checks still reject line corners).
// V59e: 2.0 -> 7.0. The ramp down onto the 9x9 gives a ~2 cm IR "blackout" (sensor
// height change), which must not count as the floor. The real black strip before the
// start marker's white border is ~9.5 cm, so 7 cm of continuous black still fits.
const float BRIDGE_B_BLACK_CM=7.0f;
// V58f: the start tile carries the marker (white square outline, black centre, centred in
// the tile). The robot is centred from the midpoint of the black centre, so neither the
// board margin nor the marker size matters. Without a marker: old 17.2 cm encoder stop.
const float BRIDGE_B_MARKER_MAX_CM=40.0f;
uint8_t bridgeMarkerState=0,bridgeMarkerDebounce=0; // 0 floor, 1 near border, 2 black centre
// V59g: 4x4 exit commit. Centre IR (A3+A4) must see white -> black -> white within
// EXIT_MARKER_MAX_CM of the first marker sample; then the line follower takes over.
const float EXIT_MARKER_MAX_CM=35.0f; // V59m: marker is 18.5 cm long
const unsigned long EXIT_MARKER_TIMEOUT_MS=7000UL;
int exitMarkRow=-1,exitMarkCol=-1;
const float EXIT_LINE_CONFIRM_CM=2.0f; // V59j
float exitLineFrom=-1.0f;
// V59k: the marker's black box must be at least this long along the track (log: a 0.55 cm
// blip passed as W-B-W), and the line search starts only past the exit tile's outer edge.
// V59m (user, measured): white 3.5 cm, black 11.5 cm, white 3.5 cm along the track.
const float EXIT_MARKER_MIN_BLACK_CM=8.0f;  // black box 11.5 cm
const float EXIT_MARKER_MAX_BLACK_CM=16.0f; // longer centre black = the bridge line
const float EXIT_MARKER_MIN_WHITE_CM=2.0f;  // second white band 3.5 cm
float exitIrAtCommit=0,exitBlackFrom=0,exitWhiteFrom=-1.0f;
// V59o: 9x9 entry. bBorderEndCm = line distance where the IR last saw the marker's white border
// (<= 1 of 8 black); the floor test may only pass in the 11.5 cm black box after it.
// bLineYawAvg = gyro yaw averaged along the straight line: the line direction is relative north.
float bBorderEndCm=-1000.0f,bEdgeLineCm=0,bLineYawAvg=0;
int8_t bLineAxis=0; // V59q: grid axis (yaw/90) the average belongs to
uint8_t bBorderSamples=0;bool bYawAvgInit=false;
bool exportLearnedMap();
void showMemoryStatus();
float bridgeInnerStart=0;
const float BRIDGE_B_MAX_AXIS_DEG=12.0f;
const float BRIDGE_B_MAX_RATE_DPS=40.0f;
// IR at the tile edge -> chassis centre is MARKER_FORWARD_CM behind it; stop axle-centred.
const float BRIDGE_B_ENTER_CM=CELL_CM*0.5f+MARKER_FORWARD_CM+TURN_APPROACH_OFFSET_CM; // 17.2 cm
const unsigned long BRIDGE_B_ENTER_TIMEOUT_MS=5000UL;
const uint8_t BRIDGE_FRONT_CLOSE_READINGS=3; // V58: one false echo no longer stops the line
void startMazeB(float offset);
// V59w (user): the 9x9 start is identified ONLY by the IR marker (white 3.5 / black 11.5 /
// white 3.5 cm) and confirmed by a side wall on the left/right ultrasonic. No encoder fallback.
// Each IR sensor (A5 is weak, skipped) tracks the pattern on its own, so the robot may run a
// few cm beside the marker centre. Grey (between B_WHITE_MAX and the B threshold) changes nothing.
const int IR_B_WHITE_MAX=700;             // white border 224-673 (hand-push), ramp grey 700-750
const float B_START_MIN_WHITE_CM=1.0f;    // near border (3.5 cm, shorter if crossed at an angle)
const float B_START_SIDE_WALL_CM=20.0f;   // start-tile side wall seen on L or R
const bool B_START_REQUIRE_SIDE_WALL=true;
uint8_t bIrState[8],bIrDeb[8];bool bIrWhite[8];
float bIrWhiteFrom[8],bIrBlackFrom[8],bIrFarFrom[8];
void resetBStartTracker(float blackFrom,bool onBox){
  for(uint8_t i=0;i<8;i++){
    bIrState[i]=onBox?2:0;bIrDeb[i]=0;bIrWhite[i]=false;
    bIrWhiteFrom[i]=-1.0f;bIrBlackFrom[i]=blackFrom;bIrFarFrom[i]=-1.0f;
  }
}
// Returns the sensor index that completed white -> black (8-16 cm) -> white, else -1.
int8_t updateBStartTracker(float cm){
  for(uint8_t i=0;i<8;i++){
    if(i==5)continue;
    const int v=analogRead(IR_PINS[i]);
    bool w;
    if(v<IR_B_WHITE_MAX)w=true;else if(v>=IR_THRESHOLDS_B[i])w=false;else{bIrDeb[i]=0;continue;}
    if(w==bIrWhite[i]){bIrDeb[i]=0;}
    else if(++bIrDeb[i]>=2){bIrDeb[i]=0;bIrWhite[i]=w;
      if(w){ // black -> white
        if(bIrState[i]==0){bIrState[i]=1;bIrWhiteFrom[i]=cm;}
        else if(bIrState[i]==2){bIrState[i]=3;bIrFarFrom[i]=cm;}
      }else{ // white -> black
        if(bIrState[i]==1){
          if(cm-bIrWhiteFrom[i]>=B_START_MIN_WHITE_CM){bIrState[i]=2;bIrBlackFrom[i]=cm;}
          else bIrState[i]=0;
        }else if(bIrState[i]==3)bIrState[i]=2; // short white gap inside the box: keep the box start
      }
    }
    if(bIrState[i]==3 && bIrWhite[i] && cm-bIrFarFrom[i]>=EXIT_MARKER_MIN_WHITE_CM){
      const float blackLen=bIrFarFrom[i]-bIrBlackFrom[i];
      if(blackLen>=EXIT_MARKER_MIN_BLACK_CM && blackLen<=EXIT_MARKER_MAX_BLACK_CM)return int8_t(i);
      // Too short = noise; too long = board margin. This white may be the near border.
      Serial.print(F("9x9 START MARKER: A"));Serial.print(i);Serial.print(F(" black length rejected cm="));Serial.println(blackLen);
      bIrState[i]=1;bIrWhiteFrom[i]=bIrFarFrom[i];
    }
  }
  return -1;
}
// Side ultrasonic confirmation of the start tile; prints both readings.
bool bStartSidesConfirm(){
  const float l=filteredPing(LEFT_TRIG,LEFT_ECHO),r=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
  const bool ok=(l>0 && l<=B_START_SIDE_WALL_CM)||(r>0 && r<=B_START_SIDE_WALL_CM);
  Serial.print(F("9x9 START SIDES L/R cm="));Serial.print(l);Serial.print('/');Serial.print(r);
  Serial.println(ok?F(" -> side wall confirms start tile"):F(" -> NO side wall"));
  return ok||!B_START_REQUIRE_SIDE_WALL;
}
uint32_t bridgeFollowL0=0,bridgeFollowR0=0,bridgeEdgeL0=0,bridgeEdgeR0=0;
uint8_t bridgeBlackSamples=0,bridgeFrontClose=0;
const int BRIDGE_ENTRY_PWM=50;
const float BRIDGE_ENTRY_MAX_CM=24.0f;
const unsigned long BRIDGE_ENTRY_TIMEOUT_MS=6000UL;
const unsigned long BRIDGE_LOST_TIMEOUT_MS=2000UL;
uint32_t bridgeL0=0,bridgeR0=0,bridgePrevL=0,bridgePrevR=0;
unsigned long bridgeBegin=0,bridgeLastL=0,bridgeLastR=0,bridgePing=0,bridgeLost=0;
float bridgeTargetYaw=0,bridgeMinTravel=0;
uint8_t bridgeStable=0,bridgeSlot=0;
// V59d: in-place gyro rotation onto bridgeTargetYaw before the 4x4 -> line hand-off.
// (turnBy() can't be used here: it refuses to move once destinationReached is set.)
const float BRIDGE_ALIGN_MAX_DEG=20.0f;
bool alignBridgeHeading(){
  const unsigned long t0=millis();unsigned long settle=0;
  while(millis()-t0<2500UL){
    updateGyro();if(!gyroGood||serialAbort()){haltMotors();return false;}
    const float e=bridgeTargetYaw-yawDeg; // + = turn right (same convention as turnBy)
    if(fabs(e)<TURN_ANGLE_TOL_DEG){
      haltMotors();if(!settle)settle=millis();
      if(millis()-settle>TURN_SETTLE_MS)return true;
    }else{
      settle=0;
      if(e>0)drive(TURN_SLOW_PWM,-TURN_SLOW_PWM);else drive(-TURN_SLOW_PWM,TURN_SLOW_PWM);
    }
    delay(3);
  }
  haltMotors();return false;
}
// V59g: called from stopAtFinalWhite() on the first exit-marker sample while entering a
// 4x4 cell. destinationReached makes the interrupted cell move unwind (die()/holdMotion()
// are no-ops then); loop() then runs serviceLineBridge() -> BRIDGE_EXIT_MARKER.
void beginExitMarkerCommit(int r,int c,float irPos){
  exitMarkRow=r;exitMarkCol=c;exitIrAtCommit=irPos;
  destinationReached=done=true;started=false;
  bridgeTargetYaw=heading*90.0f;
  bridgeTargetYaw+=360.0f*roundf((yawDeg-bridgeTargetYaw)/360.0f);
  takeTicks(bridgeL0,bridgeR0);bridgePrevL=bridgeL0;bridgePrevR=bridgeR0;
  bridgeBegin=bridgeLastL=bridgeLastR=millis();bridgePing=0;bridgeSlot=0;bridgeFrontClose=0;
  bridgeMarkerState=bridgeMarkerDebounce=0;exitLineFrom=-1.0f;exitWhiteFrom=-1.0f;
  if(analogRead(IR_PINS[3])>=IR_THRESHOLDS[3] && analogRead(IR_PINS[4])>=IR_THRESHOLDS[4]){
    bridgeMarkerState=2;exitBlackFrom=-EXIT_MARKER_MIN_BLACK_CM; // already on the box: start unknown
    Serial.println(F("EXIT MARKER: commit started on black (box)"));
  }
  bridgeStage=BRIDGE_EXIT_MARKER;
  Serial.print(F("EXIT COMMIT: marker in cell ("));Serial.print(r-START_ROW);Serial.print(',');Serial.print(c-START_COL);
  Serial.println(F("); front echo ignored, confirming white-black-white"));
  printIRRaw();
}
void startLineBridge(float offset){
  haltMotors();
  // Entry is authorized only after a certified, marker-verified, outward-facing exit.
  if(!destinationReached || failed || !gyroGood || !exitVerified ||
     !isExitEdge(rowPos,colPos,heading) || heading!=exitDir ||
     !isfinite(offset) || fabs(offset)>EXIT_PROBE_MAX_OFFSET_CM+1.0f){
    Serial.println(F("LINE HANDOFF HOLD: exit pose not verified"));return;
  }
  bridgeTargetYaw=heading*90.0f;
  bridgeTargetYaw+=360.0f*roundf((yawDeg-bridgeTargetYaw)/360.0f);
  if(fabs(yawDeg-bridgeTargetYaw)>5.0f){
    // V59d: wall steering can leave the robot a few degrees off at the exit.
    // Rotate in place back onto the exit heading (gyro), then start the line search.
    Serial.print(F("LINE HANDOFF: heading error deg="));Serial.println(yawDeg-bridgeTargetYaw,2);
    if(fabs(yawDeg-bridgeTargetYaw)>BRIDGE_ALIGN_MAX_DEG || !alignBridgeHeading()){
      haltMotors();Serial.println(F("LINE HANDOFF HOLD: exit heading not aligned"));return;
    }
    Serial.print(F("LINE HANDOFF: heading corrected, yaw="));Serial.println(yawDeg,2);
  }
  // Do not mistake the black centre of the in-cell white marker for the line.
  // Wait until the IR array is beyond the outer edge of the exit tile.
  bridgeMinTravel=max(0.0f,CELL_CM*0.5f-MARKER_FORWARD_CM-offset+1.0f);
  if(bridgeMinTravel>=BRIDGE_ENTRY_MAX_CM-1.0f){Serial.println(F("LINE HANDOFF HOLD: exit offset too large"));return;}
  takeTicks(bridgeL0,bridgeR0);bridgePrevL=bridgeL0;bridgePrevR=bridgeR0;
  bridgeBegin=bridgeLastL=bridgeLastR=millis();bridgePing=0;bridgeLost=0;bridgeStable=bridgeSlot=0;
  bridgeBlackSamples=bridgeFrontClose=0;
  BridgeLine::turnMode=BridgeLine::NORMAL_MODE;BridgeLine::lastError=0;BridgeLine::lastDirection=0;
  bridgeStage=BRIDGE_ACQUIRE;
  Serial.print(F("4x4 -> LINE: acquire beyond exit marker, minimum travel cm="));Serial.println(bridgeMinTravel);
}
void stopLineBridge(const __FlashStringHelper *message){
  haltMotors();bridgeStage=BRIDGE_OFF;Serial.println(message);
}
void serviceLineBridge(){
  if(serialAbort() || !gyroGood){stopLineBridge(F("LINE STOP: abort or gyro fault"));return;}
  updateGyro();if(!gyroGood){stopLineBridge(F("LINE STOP: gyro fault"));return;}
  unsigned long now=millis();
  // Front checks remain active. At a known open exit/line bridge, no echo is
  // possible; absence of an echo is not clearance. Supervised static course only.
  if(bridgePing==0 || now-bridgePing>=US_SLOT_MS){
    const bool front=(bridgeStage!=BRIDGE_ACQUIRE && bridgeStage!=BRIDGE_EXIT_MARKER) || bridgeSlot%2==0;
    float gap=front?singlePing(FRONT_TRIG,FRONT_ECHO):
      bridgeSlot==1?singlePing(LEFT_TRIG,LEFT_ECHO):singlePing(RIGHT_TRIG,RIGHT_ECHO);
    // Entering the 9x9 start tile, a wall ahead stops the robot at the axle-centred distance.
    const float frontLimit=bridgeStage==BRIDGE_ENTER_B?CORNER_AXLE_FRONT_CM:FRONT_SAFE_GAP_CM;
    const bool close=gap>0 && gap<(front?frontLimit:SIDE_SAFE_GAP_CM);
    if(front)bridgeFrontClose=close?uint8_t(bridgeFrontClose+1):0;
    // Sides stop at once; the front needs consecutive close readings (ramp / false echo).
    if(close && (!front || bridgeFrontClose>=BRIDGE_FRONT_CLOSE_READINGS)){
      Serial.print(front?F("LINE STOP: front close cm="):F("LINE STOP: side close cm="));Serial.println(gap);
      if(bridgeStage==BRIDGE_ENTER_B && front){
        // V59w: a wall ahead may only end the entry if the IR is already on the marker's black
        // box (>= 8 cm after a white border); the position then comes from the box start.
        haltMotors();
        uint32_t l2,r2;takeTicks(l2,r2);
        const float stopCm=((l2-bridgeEdgeL0)/LEFT_TICKS_PER_CM+(r2-bridgeEdgeR0)/RIGHT_TICKS_PER_CM)*0.5f;
        int8_t box=-1;
        for(uint8_t i=0;i<8;i++)if(i!=5 && bIrState[i]==2 && stopCm-bIrBlackFrom[i]>=EXIT_MARKER_MIN_BLACK_CM){box=int8_t(i);break;}
        if(box<0){stopLineBridge(F("9x9 START HOLD: front wall before the IR marker was seen"));return;}
        Serial.print(F("9x9 START MARKER: front wall while on the black box, A"));Serial.println(box);
        if(!bStartSidesConfirm()){stopLineBridge(F("9x9 START HOLD: IR marker but no side wall"));return;}
        bridgeStage=BRIDGE_OFF;
        startMazeB(stopCm-(bIrBlackFrom[box]+5.75f)-MARKER_FORWARD_CM);return;
      }
      stopLineBridge(F("LINE STOP: confirmed close range"));return;
    }
    bridgeSlot=(bridgeSlot+1)%4;bridgePing=millis();updateGyro();
    if(!gyroGood||serialAbort()){stopLineBridge(F("LINE STOP: abort or gyro fault"));return;}
  }
  now=millis();
  if(bridgeStage==BRIDGE_EXIT_MARKER){
    uint32_t l,r;takeTicks(l,r);
    if(l!=bridgePrevL){bridgePrevL=l;bridgeLastL=now;}
    if(r!=bridgePrevR){bridgePrevR=r;bridgeLastR=now;}
    const float cm=((l-bridgeL0)/LEFT_TICKS_PER_CM+(r-bridgeR0)/RIGHT_TICKS_PER_CM)*0.5f;
    const float yerr=bridgeTargetYaw-yawDeg;
    if(now-bridgeBegin>=EXIT_MARKER_TIMEOUT_MS || cm>=EXIT_MARKER_MAX_CM ||
       now-bridgeLastL>STALL_TIMEOUT_MS || now-bridgeLastR>STALL_TIMEOUT_MS || fabs(yerr)>10.0f){
      Serial.print(F("EXIT MARKER: state/cm="));Serial.print(bridgeMarkerState);Serial.print('/');Serial.println(cm);
      stopLineBridge(F("EXIT MARKER HOLD: white-black-white not completed (distance/time/heading/encoder)"));return;
    }
    const bool c3=analogRead(IR_PINS[3])>=IR_THRESHOLDS[3],c4=analogRead(IR_PINS[4])>=IR_THRESHOLDS[4];
    // V59za: white = real white on both centre sensors; grey (neither) changes nothing.
    const bool white=irRealWhite(3)&&irRealWhite(4),black=c3&&c4;
    // V59j: white-black-white ACROSS the array (outer A0,A1,A6,A7 white, centre A3 or A4 black)
    // = the bridge line under the robot. Seen for EXIT_LINE_CONFIRM_CM -> line follower.
    // (Log: the centre stayed black for 30 cm on the line, so along-track W-B-W never finished.)
    // V59l/m: marker along the track (user, 2026-12-09) = white 3.5 cm, black 11.5 cm, white 3.5 cm.
    // Black must last >= EXIT_MARKER_MIN_BLACK_CM, the second white >= EXIT_MARKER_MIN_WHITE_CM.
    // Fallback: centre black much longer than the box with the line pattern across the array
    // (outer A0,A1,A6,A7 white) = already on the bridge line.
    bool across=(c3||c4);
    {const uint8_t outer[4]={0,1,6,7};for(uint8_t k=0;k<4;k++)if(analogRead(IR_PINS[outer[k]])>=IR_THRESHOLDS[outer[k]])across=false;}
    if(!across)exitLineFrom=-1.0f;
    else if(exitLineFrom<0)exitLineFrom=cm;
    bool advance=false;
    if(bridgeMarkerState==0){
      if(white){if(++bridgeMarkerDebounce>=2)advance=true;}else bridgeMarkerDebounce=0;
    }else if(bridgeMarkerState==1){
      if(black){if(++bridgeMarkerDebounce>=2){advance=true;exitBlackFrom=cm;}}else bridgeMarkerDebounce=0;
    }else if(bridgeMarkerState==2){
      // V59v: centre black longer than the box = the bridge line. The outer sensors are no longer
      // required to read white: on the ramp every sensor reads grey (~700-750 > 600), so that check
      // never passed (v59u_run3: centre black for 35 cm -> EXIT MARKER HOLD). Line acquire still
      // waits for a narrow line (1-5 black sensors).
      if(cm-exitBlackFrom>EXIT_MARKER_MAX_BLACK_CM){
        Serial.print(F("EXIT MARKER: on the line, centre black cm="));Serial.println(cm-exitBlackFrom);advance=true;
      }else if(white){
        if(exitWhiteFrom<0)exitWhiteFrom=cm;
        if(cm-exitWhiteFrom>=EXIT_MARKER_MIN_WHITE_CM){
          const float blackLen=exitWhiteFrom-exitBlackFrom;
          if(blackLen<EXIT_MARKER_MIN_BLACK_CM){
            Serial.print(F("EXIT MARKER: black too short cm="));Serial.println(blackLen);
            bridgeMarkerState=1;bridgeMarkerDebounce=0;exitWhiteFrom=-1.0f; // wait for the real box
          }else{
            Serial.print(F("EXIT MARKER: black length cm="));Serial.println(blackLen);advance=true;
          }
        }
      }else exitWhiteFrom=-1.0f;
    }
    if(advance){
      bridgeMarkerDebounce=0;++bridgeMarkerState;
      if(bridgeMarkerState==2)exitWhiteFrom=-1.0f;
      Serial.print(bridgeMarkerState==1?F("EXIT MARKER: white at cm="):bridgeMarkerState==2?F("EXIT MARKER: black at cm="):F("EXIT MARKER: white again (confirmed) at cm="));
      Serial.println(cm);
      if(bridgeMarkerState>=3){
        haltMotors();
        const int er=exitMarkRow,ec=exitMarkCol;const uint8_t id=idAt(er,ec);
        rowPos=uint8_t(er);colPos=uint8_t(ec);
        if(!grid[id].visited){grid[id].visited=1;++visitedCount;}
        markerSeen[id]=true;markerVisitCell=id;observedOpen[id]|=dirBit(heading);exitVerified=true;
        if(exitRow<0)rememberExit(er,ec,heading,true);
        bool saved=false;
        if(isExitEdge(er,ec,heading)){
          if(runAttempt==1)saved=exportLearnedMap() && memory4.finishFirst(learned4,millis()-runStartMs);
          else saved=memory4.finishReplay(runAttempt,millis()-runStartMs);
        }
        Serial.println(saved?F("4x4 EXIT CONFIRMED (white-black-white); ATTEMPT SAVED")
                            :F("4x4 EXIT CONFIRMED (white-black-white); map NOT saved (shortest path not proven)"));
        showMemoryStatus();
        takeTicks(bridgeL0,bridgeR0);bridgePrevL=bridgeL0;bridgePrevR=bridgeR0;
        bridgeBegin=bridgeLastL=bridgeLastR=millis();bridgePing=0;bridgeLost=0;bridgeStable=bridgeSlot=0;
        bridgeBlackSamples=bridgeFrontClose=0;
        // V59k: do not take the marker / tile for the line: search only past the tile's outer edge.
        bridgeMinTravel=max(1.0f,CELL_CM*0.5f-(exitIrAtCommit+cm)+1.0f);
        Serial.print(F("EXIT: IR from cell centre cm="));Serial.print(exitIrAtCommit+cm);
        Serial.print(F("; line search after cm="));Serial.println(bridgeMinTravel);
        if(bridgeMinTravel>=BRIDGE_ENTRY_MAX_CM-2.0f){stopLineBridge(F("EXIT HOLD: IR position on the exit tile unknown"));return;}
        BridgeLine::turnMode=BridgeLine::NORMAL_MODE;BridgeLine::lastError=0;BridgeLine::lastDirection=0;
        bridgeStage=BRIDGE_ACQUIRE;
        Serial.println(F("4x4 -> LINE: acquire the bridge line"));return;
      }
    }
    int trim=constrain((int)roundf(HEADING_KP*yerr-WALL_YAW_RATE_KD*gyroRateDps),-8,8);
    drive(BRIDGE_ENTRY_PWM+trim,BRIDGE_ENTRY_PWM-trim);delay(5);return;
  }
  if(bridgeStage==BRIDGE_ACQUIRE){
    uint32_t l,r;takeTicks(l,r);
    if(l!=bridgePrevL){bridgePrevL=l;bridgeLastL=now;}
    if(r!=bridgePrevR){bridgePrevR=r;bridgeLastR=now;}
    float dl=(l-bridgeL0)/LEFT_TICKS_PER_CM,dr=(r-bridgeR0)/RIGHT_TICKS_PER_CM;
    float travelledCm=(dl+dr)*0.5f;
    float yerr=bridgeTargetYaw-yawDeg;
    if(now-bridgeBegin>=BRIDGE_ENTRY_TIMEOUT_MS || travelledCm>=BRIDGE_ENTRY_MAX_CM ||
       now-bridgeLastL>STALL_TIMEOUT_MS || now-bridgeLastR>STALL_TIMEOUT_MS || fabs(yerr)>7.0f){
      stopLineBridge(F("LINE ACQUIRE HOLD: distance/time/heading/encoder limit"));return;
    }
    int error=0;bool found=BridgeLine::readLine(error);
    uint8_t black=0;for(uint8_t i=0;i<8;i++)if(BridgeLine::sensorBlack[i])++black;
    // Ignore the exit tile; qualify a narrow black line, not a solid black area.
    if(travelledCm>=bridgeMinTravel && found && black>=1 && black<=5){
      if(++bridgeStable>=3){
        BridgeLine::lastError=error;BridgeLine::lastDirection=error<-300?-1:error>300?1:0;
        bridgeStage=BRIDGE_FOLLOW;bridgeLost=0;
        takeTicks(bridgeFollowL0,bridgeFollowR0);bridgeBlackSamples=0;
        Serial.println(F("LINE ACQUIRED: original PD/sharp-corner controller active"));
        bBorderEndCm=-1000.0f;bBorderSamples=0;bYawAvgInit=false;
        return;
      }
    }else bridgeStable=0;
    int trim=constrain((int)roundf(HEADING_KP*yerr-WALL_YAW_RATE_KD*gyroRateDps),-5,5);
    drive(BRIDGE_ENTRY_PWM+trim,BRIDGE_ENTRY_PWM-trim);delay(5);return;
  }
  if(bridgeStage==BRIDGE_ENTER_B){
    // Straight, heading-held drive from the tile edge to the axle-centred pose.
    uint32_t l,r;takeTicks(l,r);
    if(l!=bridgePrevL){bridgePrevL=l;bridgeLastL=now;}
    if(r!=bridgePrevR){bridgePrevR=r;bridgeLastR=now;}
    const float cm=((l-bridgeEdgeL0)/LEFT_TICKS_PER_CM+(r-bridgeEdgeR0)/RIGHT_TICKS_PER_CM)*0.5f;
    const float yerr=bridgeTargetYaw-yawDeg;
    if(now-bridgeBegin>=BRIDGE_B_ENTER_TIMEOUT_MS || now-bridgeLastL>STALL_TIMEOUT_MS ||
       now-bridgeLastR>STALL_TIMEOUT_MS || fabs(yerr)>15.0f){
      stopLineBridge(F("9x9 ENTRY HOLD: time/encoder/heading limit"));return;
    }
    // V58f: follow the start marker: white border -> black centre -> white border.
    // V59n: the 9x9 start tile carries the same marker as the 4x4 exit (user): white 3.5 cm,
    // black 11.5 cm, white 3.5 cm. Use the centre sensors (A3+A4) like the exit stage; the old
    // test needed <= 1 black over all 8 sensors and missed it with the robot 6 deg off the grid.
    // V59t: Section B thresholds; log the centre IR every ~0.5 cm to see the marker on the board.
    // V59w: IR only, every sensor (except A5) tracks white -> black 8-16 cm -> white on its own.
    const int8_t hit=updateBStartTracker(cm);
    {static float lastLogCm=-100.0f;if(cm<lastLogCm)lastLogCm=-100.0f;
     if(cm-lastLogCm>=0.5f){lastLogCm=cm;Serial.print(F("B ENTRY cm="));Serial.print(cm);Serial.print(F(" IR/state:"));
       for(uint8_t i=0;i<8;i++){Serial.print(' ');Serial.print(analogRead(IR_PINS[i]));Serial.print('/');Serial.print(bIrState[i]);}
       Serial.println();}}
    if(hit>=0){
      // Far border: the black centre's midpoint is the tile centre.
      const float centreCm=(bIrBlackFrom[hit]+bIrFarFrom[hit])*0.5f;
      haltMotors();delay(120);updateGyro();
      uint32_t l2,r2;takeTicks(l2,r2);
      const float stopCm=((l2-bridgeEdgeL0)/LEFT_TICKS_PER_CM+(r2-bridgeEdgeR0)/RIGHT_TICKS_PER_CM)*0.5f;
      Serial.print(F("9x9 START MARKER: IR A"));Serial.print(hit);Serial.print(F(" white-black-white, black length cm="));
      Serial.println(bIrFarFrom[hit]-bIrBlackFrom[hit]);
      if(!bStartSidesConfirm()){stopLineBridge(F("9x9 START HOLD: IR marker but no side wall"));return;}
      bridgeStage=BRIDGE_OFF;
      startMazeB(stopCm-centreCm-MARKER_FORWARD_CM);return;
    }
    if(cm>=BRIDGE_B_MARKER_MAX_CM){
      stopLineBridge(F("9x9 START HOLD: IR marker (white-black-white) not seen within 40 cm"));return;
    }
    int trim=constrain((int)roundf(HEADING_KP*yerr-WALL_YAW_RATE_KD*gyroRateDps),-8,8);
    drive(BRIDGE_ENTRY_PWM+trim,BRIDGE_ENTRY_PWM-trim);delay(5);return;
  }
  if(bridgeStage==BRIDGE_FOLLOW){
    BridgeLine::followLine();
    uint8_t black=0;for(uint8_t i=0;i<8;i++)if(BridgeLine::sensorBlack[i])++black;
    // V58: black 9x9 floor reached? Remember where the first black sample was taken.
    {
      uint32_t l,r;takeTicks(l,r);
      const float lineCm=((l-bridgeFollowL0)/LEFT_TICKS_PER_CM+(r-bridgeFollowR0)/RIGHT_TICKS_PER_CM)*0.5f;
      const float axisErr=yawDeg-90.0f*roundf(yawDeg/90.0f);
      const bool straight=BridgeLine::turnMode==BridgeLine::NORMAL_MODE &&
        fabs(axisErr)<=BRIDGE_B_MAX_AXIS_DEG && fabs(gyroRateDps)<=BRIDGE_B_MAX_RATE_DPS;
      // V59o: marker white border (whole array white) and the line's own heading.
      if(black<=1){if(++bBorderSamples>=2)bBorderEndCm=lineCm;}else bBorderSamples=0;
      if(straight && black>=1 && black<=5){
        // V59q: average only the error from the nearest grid axis, restarted when the line turns
        // onto another axis (the raw-yaw average lagged 64 deg behind after the bridge's turns).
        const int8_t axis=int8_t(lroundf(yawDeg/90.0f));
        if(!bYawAvgInit || axis!=bLineAxis){bLineYawAvg=axisErr;bLineAxis=axis;bYawAvgInit=true;}
        else bLineYawAvg+=0.02f*(axisErr-bLineYawAvg);
      }
      if(lineCm>=BRIDGE_B_MIN_LINE_CM && black>=BRIDGE_B_BLACK_SENSORS && straight){
        if(bridgeBlackSamples==0){bridgeEdgeL0=l;bridgeEdgeR0=r;bEdgeLineCm=lineCm;}
        if(bridgeBlackSamples<255)++bridgeBlackSamples;
        const float blackCm=((l-bridgeEdgeL0)/LEFT_TICKS_PER_CM+(r-bridgeEdgeR0)/RIGHT_TICKS_PER_CM)*0.5f;
        if(bridgeBlackSamples>=BRIDGE_B_BLACK_SAMPLES && blackCm>=BRIDGE_B_BLACK_CM){
          // The bridge runs along a grid axis: snap the yaw frame so the 9x9 entry
          // direction is relative north (heading 0) with yaw ~0.
          haltMotors();updateGyro();
          // V59o: the straight line IS the grid axis; gyro drift over the bridge (log: -6.3 deg)
          // must not be steered out. Make the averaged line heading exactly relative north.
          const float drift=(bYawAvgInit && lroundf(yawDeg/90.0f)==bLineAxis)?bLineYawAvg:axisErr;
          yawDeg-=90.0f*roundf(yawDeg/90.0f)+drift;
          heading=0;bridgeTargetYaw=0.0f;
          bridgeStage=BRIDGE_ENTER_B;bridgeBegin=bridgeLastL=bridgeLastR=millis();
          bridgePrevL=l;bridgePrevR=r;bridgeFrontClose=0;bridgeMarkerState=bridgeMarkerDebounce=0;
          exitWhiteFrom=-1.0f;
          Serial.print(F("9x9 FLOOR DETECTED after line cm="));Serial.print(lineCm);
          Serial.print(F("; line heading drift deg="));Serial.print(drift);
          Serial.print(F("; yaw now "));Serial.println(yawDeg);
          printIRRaw(); // V59t
          resetBStartTracker(0.0f,false); // V59w
          // V59o: black right after the marker's white border = inside the 11.5 cm black box.
          if(bEdgeLineCm-bBorderEndCm<=4.0f){
            bridgeMarkerState=2;bridgeInnerStart=bBorderEndCm-bEdgeLineCm; // box start, edge-origin cm
            resetBStartTracker(bridgeInnerStart,true); // V59w: box length still checked (8-16 cm)
            Serial.print(F("9x9 START MARKER: floor test inside the black box; box started cm="));Serial.println(bridgeInnerStart);
          }
          return;
        }
      }else bridgeBlackSamples=0;
    }
    // Original lost-line search is retained but cannot run indefinitely.
    if(black==0){if(!bridgeLost)bridgeLost=now;else if(now-bridgeLost>=BRIDGE_LOST_TIMEOUT_MS){
      stopLineBridge(F("LINE LOST: stopped before the 9x9 floor was detected"));return;
    }}else bridgeLost=0;
    if(traceEnabled)BridgeLine::printSensorStatus();delay(5);
  }
}

void closeGraphBoundary();
bool exportLearnedMap();
void showMemoryStatus();
// True only after full, valid map and white confirmation.
bool completeFirstAtVerifiedMarker(){
  if(runAttempt!=1 || !exitVerified ||
     !isExitEdge(rowPos,colPos,heading) || failed)return false;
  haltMotors();delay(60);updateGyro();
  if(!gyroGood||serialAbort())return false;
  uint32_t l,r;takeTicks(l,r);
  float dl=(l-markerL0)/LEFT_TICKS_PER_CM,dr=(r-markerR0)/RIGHT_TICKS_PER_CM;
  float off=markerOffset+(dl+dr)*0.5f;
  if(fabs(dl-dr)>1.0f || fabs(off)>EXIT_PROBE_MAX_OFFSET_CM+1.0f)return false;
  if(!exportLearnedMap())return false;
  cellOffsetCm=off;
  if(!memory4.finishFirst(learned4,millis()-runStartMs)){die(F("EEPROM commit failed"));return true;}
  destinationReached=done=true;started=false;
  Serial.println(F("SHORTEST PROVEN; WHITE EXIT CONFIRMED; ATTEMPT SAVED"));showMemoryStatus();
  startLineBridge(cellOffsetCm);
  return true;
}
void markerSearchCreep(); // V59s: used by the boundary probe
int localBoundaryCandidate(){
  if(mazeB || runAttempt!=1 || routeActive || exitRow>=0)return -1;
  uint8_t id=idAt(rowPos,colPos);
  for(uint8_t k=0;k<4;k++){
    uint8_t d=(heading+k)&3;
    if((observedOpen[id]&dirBit(d)) && !(boundaryProbed[id]&dirBit(d)) &&
       !possibleCell(int(rowPos)+DR[d],int(colPos)+DC[d]))return d;
  }
  return -1;
}
// Face a positively measured outer opening without changing the graph. Probe
// only the calibrated IR window, then undo the advance if exploration remains.
// Return false on a real motion fault; never count a probe as another tile.
bool probeLocalBoundary(uint8_t d){
  uint8_t id=idAt(rowPos,colPos);
  boundaryProbed[id]|=dirBit(d);
  probeDirection=d;liveOpenMask|=dirBit(d);
  bool turned=face(d);probeDirection=-1;liveOpenMask&=uint8_t(~dirBit(d));
  if(!turned){
    if(failed||motionHold)return false;
    Serial.println(F("BOUNDARY PROBE: turn unavailable; resume internal exploration"));return true;
  }
  float f=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
  if(serialAbort()||!gyroGood)return false;
  // V59s: the end point is identified by the IR only. Outside the maze the front sees people /
  // objects (random or no echoes), so the echo never decides here. A real wall echo still
  // stops the forward creep below (shift front checks stay active).
  if(f<=0 || f>=FRONT_WALL_DETECT_CM-cellOffsetCm)observedOpen[id]|=dirBit(d);
  Serial.println(F("BOUNDARY: check the end-point pattern with the IR (front echo not used)"));
  if(checkStationaryMarker())return !failed;
  // The IR may sit on the black box after arrival: creep forward inside the cell to reach the white band.
  if(!markerSeen[id])markerSearchCreep();
  if(failed||motionHold)return false;
  if(markerSeen[id] && exitRow<0 && !mazeB && runAttempt==1 && heading==d){
    // Facing the exit with the pattern confirmed by the IR: commit (W-B-W, then the line).
    Serial.println(F("END POINT CONFIRMED BY IR: commit exit"));
    beginExitMarkerCommit(rowPos,colPos,cellOffsetCm+MARKER_FORWARD_CM);return true;
  }
  if(markerSeen[id] && exitRow<0 && rememberExit(rowPos,colPos,d,true)){
    Serial.println(F("OPEN EXIT CONFIRMED BY IN-CELL IR"));return !failed;
  }
  if(isExitEdge(rowPos,colPos,d))return !failed;
  Serial.println(F("BOUNDARY: no in-cell marker evidence; do not travel outside grid"));
  return true;
}
// Exploration does not know the next turn before scanning the destination;
// approach ordinary internal cells at the axle-centred position. Straight
// continuation automatically uses the retained offset. Preserve known marker
// approaches and the original last-cell exception. Replay knows the next turn.
float plannedArrivalOffset(uint8_t d,uint8_t count){
  int r=int(rowPos)+count*DR[d],c=int(colPos)+count*DC[d];
  if(finalCellProbe||exitProbe||boundaryProbe||!possibleCell(r,c)||
     (r==exitRow&&c==exitCol)||markerSeen[idAt(r,c)])return 0.0f;
  if(!routeActive)return TURN_APPROACH_OFFSET_CM;
  uint8_t nextIndex=routeIndex+count;
  if(nextIndex<plannedRoute.length && plannedRoute.direction[nextIndex]!=d)
    return TURN_APPROACH_OFFSET_CM;
  return 0.0f;
}
bool goCell(uint8_t d){
  if(!isOpen(rowPos,colPos,d))return false;
  if(heading!=d)return false;
  updateGyro();
  // If the preceding wall stop was short, preserve actual displacement.
  float target=CELL_CM-cellOffsetCm;
  exitInterruptedMove=false;movingMarkerCell=255;
  markerForward=true;markerOffset=cellOffsetCm;takeTicks(markerL0,markerR0);
  cellMoveActive=true;closeBypass=false;closeRecoveryUsed=false;
  bool moved=driveDistanceCm(target,plannedArrivalOffset(d,1));markerForward=false;
  cellMoveActive=false;closeBypass=false;
  if(moved && closeRecoveryUsed)needRecentre=true; // V59c
  if(!moved && exitInterruptedMove && !failed){
    exitInterruptedMove=false;
    // No cell coordinate, traversal count or replay index is advanced.
    if(completeFirstAtVerifiedMarker())return !failed;
    if(!recoverInterruptedExit()){holdMotion(F("Exit retreat unsafe or pose uncertain"));return false;}
    return true;
  }
  if(!moved)return false;
  markTraversed(rowPos,colPos,d);
  rowPos=uint8_t(int(rowPos)+DR[d]);colPos=uint8_t(int(colPos)+DC[d]);
  ++completedMoves;
  markerVisitCell=movingMarkerCell==idAt(rowPos,colPos)?movingMarkerCell:255;
  movingMarkerCell=255;
  inferredStartRear=false;
  minRow=min(minRow,int(rowPos));maxRow=max(maxRow,int(rowPos));
  minCol=min(minCol,int(colPos));maxCol=max(maxCol,int(colPos));
  return true;
}

// Certified-route straight batching (including Attempt 1 return). Never roll into the marker cell or over
// an unknown edge. Require measured clearance across the whole planned run.
uint8_t replayBatchLength(uint8_t d,float clearance){
  if(runAttempt<1||!routeActive||heading!=d||routeIndex>=plannedRoute.length)return 1;
  uint8_t count=0;int r=rowPos,c=colPos;
  for(uint8_t k=routeIndex;k<plannedRoute.length&&count<3;k++){
    if(plannedRoute.direction[k]!=d||!isOpen(r,c,d))break;
    int nr=r+DR[d],nc=c+DC[d];if(nr==exitRow&&nc==exitCol)break;
    if(clearance < (count+1)*CELL_CM-cellOffsetCm+FRONT_SAFE_GAP_CM+2.0f)break;
    count++;r=nr;c=nc;
  }
  return count>=2?count:1;
}
bool goReplayBatch(uint8_t d,uint8_t n){
  if(n<2||n>3||runAttempt<1||!routeActive||heading!=d)return false;
  int r=rowPos,c=colPos;
  for(uint8_t k=0;k<n;k++){
    if(routeIndex+k>=plannedRoute.length||plannedRoute.direction[routeIndex+k]!=d||!isOpen(r,c,d))return false;
    r+=DR[d];c+=DC[d];if(r==exitRow&&c==exitCol)return false;
  }
  rollingCells=n;markerForward=true;markerOffset=cellOffsetCm;movingMarkerCell=255;exitInterruptedMove=false;
  Serial.print(F("ROLLING REPLAY: straight cells="));Serial.println(n);
  cellMoveActive=true;closeBypass=false;closeRecoveryUsed=false;
  bool ok=driveDistanceCm(n*CELL_CM-cellOffsetCm,plannedArrivalOffset(d,n));markerForward=false;rollingCells=1;
  cellMoveActive=false;closeBypass=false;
  if(!ok)return false;
  if(closeRecoveryUsed)needRecentre=true; // V59c
  for(uint8_t k=0;k<n;k++){
    markTraversed(rowPos,colPos,d);rowPos=uint8_t(int(rowPos)+DR[d]);colPos=uint8_t(int(colPos)+DC[d]);
    if(!grid[idAt(rowPos,colPos)].visited){grid[idAt(rowPos,colPos)].visited=1;++visitedCount;}
    ++completedMoves;
  }
  markerVisitCell=movingMarkerCell=255;return true;
}

// V59c: CENTRE RECOVERY after a close-wall recovery. In the next cell, if the scan shows
// the robot > 1 cm off the centre line with both side walls visible and room ahead:
// turn 35 deg toward the centre, drive the short diagonal, turn back to the grid
// heading, then reverse the along-track gain along the traversed rear passage.
// Returns true if anything moved (the caller rescans the cell).
const float RECENTRE_MIN_CM=1.0f;
const float RECENTRE_ANGLE_DEG=35.0f;
const float RECENTRE_FRONT_MIN_CM=14.0f; // front echo needed for the ~5 cm diagonal advance
bool recentreAfterClose(){
  needRecentre=false;
  if(failed||motionHold||!gyroGood||!scanStillFresh())return false;
  const bool lw=scanLeftCm>0 && scanLeftCm<SIDE_FOLLOW_CM, rw=scanRightCm>0 && scanRightCm<SIDE_FOLLOW_CM;
  const float lat=scanLateralCm();
  if(mazeB){
    // V59zb: two walls -> equal gaps (|L-R|/2 >= 1 cm triggers); one wall -> outside 4.5-5.5 cm.
    if(!lw && !rw)return false;
    if(lw && rw){if(fabs(lat)<B_TWO_WALL_CENTRE_CM)return false;}
    else if(fabs(lat)<=B_ONE_WALL_BAND_CM)return false;
    Serial.print(F("9x9 CENTRE: L/R cm="));Serial.print(scanLeftCm,2);Serial.print('/');Serial.print(scanRightCm,2);
    if(lw && rw){Serial.print(F(" corridor cm="));Serial.print(scanLeftCm+scanRightCm+14.0f,1);}
    Serial.println();
  }else if(!lw || !rw || fabs(lat)<RECENTRE_MIN_CM)return false;
  if(scanFrontCm<RECENTRE_FRONT_MIN_CM){Serial.println(F("CENTRE RECOVERY SKIPPED: front too close or unknown"));return false;}
  const float a=radiansLocal(RECENTRE_ANGLE_DEG);
  const float diag=fabs(lat)/sinf(a);
  const float angle=lat>0?-RECENTRE_ANGLE_DEG:RECENTRE_ANGLE_DEG; // right of centre -> turn left
  Serial.print(F("CENTRE RECOVERY: side offset cm="));Serial.print(lat,2);
  Serial.print(F(" diagonal cm="));Serial.println(diag,2);
  haltMotors();
  if(!turnBy(angle,true,false)){
    if(failed||!gyroGood)return true;
    if(!turnBy(0.0f,false,true)){holdMotion(F("Centre recovery: heading not restored"));return true;}
    Serial.println(F("CENTRE RECOVERY: turn blocked; back on grid heading, skip"));return true;
  }
  delay(TURN_PAUSE_MS);updateGyro();
  uint32_t l0,r0,l1,r1;takeTicks(l0,r0);
  const bool shifted=shiftForTurn(diag,true,false,0.0f); // uturnControl: hold the 35 deg yaw
  takeTicks(l1,r1);
  const float moved=((l1-l0)/LEFT_TICKS_PER_CM+(r1-r0)/RIGHT_TICKS_PER_CM)*0.5f;
  if(failed||!gyroGood)return true;
  delay(TURN_PAUSE_MS);updateGyro();
  if(!turnBy(0.0f,true,true)){if(!failed)holdMotion(F("Centre recovery: return to grid heading failed"));return true;}
  cellOffsetCm+=moved*cosf(a);
  if(!shifted)Serial.println(F("CENTRE RECOVERY: diagonal stopped early; using encoder distance"));
  // Undo the forward gain so the next turn keeps its normal short alignment.
  const float back=cellOffsetCm-(-AXLE_OFFSET_CM);
  if(back>=0.5f && wasTraversed(rowPos,colPos,opp(heading))){
    delay(TURN_PAUSE_MS);updateGyro();
    takeTicks(l0,r0);
    shiftForTurn(-min(back,moved*cosf(a)),false,true,0.0f);
    takeTicks(l1,r1);
    if(failed||!gyroGood)return true;
    cellOffsetCm-=((l1-l0)/LEFT_TICKS_PER_CM+(r1-r0)/RIGHT_TICKS_PER_CM)*0.5f;
  }
  scanSidesValid=false;
  Serial.print(F("CENTRE RECOVERY DONE: along offset cm="));Serial.println(cellOffsetCm,2);
  return true;
}
// V59zb (9x9 only): after each cell scan, (1) turn in place back to the grid heading if the
// robot is > B_HEADING_FIX_DEG off (v59za_run2: 14-15 deg after a wall recovery -> every move
// and shift stopped at the 15 deg limit), then (2) re-centre sideways (recentreAfterClose()).
// Returns true if the robot moved; loop() then rescans the cell. At most B_ALIGN_PER_CELL per cell.
bool bAlignInCell(){
  if(!mazeB||failed||motionHold||!gyroGood||startupRecoveryPending)return false;
  if(bAlignMoves!=completedMoves){bAlignMoves=completedMoves;bAlignCount=0;}
  if(bAlignCount>=B_ALIGN_PER_CELL)return false;
  float e=yawDeg-heading*90.0f;e-=360.0f*roundf(e/360.0f);
  if(fabs(e)>B_HEADING_FIX_DEG){
    ++bAlignCount;
    Serial.print(F("9x9 HEADING FIX: yaw error deg="));Serial.println(e,2);
    haltMotors();
    if(!turnBy(0.0f,true,true)){
      if(failed||!gyroGood)return true;
      Serial.println(F("9x9 HEADING FIX: turn guard stopped it; continue"));
    }
    scanSidesValid=false;return true;
  }
  if(!scanStillFresh())return false;
  ++bAlignCount;
  return recentreAfterClose();
}

// Turn using the original compensated turn. Do not write an open edge before
// obtaining a positive front scan or checking the unique connected last cell.
// Return true when an inspection was attempted (success or real fault).
// V57d: a side that stayed completely silent on >=2 aligned scans of this visit,
// leading to an unvisited cell, is inspected right away (slow entry, IR active)
// instead of only after the other 15 cells. Typical case: looking through the
// corner exit tile out of the open end of the maze.
const uint8_t NO_ECHO_SCANS=2;
int noEchoSideCandidate(){
  if(mazeB||runAttempt!=1||routeActive||startupRecoveryPending||failed||completedMoves==0)return -1;
  const uint8_t id=idAt(rowPos,colPos);
  if(noEchoCell!=id||!noEchoOthersValid||lastStationaryFront<=0)return -1;
  const uint8_t sides[2]={uint8_t((heading+3)&3),uint8_t((heading+1)&3)}; // left first
  for(uint8_t k=0;k<2;k++){
    const uint8_t d=sides[k];
    const int nr=int(rowPos)+DR[d],nc=int(colPos)+DC[d];
    if(noEchoCount[d]<NO_ECHO_SCANS||!(liveUnknownMask&dirBit(d))||(grid[id].known&dirBit(d)))continue;
    if(!possibleCell(nr,nc)||grid[idAt(nr,nc)].visited||(finalProbeTried[id]&dirBit(d)))continue;
    Serial.print(F("NO-ECHO SIDE: silent on "));Serial.print(noEchoCount[d]);
    Serial.print(F(" scans, possible open end; inspect dir="));Serial.println(DIR_LABEL[d]);
    return d;
  }
  return -1;
}
// V58c: an unknown side (no valid echo after the rescans) that leads to an unvisited
// cell on the way to the flood targets is inspected NOW, instead of only after
// everything else is explored. Order: left, front, right (same as the tie-break).
uint8_t chooseFloodTargets();
void floodFromTargets(bool robotStrict);
int unknownSideToInspect(){
  if(!exploring()||routeActive||startupRecoveryPending||failed||(mazeB&&bGoalRoute))return -1;
  if(!liveUnknownMask || !chooseFloodTargets())return -1;
  floodFromTargets(false); // optimistic: unknown edges count as open
  const uint8_t id=idAt(rowPos,colPos);
  const uint8_t order[3]={uint8_t((heading+3)&3),heading,uint8_t((heading+1)&3)};
  for(uint8_t k=0;k<3;k++){
    const uint8_t d=order[k],bit=dirBit(d);
    const int r=int(rowPos)+DR[d],c=int(colPos)+DC[d];
    if(!possibleCell(r,c)||isExitEdge(rowPos,colPos,d))continue;
    if((grid[id].known&bit)||!(liveUnknownMask&bit)||(finalProbeTried[id]&bit))continue;
    const uint8_t n=idAt(r,c);
    if(grid[n].visited || floodDist[n]>=floodDist[id])continue; // not on the way
    Serial.print(F("UNKNOWN SIDE: leads to unvisited cell; inspect dir="));Serial.println(DIR_LABEL[d]);
    return d;
  }
  return -1;
}
// V59d (4x4 only): after entering a cell through an unknown / no-echo passage, the IR
// may not yet have crossed the end-point pattern. Creep forward in small slow steps
// while the IR stays inside this cell (IR <= MARKER_CELL_HALF_WINDOW_CM past the
// centre), checking the IR while stopped after each step. Stops at once on a pattern.
const float MARKER_SEARCH_STEP_CM=1.5f;
void markerSearchCreep(){
  const uint8_t id=idAt(rowPos,colPos);
  if(mazeB||runAttempt!=1||routeActive||exitRow>=0||markerSeen[id]||failed||motionHold||!gyroGood)return;
  float room=MARKER_CELL_HALF_WINDOW_CM-MARKER_FORWARD_CM-cellOffsetCm;
  if(room<0.5f)return;
  const float startOffset=cellOffsetCm;
  Serial.print(F("MARKER SEARCH: creep forward up to cm="));Serial.println(room,2);
  if(checkStationaryMarker()||markerSeen[id]){Serial.println(F("MARKER SEARCH: pattern found"));return;}
  while(room>=0.5f && !markerSeen[id] && !failed && !motionHold){
    const float step=min(MARKER_SEARCH_STEP_CM,room);
    uint32_t l0,r0,l1,r1;takeTicks(l0,r0);
    const bool ok=shiftForTurn(step,false,false,0.0f);
    takeTicks(l1,r1);
    const float moved=((l1-l0)/LEFT_TICKS_PER_CM+(r1-r0)/RIGHT_TICKS_PER_CM)*0.5f;
    cellOffsetCm+=moved;room-=moved;
    if(!ok||!gyroGood||moved<0.2f)break;
    delay(60);updateGyro();
    if(checkStationaryMarker())break;
  }
  // Return along the just-driven path so the next turn keeps its normal short alignment.
  const float crept=cellOffsetCm-startOffset;
  if(crept>=0.5f && !failed && !motionHold && gyroGood && wasTraversed(rowPos,colPos,opp(heading))){
    uint32_t l0,r0,l1,r1;takeTicks(l0,r0);
    shiftForTurn(-crept,false,true,0.0f);
    takeTicks(l1,r1);
    cellOffsetCm-=((l1-l0)/LEFT_TICKS_PER_CM+(r1-r0)/RIGHT_TICKS_PER_CM)*0.5f;
  }
  scanSidesValid=false; // the robot moved: next move pings fresh
  Serial.print(markerSeen[id]?F("MARKER SEARCH: pattern found; offset cm="):F("MARKER SEARCH: no pattern in this cell; offset cm="));
  Serial.println(cellOffsetCm,2);
}
bool inspectUnresolvedPassage(int forced=-1){
  if(!exploring()||routeActive||startupRecoveryPending||failed)return false;
  uint8_t id=idAt(rowPos,colPos),source=255;
  int unique=forced>=0?-1:lastCellEntrance(source);
  // A forced no-echo side gets the same slow, IR-active no-echo entry as the unique last cell.
  bool atUnique=forced>=0 || (unique>=0 && source==id && !(finalProbeTried[id]&dirBit(unique)));
  int d=forced>=0?forced:atUnique?unique:localUnknownInspection();
  if(d<0)return false;
  uint8_t diff=(d-heading)&3;
  if(diff==2)return false; // don't use unverified rear for a U-turn
  finalProbeTried[id]|=dirBit(d);
  // V58c: every unknown-side inspection may use the no-echo entry (slow, IR active).
  // It is still refused unless finalCellEchoOK(): aligned within 6 deg, sides clear,
  // and at least one side echo (sensors proven working).
  finalCellProbe=true;
  finalCellNoEcho=lastStationaryFront>0 || diff==0;
  Serial.print(F("UNKNOWN PASSAGE: face and inspect dir="));Serial.println(DIR_LABEL[d]);
  if(diff && !turnWithPositionCompensation(diff==1?90.0f:-90.0f)){
    finalCellProbe=finalCellNoEcho=false;
    if(failed||motionHold)return true;
    Serial.println(F("UNKNOWN PASSAGE: turn unavailable"));return true;
  }
  heading=d;delay(TURN_PAUSE_MS);updateGyro();
  float f=-1;bool allMissing=true;
  for(uint8_t k=0;k<SCAN_RETRIES;k++){
    f=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
    // V59zc: "silent" = no ping closer than the wall threshold. A stray FAR echo (v59zb_run2: one 35 cm
    // ping among 15 silent ones at the open end) is open-side evidence, not a wall; it used to block
    // the entry into the exit cell. Any near echo still blocks it.
    allMissing=allMissing&&!lastScanNearEcho;
    if(serialAbort()||!gyroGood){finalCellProbe=finalCellNoEcho=false;return true;}
    if(f>0)break;
  }
  bool measured=f>=FRONT_WALL_DETECT_CM-cellOffsetCm;
  if(f>0 && !measured){
    finalCellProbe=finalCellNoEcho=false;
    recordObservation(d,f,FRONT_WALL_DETECT_CM-cellOffsetCm);
    Serial.println(F("UNKNOWN PASSAGE: front confirmed wall"));return true;
  }
  float l=filteredPing(LEFT_TRIG,LEFT_ECHO),r=filteredPing(RIGHT_TRIG,RIGHT_ECHO);
  float e=yawDeg-heading*90.0f;e-=360.0f*roundf(e/360.0f);
  if(!measured && !(allMissing && finalCellEchoOK(e,l,r))){
    finalCellProbe=finalCellNoEcho=false;
    Serial.println(F("UNKNOWN PASSAGE: no verified entrance; rescan other paths"));return true;
  }
  if(measured){observedOpen[id]|=dirBit(d);finalCellNoEcho=false;
    nextFrontClearCm=lastScanClearCount>=2 && !lastScanNearEcho?
      max(0.0f,lastScanMinEcho-FRONT_SAFE_GAP_CM-1.0f):0.0f;
  }
  // Tentative graph edge only, not a visit or an EEPROM commit. The connected
  // 16-cell assumption establishes the sole remaining entrance in a static maze.
  // V58d: a no-echo side is an observed opening as well, so the marker rules
  // (stationary below, and markedExitDirection() during the move) can use it.
  observedOpen[id]|=dirBit(d);
  setEdge(rowPos,colPos,d,false);liveOpenMask=dirBit(d);
  if(checkStationaryMarker()){finalCellProbe=finalCellNoEcho=false;return true;}
  // V58d: the 4x4 marker (black box, thin white outline) is INSIDE the exit cell. An open
  // side of the marker cell on the maze edge is the exit: record it, never drive out of
  // the maze through it (that used to end on the white bridge and stop).
  if(!mazeB && exitRow<0 && (markerSeen[id]||markerVisitCell==id) &&
     exitConsistent(rowPos,colPos,d) && rememberExit(rowPos,colPos,d,true)){
    finalCellProbe=finalCellNoEcho=false;
    Serial.println(F("MARKER CELL + OPEN SIDE: exit recorded; stay inside the maze"));return true;
  }
  if(isExitEdge(rowPos,colPos,d)||!possibleCell(int(rowPos)+DR[d],int(colPos)+DC[d])){
    finalCellProbe=finalCellNoEcho=false;return true;
  }
  Serial.println(measured?F("UNKNOWN PASSAGE CONFIRMED: enter cell"):F("NO-ECHO PASSAGE: no wall echo; enter slowly, check IR"));
  bool moved=goCell(d);
  if(moved && !failed && !motionHold)markerSearchCreep(); // V59d (slow probe flags still set)
  finalCellProbe=finalCellNoEcho=false;
  if(!moved && !failed && !motionHold)holdMotion(F("Last-cell inspection movement failed; pose uncertain"));
  return true;
}
void printMap(){
  Serial.print(F("RELATIVE MAP "));Serial.print(ROWS);Serial.print('x');Serial.print(COLS);
  Serial.print(F(": S=start, R=robot, G=9x9 finish, ?=unknown; physical maze is "));
  Serial.print(MAZE_SIZE);Serial.print('x');Serial.println(MAZE_SIZE);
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
      else if(int(r)==goalRow && int(c)==goalCol)Serial.print(F(" G "));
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
  startupScan.valid=false;
  float f=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM,'F');
  startupScan.fSilent=lastScanAllMissing;startupScan.rangeF=stationaryOpeningRange();
  float l=scanPassage(LEFT_TRIG,LEFT_ECHO,WALL_DETECT_CM,'L');
  startupScan.lSilent=lastScanAllMissing;startupScan.rangeL=stationaryOpeningRange();
  float r=scanPassage(RIGHT_TRIG,RIGHT_ECHO,WALL_DETECT_CM,'R');
  startupScan.rSilent=lastScanAllMissing;startupScan.rangeR=stationaryOpeningRange();
  if(serialAbort() || !gyroGood)return false;
  WallRecovery startupRecovery={};
  bool initialRetry=false;
  if(wallIssue(startupRecovery,l,r)==WALL_HARD){
    Serial.println(F("START CLOSE WALL: recheck before first forward recovery"));
    // V59f: the sides are now single-ping rechecks; no silence/opening credit from them.
    startupScan.lSilent=startupScan.rSilent=false;startupScan.rangeL=startupScan.rangeR=0;
    if(recheckWallPair(l,r) || (!failed && gyroGood && recheckWallPair(l,r)) || (!failed && gyroGood && recheckWallPair(l,r))){
      if(!updateWallRecovery(startupRecovery,l,r))return false;
    }else{
      if(serialAbort() || !gyroGood)return false;
      // Never infer a clear front from the open opposite side reading.
      f=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM,'F');
      startupScan.fSilent=lastScanAllMissing;startupScan.rangeF=stationaryOpeningRange();
      if(serialAbort() || !gyroGood)return false;
      if(!startupCanDeferRecovery(f,l,r)){
        Serial.println(F("START RECOVERY STOP: no confirmed forward recovery corridor"));return false;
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
  // V59f (F): keep these readings for the first cell scan (used only if nothing moves).
  startupScan.f=f;startupScan.l=l;startupScan.r=r;
  takeTicks(startupScan.tl,startupScan.tr);startupScan.valid=true;
  return gyroGood && !serialAbort();
}

// =============== V58: 9x9 EEPROM RECORD ===============
// One record after the 4x4 slots (2048..3071). Stores the 9x17 relative frame as
// one byte per cell: known nibble | wall nibble << 4. The magic byte is written
// last, so a power cut mid-write leaves the old record invalid, never half-valid.
namespace MazeMemory9 {
constexpr int BASE=3072;
constexpr uint8_t MAGIC=0x39, VERSION=1;
// Layout: MAGIC, VERSION, startCol, goalRow, goalCol, length, elapsedMs(4), cells[153], crc
constexpr int CELLS=BASE+10, CRC=CELLS+N_CELLS, END=CRC+1;
uint8_t crcOfRecord(){
  uint8_t crc=0;
  for(int a=BASE+1;a<CRC;a++){crc^=EEPROM.read(a);crc=uint8_t((crc<<1)|(crc>>7));}
  return crc;
}
bool valid(){
  return EEPROM.length()>=END && EEPROM.read(BASE)==MAGIC && EEPROM.read(BASE+1)==VERSION &&
         EEPROM.read(CRC)==crcOfRecord();
}
bool save(uint8_t startCol,uint8_t gRow,uint8_t gCol,uint8_t length,uint32_t elapsed){
  if(EEPROM.length()<END)return false;
  EEPROM.update(BASE,0);
  EEPROM.update(BASE+1,VERSION);EEPROM.update(BASE+2,startCol);
  EEPROM.update(BASE+3,gRow);EEPROM.update(BASE+4,gCol);EEPROM.update(BASE+5,length);
  EEPROM.put(BASE+6,elapsed);
  for(uint16_t i=0;i<N_CELLS;i++)EEPROM.update(CELLS+i,uint8_t((grid[i].known&0x0f)|((grid[i].wall&0x0f)<<4)));
  EEPROM.update(CRC,crcOfRecord());
  EEPROM.update(BASE,MAGIC);
  return valid();
}
void reset(){if(EEPROM.length()>=END)EEPROM.update(BASE,0);}
} // namespace MazeMemory9

// Called by the line follower once the robot is centred on the 9x9 start tile.
void startMazeB(float offset){
  configureMazeB();
  resetGrid();
  mazeB=true;
  // Entered through the only opening (rear, S). Row 9 is outside the frame, so the
  // planner never uses it; leaving it "unknown" keeps the tested start-corner turn
  // (reverse allowed) instead of the strict walled-rear planner.
  cellOffsetCm=offset;startupRecoveryPending=false;needRecentre=false;
  bAlignMoves=0xFFFF;bAlignCount=0; // V59zb
  started=true;
  Serial.print(F("9x9 START: exploring; entry offset cm="));Serial.println(offset);
}
void printMap();
void finishMazeB(){
  haltMotors();
  // IR is ~4.7 cm ahead of the chassis centre at the axle-centred stop: still on the tile.
  uint8_t white=0;
  for(uint8_t k=0;k<FINAL_WHITE_SAMPLES;k++){if(readMarkerSignature()==1)++white;delay(FINAL_WHITE_SAMPLE_MS);}
  if(white<FINAL_WHITE_SAMPLES)Serial.println(F("9x9 FINISH WARNING: tile not all-white on arrival; check IR/position"));
  const uint32_t elapsed=millis()-runStartMs;
  const bool saved=MazeMemory9::save(START_COL,goalRow,goalCol,bShortest,elapsed);
  destinationReached=true;done=true;started=false;
  Serial.print(F("9x9 FINISH REACHED. Shortest="));Serial.print(bShortest);
  Serial.print(F(" cells; total run ms="));Serial.println(elapsed);
  Serial.println(saved?F("9x9 MAP SAVED TO EEPROM"):F("9x9 EEPROM SAVE FAILED"));
  printMap();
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
  if(MazeMemory9::valid()){
    Serial.print(F("9x9 saved: shortest="));Serial.print(EEPROM.read(MazeMemory9::BASE+5));
    Serial.print(F(" cells; finish (relative)="));Serial.print(int(EEPROM.read(MazeMemory9::BASE+3))-8);
    Serial.print(',');Serial.println(int(EEPROM.read(MazeMemory9::BASE+4))-int(EEPROM.read(MazeMemory9::BASE+2)));
  }else Serial.println(F("9x9 not saved"));
}
void stoppedCommands(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='r'||ch=='R'){
      MazeMemory9::reset();
      Serial.println(memory4.reset()?F("4x4 + 9x9 EEPROM cleared; reposition and restart"):F("4x4 reset failed"));
      showMemoryStatus();
    }else if(ch=='s'||ch=='S')showMemoryStatus();
    else if(ch=='i'||ch=='I')printIRRaw();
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
    if(!markerSeen[idAt(r,c)] || !(observedOpen[idAt(r,c)]&dirBit(d)))continue;
    if(er>=0)return false; // ambiguous, e.g. entrance also open
    er=r;ec=c;ed=d;
  }
  return er>=0&&rememberExit(er,ec,ed,false);
}
// Candidate rectangle must contain every visited cell and place the observed
// exit on its outer edge. All candidates are tested, not just the first one.
bool buildProofMap(int top,int left,MazeMemory4::Map &m){
  if(top<0||left<0||top+3>=ROWS||left+3>=COLS||top>minRow||left>minCol||top+3<maxRow||left+3<maxCol)return false;
  if(exitRow<top||exitRow>top+3||exitCol<left||exitCol>left+3)return false;
  if((exitDir==0&&exitRow!=top)||(exitDir==2&&exitRow!=top+3)||(exitDir==3&&exitCol!=left)||(exitDir==1&&exitCol!=left+3))return false;
  memset(&m,0,sizeof(m));m.size=4;m.start=(START_ROW-top)*4+START_COL-left;m.startHeading=START_HEADING;
  m.goal=(exitRow-top)*4+exitCol-left;m.goalHeading=exitDir;
  for(uint8_t i=0;i<16;i++){
    int r=top+i/4,c=left+i%4;uint8_t id=idAt(r,c);
    for(uint8_t d=0;d<4;d++){
      uint8_t b=dirBit(d);int n=MazeMemory4::neighbor(4,i,d);
      if(n<0){m.cell[i].known|=b;m.cell[i].wall|=b;continue;}
      uint8_t ni=idAt(r+DR[d],c+DC[d]),ob=dirBit(opp(d));
      // Keep observed walls; open edges in the certified route must have
      // actually been traversed or have both ends visited and measured open.
      bool wall=(grid[id].known&grid[id].wall&b)||(grid[ni].known&grid[ni].wall&ob);
      bool open=(grid[id].known&b)&&(grid[ni].known&ob)&&!wall&&
        ((travelled[id]&b)|| (grid[id].visited&&grid[ni].visited));
      if(wall||open)m.cell[i].known|=b;
      if(wall)m.cell[i].wall|=b;
    }
  }
  m.cell[m.goal].wall&=uint8_t(~dirBit(exitDir));return true;
}
bool exportLearnedMap(){
  if(exitRow<0||!exitVerified||!grid[idAt(exitRow,exitCol)].visited)return false;
  MazeMemory4::Map candidate{},chosen{};bool any=false;int chosenTop=0,chosenLeft=0;
  uint8_t bestUpper=255,bestLower=255;
  for(int top=0;top+3<ROWS;top++)for(int left=0;left+3<COLS;left++){
    if(!buildProofMap(top,left,candidate))continue;
    uint8_t lo[16],hi[16];MazeMemory4::floodFill(candidate,candidate.goal,true,lo);MazeMemory4::floodFill(candidate,candidate.goal,false,hi);
    if(!any){chosen=candidate;chosenTop=top;chosenLeft=left;any=true;}
    if(lo[candidate.start]<bestLower)bestLower=lo[candidate.start];
    if(hi[candidate.start]<bestUpper)bestUpper=hi[candidate.start];
    if(!MazeMemory4::validMap(candidate,4)){
      Serial.print(F("SHORTER ROUTE MAY EXIST: confirmed/optimistic="));Serial.print(hi[candidate.start]);Serial.print('/');Serial.println(lo[candidate.start]);return false;
    }
  }
  if(!any||bestUpper!=bestLower||!MazeMemory4::validMap(chosen,4))return false;
  learned4=chosen;
  // Only after proof is complete select a coordinate frame for replay. All
  // confirmed route cells lie within every candidate frame; unknown cells
  // are not needed for replay, even if the actual rectangle is ambiguous.
  minRow=chosenTop;maxRow=chosenTop+3;minCol=chosenLeft;maxCol=chosenLeft+3;
  Serial.print(F("SHORTEST PROVEN: "));Serial.print(bestUpper);Serial.print(F(" cells; visited="));Serial.print(visitedCount);Serial.println(F("/16"));
  return true;
}
void importLearnedMap(){
  learned4=memory4.map();
  minRow=START_ROW-learned4.start/4;minCol=START_COL-learned4.start%4;
  maxRow=minRow+3;maxCol=minCol+3;
  exitRow=minRow+learned4.goal/4;exitCol=minCol+learned4.goal%4;exitDir=learned4.goalHeading;
  for(uint8_t i=0;i<16;i++){
    uint8_t id=idAt(minRow+i/4,minCol+i%4);
    grid[id].known=learned4.cell[i].known;grid[id].wall=learned4.cell[i].wall;grid[id].visited=0;
  }
  grid[idAt(exitRow,exitCol)].wall|=dirBit(exitDir); // never traverse in graph
  visitedCount=0;
}
bool startShortestRoute(){
  if(rowPos<minRow||rowPos>maxRow||colPos<minCol||colPos>maxCol)return false;
  uint8_t src=(rowPos-minRow)*4+colPos-minCol;
  if(!MazeMemory4::shortestFacing(learned4,src,heading,learned4.goal,plannedRoute))return false;
  routeIndex=0;routeActive=true;
  Serial.print(F("SHORTEST ROUTE length="));Serial.print(plannedRoute.length);Serial.print(F(" dirs="));
  for(uint8_t i=0;i<plannedRoute.length;i++)Serial.print(DIR_LABEL[plannedRoute.direction[i]]);
  Serial.println();return true;
}
void finishAtExit(){
  haltMotors();
  if(rowPos!=exitRow||colPos!=exitCol||!routeActive||routeIndex!=plannedRoute.length||failed ||
     (runAttempt==1 && !MazeMemory4::validMap(learned4,4))){die(F("Invalid exit pose or unproven shortest path"));return;}
  // A fresh side/front scan (or remembered rear observation in the same run)
  // must establish the physical exit before using the original turn sequence.
  bool liveExit=(observedOpen[idAt(rowPos,colPos)]&dirBit(exitDir))!=0;
  bool stationaryExit=heading==exitDir && markerVisitCell==idAt(rowPos,colPos) &&
                      (liveUnknownMask&dirBit(exitDir));
  if(!liveExit && !stationaryExit){die(F("Exit not observed open; check approach"));return;}
  if(stationaryExit)observedOpen[idAt(rowPos,colPos)]|=dirBit(exitDir);
  if(startupRecoveryPending){die(F("Exit alignment blocked by startup recovery"));return;}
  exitFacing=true;liveOpenMask|=dirBit(exitDir);
  if(heading!=exitDir && !face(exitDir)){exitFacing=false;if(!failed&&!motionHold)die(F("Exit alignment turn rejected"));return;}
  float front=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
  if(serialAbort()||!gyroGood||lastScanNearEcho||(front>0 && front<FRONT_WALL_DETECT_CM-cellOffsetCm)){exitFacing=false;if(!failed)die(F("Exit front contradictory or obstructed"));return;}
  // No outward translation: verify IR on this visit, or search backward along
  // the checked in-cell path. A fully missing front echo is expected at an open exit.
  exitVerified=markerVisitCell==idAt(rowPos,colPos);
  if(!exitVerified && checkStationaryMarker()){exitFacing=false;return;}
  exitVerified=exitVerified || markerVisitCell==idAt(rowPos,colPos);
  // IR is ahead of chassis centre; the marker can be behind it at arrival.
  // Search backward only inside the exit cell, along a confirmed rear route.
  if(!exitVerified){
    if(!wasTraversed(rowPos,colPos,opp(heading))){
      exitFacing=false;die(F("No fresh IR marker on arrival; rear search path not verified"));return;
    }
    for(uint8_t k=0;k<4 && !exitVerified;k++){
      if(cellOffsetCm-2.0f < -8.0f)break;
      buildTurnWalls();
      float a=heading*90.0f,t=radiansLocal(a),fx=sinf(t),fy=-cosf(t);
      float y=yawDeg-a;y-=360.0f*roundf(y/360.0f);
      Pose p={cellX()+(AXLE_OFFSET_CM+cellOffsetCm)*fx,cellY()+(AXLE_OFFSET_CM+cellOffsetCm)*fy,a+y};
      Pose q={p.x-2.0f*fx,p.y-2.0f*fy,a};
      if(fabs(y)>3.0f || !sweepClear(p,q))break;
      uint32_t l0,r0,l,r;takeTicks(l0,r0);
      if(!shiftForTurn(-2.0f,false,true)){exitFacing=false;holdMotion(F("In-cell marker search movement failed"));return;}
      takeTicks(l,r);cellOffsetCm-=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
      if(checkStationaryMarker()){exitFacing=false;return;}
      exitVerified=markerVisitCell==idAt(rowPos,colPos);
    }
  }
  if(!exitVerified){exitFacing=false;die(F("In-cell white marker not freshly verified"));return;}
  exitFacing=false;haltMotors();
  bool ok=runAttempt==1?memory4.finishFirst(learned4,millis()-runStartMs):memory4.finishReplay(runAttempt,millis()-runStartMs);
  if(!ok){die(F("EEPROM commit failed"));return;}
  destinationReached=true;done=true;started=false;
  Serial.println(F("4x4 ATTEMPT COMPLETED AND SAVED - WHITE EXIT CONFIRMED"));showMemoryStatus();
  startLineBridge(cellOffsetCm);
}

// =============== V58g: DOUBLE-RESET = CLEAR ALL SAVED MAPS ===============
// A flag byte is set at start-up and cleared once the robot has been running for
// DOUBLE_RESET_WINDOW_MS. If RESET is pressed again while it is still set, this start
// is a double reset: both maps and all attempt counters are erased (same as serial R).
const int DOUBLE_RESET_ADDR=4000;          // unused EEPROM byte (maps use 2048..3235)
const uint8_t DOUBLE_RESET_FLAG=0xD5;
const unsigned long DOUBLE_RESET_WINDOW_MS=3000UL;
bool doubleResetPending=false;
void serviceDoubleReset(){
  if(doubleResetPending && millis()>=DOUBLE_RESET_WINDOW_MS){
    EEPROM.update(DOUBLE_RESET_ADDR,0);doubleResetPending=false;
  }
}
void checkDoubleReset(){
  if(EEPROM.read(DOUBLE_RESET_ADDR)==DOUBLE_RESET_FLAG){
    EEPROM.update(DOUBLE_RESET_ADDR,0);
    MazeMemory9::reset();
    const bool ok=memory4.reset();
    Serial.println(ok?F("DOUBLE RESET: 4x4 + 9x9 maps and attempts CLEARED; this start is attempt 1")
                     :F("DOUBLE RESET: clear FAILED"));
    pinMode(LED_BUILTIN,OUTPUT); // confirmation: 5 fast blinks on the board LED
    for(uint8_t i=0;i<10;i++){digitalWrite(LED_BUILTIN,i%2==0?HIGH:LOW);delay(80);}
    return; // no new flag: a third press does not clear again
  }
  EEPROM.update(DOUBLE_RESET_ADDR,DOUBLE_RESET_FLAG);doubleResetPending=true;
  Serial.println(F("Press RESET again within 3 s to clear all saved maps"));
}

// =============== SKETCH STATE MACHINE ===============
void setup(){
  Serial.begin(500000); // V59f: was 115200; long log lines blocked the control loop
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
  Serial.println(F("V59o: 9x9 entry inside box + line-heading yaw reset / V59n: 9x9 start marker = exit marker (centre IR, lengths), no-echo shift into driven passage / V59m: exit marker W 3.5 / B 11.5 / W 3.5 cm (black >= 8, white >= 2) / V59k: exit black >= 1 cm, line search past exit tile edge / V59j: ramp no-echo limit + exit line pattern across array / V59i: waits for serial g (WAIT_FOR_SERIAL_GO) / V59h: IR thresholds from 2026-12-09 readings, stricter marker / V59g: 4x4 exit commit (marker -> W-B-W -> line, front echo ignored) / V59f: fewer waits (reuse scans, rescan unknown only, 40 ms ping gap, 500000 baud) / V59e 9x9 floor = 7 cm black / V59d exit heading fix + marker search creep / V59c centring / V59b faster explore + turns (scan reuse, quick shift pings, replay speed) / V58g double-reset / 4x4 -> line -> 9x9"));
  printIRRaw();
  checkDoubleReset(); // V58g: before the map is loaded
  if(!memory4.begin()){die(F("4x4 EEPROM invalid; R resets while stopped"));return;}
  runAttempt=memory4.nextAttempt();traceEnabled=false;showMemoryStatus(); // d re-enables motion trace
  // Preserve the existing EEPROM format. Refuse a previously saved false
  // zero-cell route; R clears it explicitly, never silently erase good maps.
  if(memory4.completed() && memory4.map().start==memory4.map().goal){
    die(F("Saved zero-cell route invalid: send R while stopped; reposition and RESET"));return;
  }
  if(!runAttempt){done=true;Serial.println(F("All three attempts complete"));return;}
  if(runAttempt>1){importLearnedMap();if(!startShortestRoute()){die(F("Saved route invalid"));return;}}
  if(START_ROW>=ROWS||START_COL>=COLS||START_HEADING>3){die(F("INVALID START ROW/COL/HEADING"));return;}
  if(USE_TESTED_TURN_FALLBACK)Serial.println(F("SUPERVISED TURN MODE: preverified physical clearance required"));
  Serial.println(F("Hold robot STILL for MPU6050 calibration"));
  if(!gyroInit()){die(F("MPU6050 initialisation failed"));return;}
  Serial.println(F("STARTUP: keep robot still; automatic start in 3 seconds"));
  unsigned long waitStart=millis();
  while(millis()-waitStart<START_DELAY_MS){serviceDoubleReset();if(serialAbort())return;updateGyro();if(!gyroGood){die(F("Gyro failure"));return;}delay(5);}
  if(WAIT_FOR_SERIAL_GO){
    Serial.println(F("WAITING FOR GO: send g over serial to start (x = abort)"));
    for(;;){
      serviceDoubleReset();updateGyro();if(!gyroGood){die(F("Gyro failure"));return;}
      if(Serial.available()){
        const char ch=Serial.read();
        if(ch=='g'||ch=='G')break;
        if(ch=='x'||ch=='X'){haltMotors();failed=true;started=false;Serial.println(F("START CANCELLED"));return;}
      }
      delay(5);
    }
    Serial.println(F("GO RECEIVED"));
  }
  bool startupOK=false;
  for(uint8_t retry=0;retry<MOTION_RETRY_LIMIT && !failed && gyroGood;retry++){
    if(startupWallCheck()){startupOK=true;break;}
    if(failed||!gyroGood||serialAbort())return;
    Serial.println(F("START AUTO RETRY: rescan stationary pose"));delay(RECOVERY_SETTLE_MS);updateGyro();
  }
  if(!startupOK){if(!failed)die(F("Startup wall/pose check failed"));return;}
  if(runAttempt==1){
    for(uint8_t k=0;k<FINAL_WHITE_SAMPLES;k++){
      observeNormalFloor(readMarkerSignature());
      if(k+1<FINAL_WHITE_SAMPLES){delay(FINAL_WHITE_SAMPLE_MS);updateGyro();}
      if(serialAbort()||!gyroGood)return;
    }
    if(!markerArmed)Serial.println(F("IR NOT ARMED: waiting for normal-floor samples; check thresholds if persistent"));
  }
  started=AUTO_START;runStartMs=millis();
  Serial.println(F("AUTO START: SOLVER START (no commands required)"));
}
void loop(){
  serviceDoubleReset(); // V58g: also covers setup() returning early (stopped / fault)
  if(bridgeStage!=BRIDGE_OFF){serviceLineBridge();return;}
  if(gyroGood)updateGyro();
  if(motionHold){haltMotors();serialAbort();delay(50);return;}
  if(failed||done||!started){haltMotors();stoppedCommands();delay(10);return;}
  if(serialAbort())return;
  if(!scanCell()){die(F("Cell scan or safe-turn check failed"));return;}
  for(uint8_t retry=1; liveUnknownMask && retry<SCAN_RETRIES; ++retry){
    haltMotors();
    // V59f (C): measure again only the directions that came back unknown.
    if(!scanCell(liveUnknownMask)){die(F("Cell rescan failed"));return;}
  }
  if(checkStationaryMarker())return;
  resolveMarkerAtCurrentCell();
  if(mazeB){
    // V58: prove the 9x9 shortest path, then drive to the finish and stop there.
    if(!bGoalRoute && goalRow>=0 && provenShortestB()){
      bGoalRoute=true;
      Serial.println(F("9x9 EXPLORATION COMPLETE: driving to the finish"));
    }
    if(bGoalRoute && int(rowPos)==goalRow && int(colPos)==goalCol){finishMazeB();return;}
  }
  if(runAttempt==1 && !mazeB && !routeActive){
    if(visitedCount==PHYSICAL_CELLS && exitRow<0){
      closeGraphBoundary();
      if(!identifyBoundaryExit()){die(F("16/16 visited; no unique recorded exit"));return;}
      // The marker was confirmed during exploration; finishAtExit still
      // requires a fresh IR check on the final visit.
      exitVerified=markerSeen[idAt(exitRow,exitCol)];
    }
    if(exitRow>=0 && exportLearnedMap()){
      Serial.println(F("EXPLORATION COMPLETE: shortest path proven; return to exit"));
      if(!startShortestRoute()){die(F("Cannot route to exit"));return;}
    }
  }
  if(routeActive && routeIndex==plannedRoute.length){finishAtExit();return;}
  // V59c: after a close-wall recovery, re-centre in this cell before planning, then rescan.
  if(needRecentre && !startupRecoveryPending && recentreAfterClose())return;
  if(mazeB && bAlignInCell())return; // V59zb: 9x9 heading fix + side centring, then rescan
  // Do not drive a full cell outside the known extent. An open boundary is
  // not a dead end; actively check the IR marker before selecting BFS again.
  if(!startupRecoveryPending){
    int candidate=localBoundaryCandidate();
    if(candidate>=0){
      if(!probeLocalBoundary(uint8_t(candidate))){if(!failed&&!motionHold)die(F("Boundary probe/retreat not verified"));}
      return; // rescan current cell; visitedCount unchanged
    }
  }
  // V57d: inspect a repeatedly silent side (possible open end) before planning.
  if(!startupRecoveryPending && !routeActive){
    int silent=noEchoSideCandidate();
    if(silent<0)silent=unknownSideToInspect(); // V58c
    if(silent>=0){inspectUnresolvedPassage(silent);return;} // rescan at the resulting pose
  }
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
  if(completedMoves>=MAX_CELL_MOVES){die(F("Exploration movement limit; check localization"));return;}
  uint8_t blockedFirst=0;
  bool openEndEntry=false; // V59q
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
    if(next==-2){delay(50);return;}
    if(next<0){
      if(inspectUnresolvedPassage())return;
      haltMotors();
      if(visitedCount==PHYSICAL_CELLS)Serial.println(F("STOP: shortest route or exit not proven; EEPROM not advanced"));
      else if(liveUnknownMask)Serial.println(F("STOP: unresolved ultrasonic passage; inspect raw F/L/R readings in log"));
      else Serial.println(F("STOP: no confirmed reachable and turn-feasible route"));
      Serial.print(F("SHORTEST ROUTE UNPROVEN; visited="));Serial.print(visitedCount);Serial.print('/');Serial.println(PHYSICAL_CELLS);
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
      if(failed || done || motionHold)return; // never restart an unverified partial turn
      if(!gyroGood){die(F("Gyro failure before recovery"));return;}
      if(routeActive){die(F("Saved route turn rejected"));return;}
      rejectedTurns[id][oldHeading]|=dirBit(d); // stay in same cell; no movement occurred
      Serial.println(F("SELECT: requested turn unavailable"));
      blockedFirst|=dirBit(d); // local feasibility, not a physical wall
      continue;
    }
    // V59f (A): going straight (no turn, no motion since the cell scan) -> the cell scan's
    // front reading is still valid; reuse it instead of scanning the front again.
    const bool reuseFront=heading==oldHeading && frontSnapFresh() && frontSnap.cm>0;
    float front;
    if(reuseFront){
      front=frontSnap.cm;restoreFrontSnapStats();
      Serial.print(F("POST TURN: straight, reuse cell-scan front cm="));Serial.println(front);
    }else front=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
    if(serialAbort())return;
    if(!gyroGood){die(F("Gyro failure"));return;}
    Serial.print(F("POST TURN front cm="));Serial.println(front);
    bool frontContradiction=lastScanNearEcho;
    if(front<=0){
      haltMotors();
      for(uint8_t retry=1; retry<SCAN_RETRIES && front<=0 && !frontContradiction; ++retry){
        front=scanPassage(FRONT_TRIG,FRONT_ECHO,FRONT_WALL_DETECT_CM-cellOffsetCm,'F');
        frontContradiction|=lastScanNearEcho;
        if(serialAbort())return;
        if(!gyroGood){die(F("Gyro failure"));return;}
      }
      if(front<=0 && !frontContradiction && !isExitEdge(rowPos,colPos,heading) &&
         isOpen(rowPos,colPos,heading) && possibleCell(int(rowPos)+DR[heading],int(colPos)+DC[heading]) &&
         creditCoversCell(nextFrontClearCm,CELL_CM-cellOffsetCm)){
        Serial.println(F("POST TURN OPEN FRONT: measured compensation clearance covers next cell"));
      }else if(front<=0 && !frontContradiction && !mazeB && exploring() && !routeActive &&
               !isExitEdge(rowPos,colPos,heading) && isOpen(rowPos,colPos,heading) &&
               (observedOpen[idAt(rowPos,colPos)]&dirBit(heading)) &&
               possibleCell(int(rowPos)+DR[heading],int(colPos)+DC[heading])){
        // V59q: passage measured open earlier, now silent = looking out of the open end.
        // Enter the end cell slowly (IR active) and let the IR decide; ignore the echo.
        openEndEntry=true;
        Serial.println(F("OPEN END: measured open earlier, front silent now; enter slowly, IR decides"));
      }else if(front<=0){
        nextFrontClearCm=0;haltMotors();
        if(routeActive||inferredStartRear){die(F("No confirmed front echo on planned route"));return;}
        // Turn completed, so pose is known. Rescan from this heading and let
        // BFS select another confirmed edge instead of latching a motion fault.
        Serial.println(F("POST TURN: front unconfirmed; rescan and seek alternate path"));return;
      }
    }
    if(frontContradiction){
      nextFrontClearCm=0;
      if(front<=0 || front>=FRONT_WALL_DETECT_CM-cellOffsetCm){
        haltMotors();if(routeActive){die(F("Conflicting front echoes on saved route"));return;}
        Serial.println(F("POST TURN: conflicting front echoes; rescan before moving"));return;
      }
    }
    frontScanAllMissing=lastScanAllMissing;lastStationaryFront=front;
    if(!reuseFront)saveFrontSnap(front); // V59f (B): the next move's wall anchor can reuse it
    if(front<=0)liveUnknownMask|=dirBit(heading);
    else liveUnknownMask&=uint8_t(~dirBit(heading));
    if(front>0 && front<FRONT_WALL_DETECT_CM-cellOffsetCm){
      Serial.println(F("POST TURN REJECT: front classified wall"));setEdge(rowPos,colPos,heading,true);
      if(inferredStartRear || routeActive){die(F("Planned passage was not confirmed"));return;}
      haltMotors();return;
    }
    inferredStartRear=false;
    if(front>0){
      observedOpen[idAt(rowPos,colPos)]|=dirBit(heading);
      // Use the minimum actual return, not the averaged open-range estimate.
      nextFrontClearCm=lastScanClearCount>=2 && !frontContradiction?
        max(0.0f,lastScanMinEcho-FRONT_SAFE_GAP_CM-1.0f):0.0f;
    }
    if(checkStationaryMarker())return;
    resolveMarkerAtCurrentCell();
    // A newly recognised exit is not a cell move. Explore remaining cells.
    if(isExitEdge(rowPos,colPos,heading)){if(routeActive)die(F("Saved route points outside maze"));return;}
    Serial.println(F("PASSAGE CONFIRMED: begin next-cell travel with wall recovery"));
    uint8_t batch=replayBatchLength((uint8_t)next,front>0 && lastScanClearCount>=2 && !frontContradiction?min(front,lastScanMinEcho):0.0f);
    // A false return may happen before motion or after a partial cell move.
    // Retry only when no motor command or observed movement occurred.
    uint32_t beforeL,beforeR;takeTicks(beforeL,beforeR);
    const float beforeYaw=yawDeg,beforeOffset=cellOffsetCm;
    const uint8_t beforeRow=rowPos,beforeCol=colPos,beforeHeading=heading;
    const uint16_t beforeMoves=completedMoves;
    const bool wasRouteActive=routeActive;
    cellMovePowerIssued=false;
    // V59q: open-end entry uses the slow, IR-active no-echo rules of the last-cell probe.
    if(openEndEntry){batch=1;finalCellProbe=finalCellNoEcho=true;}
    const bool moved=batch>1 ? goReplayBatch(d,batch) : goCell(d);
    if(openEndEntry){finalCellProbe=finalCellNoEcho=false;}
    if(!moved){
      haltMotors();
      if(failed||done||destinationReached||!started||motionHold)return;
      if(!gyroGood){die(F("Gyro failure during cell movement"));return;}
      delay(RECOVERY_SETTLE_MS);updateGyro();
      if(serialAbort())return;
      if(!gyroGood){die(F("Gyro failure during movement recovery"));return;}
      uint32_t afterL,afterR;takeTicks(afterL,afterR);
      const bool unchanged=!cellMovePowerIssued && beforeL==afterL && beforeR==afterR &&
        fabs(yawDeg-beforeYaw)<=1.0f && rowPos==beforeRow && colPos==beforeCol &&
        heading==beforeHeading && completedMoves==beforeMoves &&
        fabs(cellOffsetCm-beforeOffset)<=0.01f && !exitInterruptedMove;
      if(unchanged){
        if(preMoveRetries<255)++preMoveRetries;
        nextFrontClearCm=0; // require a fresh scan before any motor command
        Serial.print(F("MOVE AUTO RETRY: no powered movement; rescan same cell #"));
        Serial.println(preMoveRetries);
        return; // loop rescans; map and routeIndex are unchanged
      }
      // Never repeat a full cell from a partially moved, unverified pose.
      holdMotion(F("Movement recovery requires verified localization"));return;
    }
    preMoveRetries=0;
    if(failed||done||destinationReached)return;
    const uint16_t arrived=completedMoves-beforeMoves;
    if(arrived==0)return; // exit interruption handled without a cell advance
    startupRecoveryPending=false;
    if(wasRouteActive && routeActive)routeIndex+=arrived;
    return;
  }
}
