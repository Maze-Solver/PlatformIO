// prb n end cell=====================================================================================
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
const bool LOGS_ON = false;                    // 2026-12-14 (user: no logs needed): no event log, line record or run record writes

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
// 2026-12-12: left encoder dead (0 ticks on A and B with 5 V; pin 18 held low). true = every left
// count is replaced by the right count (scaled), so distances = right wheel only and stall checks
// watch the right wheel. Turns use the gyro and are unaffected. Set false after replacing the encoder.
const bool LEFT_ENCODER_DEAD = true;

// Wall classification (stationary scan) and wall following (while driving)
const float FRONT_WALL_CM = 18.0f;
const float SIDE_WALL_CM = 18.0f;
const float SIDE_FOLLOW_CM = 10.0f;
const float FRONT_PRIORITY_CM = 8.0f;         // front wall may change the move length by this much
const float FRONT_STOP_EXTRA_CM = 1.5f;       // stop this much early (coasting)
const float FRONT_SAFETY_CM = 3.5f;

// Driving
const int EXPLORE_PWM = 120;
const int REPLAY_PWM = 175;                    // 2026-12-14 (user: +25): was 150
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
const float LAT_FIX_CM = 2.5f;                // 2026-12-14 (faster turns): was 1.5; smaller offsets are steered out while driving
const float LAT_FIX_DEG = 30.0f;
const int SHIFT_PWM = 60;
const float LAT_HOLD_CM = 50.0f;
const float SIDE_CONTACT_CM = 2.2f;
// Open-cell fix 2 (2026-12-14): a side reading that changes wall <-> open while driving marks a
// cell edge (wall ends / begins at a post). The edge corrects the forward position, so open cells
// without a front wall still stay on the 25 cm grid.
const float EDGE_WALL_CM = 12.0f;             // side reading below this = wall beside the sensor
const float EDGE_OPEN_CM = 20.0f;             // above this (or no echo) = open; between = ignored
const float EDGE_LAG_CM = 1.0f;               // the beam sees a wall end late / a wall start early (tune from logs)
const float EDGE_TRUST_CM = 4.0f;             // accept an edge only within this of a cell edge
const float EDGE_GAIN = 0.7f;                 // fraction of the edge error applied
const float EDGE_MAX_YAW_DEG = 8.0f;          // ignore edges while turned this far from the grid
// In-move side ping timeout. Was 3000 us: every in-move side reading in today's logs was -1 (no
// echo) while stationary 16 ms pings saw the walls, so the robot never centred while driving.
const unsigned long SIDE_PING_US = 8000UL;
const unsigned long PING_GAP_MS = 15;         // gap between the 3 pings of a median (was 30; each ping waits <= 16 ms for its echo)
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
// 2026-12-14 SPEED RUN (runs 2/3, user: "the robot already knows the turns, turn without delay").
// The route is known, so at a turn the robot does not re-measure the cell: one quick ping per side
// (not 3-ping medians), no 30 deg side fix after the turn (the move steers the small offset out),
// a faster pivot with a short settle, a shorter stop after each move, and a single front ping.
const int SR_TURN_PWM = 85;                   // pivot speed (explore: TURN_PWM 72)
const unsigned long SR_TURN_SETTLE_MS = 20;   // (explore: 60)
const float SR_ALONG_FIX_CM = 2.0f;           // centre before a turn only if further off (explore: 1.0)
const unsigned long SR_MOVE_END_MS = 30;      // stop after a move before the next step (explore: 100)
const int SR_LINE_BOOST = 25;
const int SR_MOVE_BOOST = 10;                 // speed run saved-path moves: start / slow-down curve / top +10 (user)
const uint8_t SR_CELL_COST = 2, SR_TURN_COST = 4, SR_UTURN_COST = 7;  // speed-run route: a 90 deg turn = 2 cells                 // speed run only: line base/max +25 (user)
// Speed run wall correction while driving (user: poor, do not stop to correct): sides pinged
// F,L,R (each side every 45 ms, was 60), stronger heading hold, no stops for heading / side fixes.
const float SR_HEAD_KP = 3.0f;                // (explore: HEAD_KP 2.2)
const int SR_TRIM_MAX = 45;                   // (explore: TRIM_MAX 30)
const uint8_t MAX_FAILS = 8;

// ---------- IR ----------
// Section A, measured 2026-12-12 (ir_monitor, stationary, battery on):
//   final-cell white band 644..745, black floor 953..1004, marker black box 1023.
//   Wall glare on black floor (old log v59z_run2, same IR height): 785..884.
// Three bands per sensor: WHITE below IR_A_WHITE_BELOW, BLACK at/above IR_A_BLACK,
// GREY in between (never counts as white, so glare cannot fake the exit band).
// WHITE_BELOW = midpoint of white max and glare min (785); BLACK = midpoint of white max
// and floor-black min. Old single threshold (V59h): {640,650,676,692,622,950,645,668}
// 2026-12-12 per-sensor update: WHITE_BELOW = midpoint of that sensor's white max and its
// lowest black-floor reading.
//   A3/A4 (the only sensors the exit band detector uses): DRIVING trace over the exit band
//   (logs/full_run_20261212_063237.log): white max 718/726, floor/glare min while driving
//   902/908 -> 810/817 (was 741/738: A4 white was only ~12 below its limit -> band misses).
//   Others (log display only): stationary white max {660,650,676,-,-,669,692,745} and floor
//   min {979,972,974,-,-,953,975,996} -> midpoints.
// Previous: {722,717,730,741,738,727,738,765}
const int IR_A_WHITE_BELOW[8] = {820,811,825,810,817,811,834,871};
const int IR_A_BLACK[8]       = {820,811,825,837,830,811,834,871};
// Line follower scaling = the same 2026-12-12 averages (white band / black floor).
// Old (V59h, before the IR bar was lifted): white {417,445,496,526,490,898,477,466},
// black {863,855,856,858,754,1003,814,871}.
// 2026-12-12 battery-only (no USB, supply 4.06 V, logs/ir_cal_battery_20261212_132752.log): bridge white
// {686,638,682,706,725,664,717,839}. Was {657,646,673,694,689,666,688,742} (USB). Brighter supply only
// lowers the white readings (clamped to 0), so the battery values work on USB too.
const int IR_LINE_WHITE[8] = {686,638,682,706,725,664,717,839};
const int IR_LINE_BLACK[8] = {983,975,977,980,971,956,979,1000};
// Section B finish, re-measured 2026-12-12 (5 positions on the finish tile, battery on,
// logs/ir_cal_B_finish_20261212.txt). White max (still positions centre/back/left/right):
// {589,604,629,643,675,646,683,759}. Threshold = max(old, white max + ~40), capped at 740
// (tilted/grey robot read 744..798 = a false finish once; glare 785+, floor 953+).
// Old (maze9.cpp, 2026-12-09): {440,595,690,715,715,665,715,740} -> robot 3 cm off centre
// read only 6/8 white and the finish was missed (A0 589 > 440, A1 604 > 595).
// 2026-12-12 battery-only: B whites (user: start bands and finish read the same on battery)
// 501..815 (max per sensor {799,740,748,770,794,743,776,815}), B black 1023. Limit = midpoint.
// Was {630,645,690,715,715,690,725,740} (USB). Risk: the tilted-grey 744..798 seen once on USB
// would now count as white (6 of 8 still needed).
const int IR_B_WHITE_BELOW[8] = {911,882,886,897,909,883,900,919};
// Section B START marker white (NOT the finish tile: a different white, user 2026-12-12).
// Stationary white-black-white (logs/ir_cal_B_start_20261212.txt): near band 509-679, far band
// 690-776 (A3/A4 720-728 = above the finish limits -> marker missed), box 1022-1023.
// Limit = midpoint of far-band white max and a safe black of 900.
// 2026-12-12 battery-only: same battery data as the finish (far band 738..815). Was
// {834,804,806,814,814,798,809,838} (USB). Separate constant, kept apart from the finish.
const int IR_BSTART_WHITE_BELOW[8] = {911,882,886,897,909,883,900,919};
const uint8_t IR_WHITE_NEEDED = 6;            // B finish: 6 of 8 white (2026-12-12: 2 cm right gave 6/8, A4+A7 on the edge)

// Exit / start marker along the track (measured): white 3.5, black 11.5, white 3.5 cm
const float MARKER_BOX_CM = 11.5f;
const float MARKER_MIN_BLACK_CM = 8.0f;       // box shorter than this = noise
const float MARKER_MAX_BLACK_CM = 16.0f;      // longer = floor / line, not the box
const float MARKER_MIN_WHITE_CM = 2.0f;       // far white band must last this long
const float BAND_MIN_CM = 1.5f;               // a crossed white band (3.5 cm) while exploring A
const float BAND_MAX_CM = 6.0f;

// ---------- Line follower (measurements from the adjustment file) ----------
// 2026-12-12: base 65 -> 75, curve 55 -> 60 (user: a little faster on the line only)
const int LINE_BASE_PWM = 75, LINE_CURVE_PWM = 60, LINE_MAX_PWM = 130, LINE_MIN_PWM = 25;
const float LINE_KP = 0.018f, LINE_KD = 0.035f;
const float LINE_GYRO_KD = 0.05f;             // PWM per deg/s, damps over-steering
const int SHARP_TRIGGER = 2100, SHARP_EXIT = 1000;
const int SHARP_OUTER_PWM = 65, SHARP_INNER_REV = 30;
const unsigned long SHARP_MIN_MS = 70, SHARP_MAX_MS = 1300;
const float SHARP_MAX_DEG = 150.0f;
// L corners (2026-12-12): brake before a pivot / search so the axle does not coast past
// the corner (IR is only 4.7 cm ahead of the axle: once the axle is past, a pivot cannot
// bring the array back onto the new line).
// 2026-12-12 (user: sudden brakes make the IR array hit the floor): no reverse pulse any more.
// Every line-follower wheel command is slew-limited (LINE_SLEW_PWM per 6 ms loop = ~1300 PWM/s),
// and "brake" = ramp both wheels down to 0 (75 -> 0 in ~60 ms) before a pivot / search.
const int LINE_SLEW_PWM = 4;                   // forward speed-UP (average of both wheels) per 6 ms loop
const int LINE_DECEL_PWM = 3;                  // forward slow-DOWN per 6 ms loop: 75 -> 0 in ~150 ms (user
                                               // 2026-12-13: sudden stops still dip the IR array onto the floor)
const int LINE_DIFF_SLEW = 30;                 // steering (half the wheel difference) per 6 ms loop
// Line lost (user): first reverse a little, slowly, looking for the line; then the pivot search.
const float LINE_REVERSE_CM = 5.0f;
const int LINE_REVERSE_PWM = 40;
const unsigned long SHARP_BRAKE_MS = 220;      // ramp-down time limit (covers 75 -> 0 at LINE_DECEL_PWM)
const uint8_t SHARP_MAX_DARK = 6;             // corner may cover up to 6 sensors (board = 7+)
const uint8_t SHARP_CENTRED_VOTES = 2;        // centred samples in a row to end the pivot
// Lost line: pivot IN PLACE, sweep the last-seen side first, then the other side.
const int SEARCH_OUTER_PWM = 45, SEARCH_INNER_REV = 45;   // was 42/18 (forward arc)
const float SEARCH_SWEEP_DEG = 110.0f;
const unsigned long LINE_LOST_MS = 3500;                   // was 2000
const float LINE_FRONT_STOP_CM = 4.0f;
const uint8_t LINE_FRONT_CLOSE = 3;           // consecutive close front readings to stop
const unsigned long LINE_PERIOD_US = 6000;    // loop period of the tested follower (PD gains per loop)
const int16_t LINE_POS[8] = {-3500,-2500,-1500,-500,500,1500,2500,3500};
// A -> line hand-off and line -> 9x9 hand-off
const int ENTRY_PWM = 50;
const float ENTRY_MAX_CM = 24.0f;
const unsigned long ENTRY_TIMEOUT_MS = 6000;
const float B_MIN_LINE_CM = 250.0f;           // ignore the floor test before 250 cm of line (real line 308-363 cm;
                                              // log 141643: robot ran off the bridge at 136 cm -> false "9x9 board")
const uint8_t B_BLACK_SENSORS = 7;            // of 8
const uint8_t B_BLACK_SAMPLES = 4;
const float B_BLACK_CM = 7.0f;                // continuous black before it counts as the board
const float B_MAX_AXIS_DEG = 12.0f;
const float B_MAX_RATE_DPS = 40.0f;
const float B_MARKER_MAX_CM = 40.0f;          // marker must be found within this distance
// The 9x9 start cell has walls on both sides (user): confirms the start, and is the fallback
// when the IR marker is unclear. Box centre is ~23.5 cm of IR travel past the board edge (logs).
const float B_START_WALL_CM = 12.0f;
const float B_MARKER_NOMINAL_CM = 23.5f;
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
void takeTicks(uint32_t &l,uint32_t &r){noInterrupts();l=leftTicks;r=rightTicks;interrupts();
  if(LEFT_ENCODER_DEAD)l=(uint32_t)(r*(LEFT_TICKS_PER_CM/RIGHT_TICKS_PER_CM));}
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
// Gyro-zero samples gathered by updateGyro() while the robot stands still for the cell-scan pings.
bool biasCollect=false;int32_t biasSum=0;uint16_t biasN=0;int16_t biasLo=32767,biasHi=-32768;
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
  if(biasCollect){biasSum+=z;++biasN;if(z<biasLo)biasLo=z;if(z>biasHi)biasHi=z;}
  float rate=YAW_SIGN*(z-gyroBias)/GYRO_LSB;
  if(dt>0 && dt<0.1f){yawDeg+=rate*dt;gyroRate+=(rate-gyroRate)*(dt/(0.055f+dt));}
  else gyroRate=rate;
}
void waitMs(unsigned long ms){unsigned long t=millis();while(millis()-t<ms){updateGyro();delay(2);}}
// Open-cell fix 1 (2026-12-14): the boot bias drifts (heading fixes were always -3..-9 deg), and open
// cells have no walls to correct the heading. At every cell stop the robot is still, so measure the
// gyro zero again and blend it in. Rejected if the robot was moving (noisy or far off).
// 2026-12-14 (faster turns): no separate 0.2 s stop any more; the samples are gathered by
// updateGyro() during the cell-scan pings (biasBegin() ... refreshGyroBias()).
void biasBegin(){biasSum=0;biasN=0;biasLo=32767;biasHi=-32768;biasCollect=true;}
void refreshGyroBias(){
  biasCollect=false;
  if(!gyroGood)return;
  if(biasN<20){Serial.print(F("GYRO BIAS: skipped (samples="));Serial.print(biasN);Serial.println(')');return;}
  const int16_t lo=biasLo,hi=biasHi;
  const float mean=biasSum/(float)biasN;
  if(hi-lo>150 || fabs(mean-gyroBias)>400.0f){ // > ~1.1 deg/s noise or > 3 deg/s change = was moving
    Serial.println(F("GYRO BIAS: skipped (robot moving)"));return;
  }
  const float old=gyroBias;
  gyroBias=0.5f*gyroBias+0.5f*mean;
  Serial.print(F("GYRO BIAS: "));Serial.print(old,1);Serial.print(F(" -> "));Serial.println(gyroBias,1);
}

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
    waitMs(PING_GAP_MS);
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
bool irWhiteA(uint8_t i){return analogRead(IR_PINS[i])<IR_A_WHITE_BELOW[i];}  // grey is not white
bool irWhiteB(uint8_t i){return analogRead(IR_PINS[i])<IR_B_WHITE_BELOW[i];}
bool irWhiteBS(uint8_t i){return analogRead(IR_PINS[i])<IR_BSTART_WHITE_BELOW[i];}  // B start marker only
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
    Serial.print(v>=IR_A_BLACK[i]?'B':(v<IR_A_WHITE_BELOW[i]?'W':'G'));Serial.print(v<IR_B_WHITE_BELOW[i]?'W':'B');Serial.print(')');
  }
  Serial.println();
}
// Line reading: each sensor scaled 0 (white) .. 1 (black) with its own calibration.
struct LineRead { bool found; int pos; uint8_t dark; bool d[8]; };
// 2026-12-13 log 100044: on the bridge slope the whole array read 384-704 (white 0-200 when flat) and
// the line was not "dark" by the fixed scale -> 35 line-lost searches. Each sensor now also gets a
// RELATIVE value inside this reading (between the darkest and the lightest sensor), used when the
// array shows a clear contrast (>= LINE_MIN_CONTRAST); the larger of the two counts.
const int LINE_MIN_CONTRAST = 150;
LineRead readLine(){
  LineRead lr;lr.found=false;lr.pos=0;lr.dark=0;
  long sw=0,sp=0;
  int raw[8],mn=1023,mx=0;
  for(uint8_t i=0;i<8;i++){raw[i]=analogRead(IR_PINS[i]);if(raw[i]<mn)mn=raw[i];if(raw[i]>mx)mx=raw[i];}
  const bool contrast=(mx-mn)>=LINE_MIN_CONTRAST;
  for(uint8_t i=0;i<8;i++){
    const int v=raw[i];
    float n=float(v-IR_LINE_WHITE[i])/float(IR_LINE_BLACK[i]-IR_LINE_WHITE[i]);
    n=constrain(n,0.0f,1.0f);
    if(contrast){const float nr=float(v-mn)/float(mx-mn);if(nr>n)n=nr;}
    lr.d[i]=n>=0.5f;
    if(lr.d[i])++lr.dark;
    if(n>0.25f){const int w=int(n*100.0f);sw+=w;sp+=long(w)*LINE_POS[i];}
  }
  lr.found=lr.dark>0 && sw>0;
  if(lr.found)lr.pos=int(sp/sw);
  return lr;
}

// ---- Line diagnostics recorder (2026-12-12: line following struggles without USB).
// Supply voltage (AVcc via the 1.1 V bandgap) and raw IR min/max during the line stage are
// kept in EEPROM (EE_DIAG) and printed at the next boot, so a run without the USB cable can
// be read afterwards. Behaviour is unchanged.
const int EE_DIAG=3800; const uint16_t DIAG_MAGIC=0xD1A6;
struct LineDiag { uint16_t magic,vccBoot,vccMin,vccMax,irMin[8],irMax[8],lost,sharp,lineCm; uint8_t result; };
LineDiag diag; uint16_t vccBootMv=0; unsigned long diagLast=0;
uint16_t readVccMv(){                       // AVcc in mV (bandgap ~1.1 V measured against AVcc)
  ADCSRB&=~_BV(MUX5);ADMUX=_BV(REFS0)|_BV(MUX4)|_BV(MUX3)|_BV(MUX2)|_BV(MUX1);
  uint16_t r=0;
  for(uint8_t k=0;k<12;k++){ADCSRA|=_BV(ADSC);while(bit_is_set(ADCSRA,ADSC)){}r=ADC;}  // ~1.3 ms: the bandgap needs ~1 ms to settle
  return r?(uint16_t)(1125300UL/r):0;
}
void diagBegin(){
  diag.magic=DIAG_MAGIC;diag.vccBoot=vccBootMv;diag.vccMin=65535;diag.vccMax=0;
  for(uint8_t i=0;i<8;i++){diag.irMin[i]=1023;diag.irMax[i]=0;}
  diag.lost=0;diag.sharp=0;diag.lineCm=0;diag.result=0;diagLast=0;
}
void diagSample(float lineCm){
  if(millis()-diagLast<100UL)return;
  diagLast=millis();
  const uint16_t v=readVccMv();
  if(v<diag.vccMin)diag.vccMin=v;
  if(v>diag.vccMax)diag.vccMax=v;
  for(uint8_t i=0;i<8;i++){const uint16_t a=analogRead(IR_PINS[i]);
    if(a<diag.irMin[i])diag.irMin[i]=a;
    if(a>diag.irMax[i])diag.irMax[i]=a;}
  diag.lineCm=(uint16_t)max(0.0f,lineCm);
}
// Whole-run record (EEPROM 3870): supply at boot / min / max while driving, lowest raw IR of
// each sensor during 4x4 moves, IR bands seen, cells, time, stop. Saved at every cell scan.
const int EE_RUN=3870; const uint16_t RUN_MAGIC=0xD2A7;
struct RunDiag { uint16_t magic,vccBoot,vccMin,vccMax,aMin[8],bands,cellsA,cellsB,tSec; uint8_t secB,stopped; };
RunDiag rd; unsigned long rdLast=0;
void runDiagBegin(){
  rd.magic=RUN_MAGIC;rd.vccBoot=vccBootMv;rd.vccMin=65535;rd.vccMax=0;
  for(uint8_t i=0;i<8;i++)rd.aMin[i]=1023;
  rd.bands=0;rd.cellsA=0;rd.cellsB=0;rd.tSec=0;rd.secB=0;rd.stopped=0;
  if(LOGS_ON)EEPROM.put(EE_RUN,rd);
}
void runDiagSample(bool sectionA){            // call often while driving; throttled to 100 ms
  if(millis()-rdLast<100UL)return;
  rdLast=millis();
  const uint16_t v=readVccMv();
  if(v<rd.vccMin)rd.vccMin=v;
  if(v>rd.vccMax)rd.vccMax=v;
  if(sectionA)for(uint8_t i=0;i<8;i++){const uint16_t a=analogRead(IR_PINS[i]);if(a<rd.aMin[i])rd.aMin[i]=a;}
}
void runDiagPrint(){
  RunDiag d;EEPROM.get(EE_RUN,d);
  if(d.magic!=RUN_MAGIC){Serial.println(F("LAST RUN DIAG: none"));return;}
  Serial.print(F("LAST RUN DIAG: t s="));Serial.print(d.tSec);Serial.print(F(" section="));Serial.print(d.secB?'B':'A');
  Serial.print(F(" A cells="));Serial.print(d.cellsA);Serial.print(F(" B cells="));Serial.print(d.cellsB);
  Serial.print(F(" IR bands="));Serial.print(d.bands);Serial.println(d.stopped?F(" STOPPED"):F(" (no stop recorded: still running / power off)"));
  Serial.print(F("  supply mV boot="));Serial.print(d.vccBoot);Serial.print(F(" driving min="));Serial.print(d.vccMin);
  Serial.print(F(" max="));Serial.println(d.vccMax);
  Serial.print(F("  4x4 IR min while driving:"));for(uint8_t i=0;i<8;i++){Serial.print(' ');Serial.print(d.aMin[i]);}Serial.println();
}
extern bool speedRun;
void diagEnd(uint8_t result){if(!LOGS_ON||speedRun)return;diag.result=result;EEPROM.put(EE_DIAG,diag);}   // no line record in the speed run
void evFlush();
// While braked on the line (before a search / sharp pivot): write the queued events and the
// line diagnostics, so a run that never finishes the line still leaves its data.

void diagPrint(){
  LineDiag d;EEPROM.get(EE_DIAG,d);
  Serial.print(F("SUPPLY NOW mV="));Serial.println(vccBootMv);
  if(d.magic!=DIAG_MAGIC){Serial.println(F("LAST LINE DIAG: none"));return;}
  Serial.print(F("LAST LINE DIAG: result="));Serial.print(d.result==1?F("9x9 reached"):d.result==2?F("line stopped"):F("unknown"));
  Serial.print(F(" line cm="));Serial.print(d.lineCm);Serial.print(F(" lost="));Serial.print(d.lost);
  Serial.print(F(" sharp="));Serial.println(d.sharp);
  Serial.print(F("  supply mV boot="));Serial.print(d.vccBoot);Serial.print(F(" line min="));Serial.print(d.vccMin);
  Serial.print(F(" max="));Serial.println(d.vccMax);
  Serial.print(F("  IR min:"));for(uint8_t i=0;i<8;i++){Serial.print(' ');Serial.print(d.irMin[i]);}Serial.println();
  Serial.print(F("  IR max:"));for(uint8_t i=0;i<8;i++){Serial.print(' ');Serial.print(d.irMax[i]);}Serial.println();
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

// ---- Event log for runs WITHOUT the USB cable (2026-12-12, user: "option 3").
// Compact 8-byte events in EEPROM 800..2999 (~275 events; the maps use 0..~160 and 512..~770,
// the diagnostics 3000+). Events wait in RAM and are written only at stops (cell scan, move end,
// turn end, stop), so driving is never blocked by EEPROM writes. The old log is cleared only once
// the wheels have really turned in this boot: plugging the USB in afterwards keeps it. It is
// printed as readable lines at every boot ("EVENT LOG ...").
const int EE_LOG=800, EE_LOG_END=3000, EE_LOGN=3996;
const uint16_t LOG_MAX=(EE_LOG_END-EE_LOG)/8;
struct Ev { uint16_t t10; uint8_t code,a; int16_t b,c; };
enum : uint8_t { E_GO=1,E_CELL,E_FLR,E_TURN,E_TURNTO,E_MOVE,E_IR3,E_IR4,E_VCC,E_MARK,E_EXIT,E_WALLREC,
  E_SIDEFIX,E_HEADFIX,E_PROVEN,E_LINE,E_LINESTOP,E_BOARD,E_BSTART,E_FINISH,E_FINREACH,E_STOP,E_LOST,E_SHARP,
  E_BBAND,E_BMARK,E_BWALLS,E_BNOTFOUND,E_LIR,E_FOUND,E_BREJECT,E_EDGE,E_BNORTH };
const uint8_t EVQ=40;
// Ring queue; evPump() writes ONE byte per call when the EEPROM is idle (no waiting), so the
// line follower and the moves are never stopped by logging. evFlush() drains it (blocking).
Ev evq[EVQ]; uint8_t evHead=0,evTail=0,pumpB=0,evDropped=0; uint16_t evCount=0; bool evArmed=false;
extern volatile uint32_t rightTicks;
extern unsigned long runStartMs;
int16_t evCellRC(int r,int c){return (int16_t)((((int8_t)(r-START_ROW))<<8)|(uint8_t)(int8_t)(c-START_COL));}
int16_t evCell(){return evCellRC(row,col);}
// 2026-12-14 (user: no log in the speed run): true in runs 2/3 (saved 4x4 path). Nothing is queued,
// so nothing is written and the old log in EEPROM (the exploring run) is kept as it is.
bool speedRun=false;
void evLog(uint8_t code,uint8_t a,int16_t b,int16_t c){
  if(!LOGS_ON)return;                           // logs off (user, 2026-12-14): nothing queued or written
  if(speedRun)return;
  const uint8_t nx=(evTail+1)%EVQ;
  if(nx==evHead){++evDropped;return;}
  Ev &e=evq[evTail];e.t10=(uint16_t)((millis()-runStartMs)/100UL);e.code=code;e.a=a;e.b=b;e.c=c;
  evTail=nx;
}
bool evArmCheck(){                              // the old log is kept until the wheels have turned
  if(evArmed)return true;
  noInterrupts();const uint32_t rt=rightTicks;interrupts();
  if(rt<30)return false;
  evArmed=true;evCount=0;pumpB=0;return true;
}
void evPumpStep(){
  if(evHead==evTail || !evArmCheck())return;
  if(evCount>=LOG_MAX){evHead=evTail;return;}
  if(pumpB<8)eeprom_update_byte((uint8_t*)(EE_LOG+evCount*8+pumpB),((const uint8_t*)&evq[evHead])[pumpB]);
  else if(pumpB==8)eeprom_update_byte((uint8_t*)EE_LOGN,(uint8_t)((evCount+1)&0xFF));
  else eeprom_update_byte((uint8_t*)(EE_LOGN+1),(uint8_t)((evCount+1)>>8));
  if(++pumpB>=10){pumpB=0;++evCount;evHead=(evHead+1)%EVQ;}
}
void evPump(){if(eeprom_is_ready())evPumpStep();}
void evFlush(){                                 // blocking: only while the robot stands still
  while(evHead!=evTail && evArmCheck() && evCount<LOG_MAX)evPumpStep();
  if(evCount>=LOG_MAX)evHead=evTail;
}
// Raw IR of all 8 sensors at this moment, 4 bits each (value/64), as one event.
void evIrSnap(){
  uint16_t b=0,c=0;
  for(uint8_t i=0;i<4;i++)b|=(uint16_t)(analogRead(IR_PINS[i])>>6)<<(4*i);
  for(uint8_t i=0;i<4;i++)c|=(uint16_t)(analogRead(IR_PINS[4+i])>>6)<<(4*i);
  evLog(E_LIR,0,(int16_t)b,(int16_t)c);
}
void evPrintCell(int16_t v){Serial.print((int8_t)(v>>8));Serial.print(',');Serial.print((int8_t)(v&0xFF));}
void evPrint(){
  uint16_t n;EEPROM.get(EE_LOGN,n);
  if(n>LOG_MAX){Serial.println(F("EVENT LOG: none"));return;}
  Serial.print(F("EVENT LOG (last run with moving wheels): "));Serial.print(n);Serial.println(F(" events"));
  const char DIRS[4]={'N','E','S','W'};
  for(uint16_t k=0;k<n;k++){
    Ev e;EEPROM.get(EE_LOG+k*8,e);
    Serial.print(F("EV t="));Serial.print(e.t10/10);Serial.print('.');Serial.print(e.t10%10);Serial.print(' ');
    switch(e.code){
      case E_GO: Serial.print(F("GO mode="));Serial.print(e.a);Serial.print(F(" supply mV="));Serial.print(e.b);break;
      case E_CELL: Serial.print((e.a>>2)?F("B CELL "):F("A CELL "));evPrintCell(e.b);Serial.print(F(" facing "));
        Serial.print(DIRS[e.a&3]);Serial.print(F(" visited="));Serial.print(e.c);break;
      case E_FLR: Serial.print(F("  F/L/R="));Serial.print(e.b/10.0f,1);Serial.print('/');Serial.print(e.c/10.0f,1);Serial.print('/');
        if(e.a==255)Serial.print(F("none")); else Serial.print(e.a/2.0f,1);break;
      case E_TURN: Serial.print(F("TURN "));Serial.print(DIRS[e.a>>4]);Serial.print(F("->"));Serial.print(DIRS[e.a&3]);
        Serial.print(e.b?F(" ok"):F(" FAILED"));break;
      case E_TURNTO: Serial.print(F("TURN TIMEOUT"));break;
      case E_MOVE: Serial.print(F("MOVE END cm="));Serial.print(e.b/10.0f,1);Serial.print(F(" cells="));Serial.print(e.c);
        if(e.a){Serial.print(F(" FAULT="));Serial.print(e.a==1?F("encoder stall"):e.a==2?F("timeout"):e.a==3?F("gyro"):e.a==4?F("abort"):F("wall contact"));}
        break;
      case E_IR3: Serial.print(F("  IR A3 min/max="));Serial.print(e.b);Serial.print('/');Serial.print(e.c);break;
      case E_IR4: Serial.print(F("  IR A4 min/max="));Serial.print(e.b);Serial.print('/');Serial.print(e.c);break;
      case E_VCC: Serial.print(F("  supply mV="));Serial.print(e.b);
        if(e.c>=0){Serial.print(F("  deepest A3+A4 dip="));Serial.print(e.c);Serial.print(F(" (band needs > 120)"));}break;
      case E_MARK: Serial.print(e.a?F("IR BOX len cm="):F("IR BAND len cm="));Serial.print(e.b/10.0f,1);Serial.print(F(" cell "));evPrintCell(e.c);break;
      case E_EXIT: Serial.print(F("EXIT MARKER FOUND cell "));evPrintCell(e.c);break;
      case E_WALLREC: Serial.print(F("WALL CONTACT RECOVERY"));break;
      case E_SIDEFIX: Serial.print(F("SIDE FIX cm="));Serial.print(e.b/10.0f,1);break;
      case E_HEADFIX: Serial.print(F("HEADING FIX deg="));Serial.print(e.b/10.0f,1);break;
      case E_PROVEN: Serial.print(e.a?F("9x9"):F("4x4"));Serial.print(F(" SHORTEST PATH PROVEN AND SAVED"));break;
      case E_LINE: Serial.print(F("LINE STAGE"));break;
      case E_LINESTOP: Serial.print(F("LINE STOP: "));Serial.print(e.a==1?F("gyro"):e.a==2?F("front close"):e.a==3?F("line lost"):F("line lost (both sides searched)"));break;
      case E_BOARD: Serial.print(F("9x9 BOARD DETECTED after line cm="));Serial.print(e.b);break;
      case E_BSTART: Serial.print(F("9x9 START axle offset cm="));Serial.print(e.b/10.0f,1);break;
      case E_FINISH: Serial.print(F("9x9 FINISH FOUND at "));evPrintCell(e.c);break;
      case E_FINREACH: Serial.print(F("9x9 FINISH REACHED"));break;
      case E_STOP: Serial.print(F("STOPPED: "));Serial.write((char)(e.b>>8));Serial.write((char)(e.b&0xFF));
        Serial.write((char)(e.c>>8));Serial.write((char)(e.c&0xFF));Serial.print(F("... (state "));Serial.print(e.a);Serial.print(')');break;
      case E_LOST: Serial.print(F("LINE LOST: search at line cm="));Serial.print(e.b);Serial.print(F(" dark="));Serial.print(e.a);
        Serial.print(F(" yaw="));Serial.print(e.c/10.0f,1);break;
      case E_SHARP: Serial.print(F("SHARP CORNER A"));Serial.print(e.a);Serial.print(F(" side at line cm="));Serial.print(e.b);
        Serial.print(F(" yaw="));Serial.print(e.c/10.0f,1);break;
      case E_BBAND: Serial.print(F("9x9 START: white band at entry cm="));Serial.print(e.b/10.0f,1);
        Serial.print(F(" band min A3/A4="));Serial.print((((uint16_t)e.c)>>8)<<2);Serial.print('/');Serial.print((((uint16_t)e.c)&0xFF)<<2);break;
      case E_BMARK: Serial.print(F("9x9 START MARKER accepted: "));
        Serial.print(e.a==1?F("black box"):e.a==2?F("two bands"):e.a==3?F("far band only"):e.a==4?F("side walls (IR unclear)"):F("wall ahead"));
        Serial.print(F(" len cm="));Serial.print(e.b/10.0f,1);break;
      case E_BWALLS: Serial.print(F("9x9 START side walls L/R="));Serial.print(e.b/10.0f,1);Serial.print('/');Serial.print(e.c/10.0f,1);
        Serial.print(e.a==2?F(" (entry: walls begin)"):e.a==3?F(" (entrance edge found reversing)"):e.a==4?F(" (entrance edge found forward)"):
                     e.a==5?F(" (entrance edge NOT found: old estimate)"):e.a?F(" confirmed"):F(" NOT both"));break;
      case E_LIR: Serial.print(F("  IR A0..A7 ~"));
        for(uint8_t i=0;i<8;i++){const uint16_t v=i<4?(uint16_t)e.b:(uint16_t)e.c;Serial.print(' ');Serial.print(((v>>(4*(i&3)))&0xF)*64);}
        break;
      case E_FOUND: Serial.print(F("LINE FOUND again ("));Serial.print(e.a==2?F("sharp turn pivot, no reverse"):e.a?F("while reversing"):F("pivot search"));
        Serial.print(F(") at line cm="));Serial.print(e.b);break;
      case E_BREJECT: Serial.print(F("9x9 ENTRY REJECTED: "));
        Serial.print(e.a==1?F("white too long (bridge) -> back to the line"):e.a==2?F("box too short -> back to the line"):e.a==3?F("box too long -> back to the line"):e.a==6?F("no side walls -> back to the line"):F("wall ahead, no marker"));
        Serial.print(F(" entry cm="));Serial.print(e.b/10.0f,1);break;
      case E_BNOTFOUND: Serial.print(F("9x9 START marker not found, entry cm="));Serial.print(e.b/10.0f,1);break;
      case E_BNORTH: Serial.print(F("9x9 WALL NORTH "));Serial.print(e.a?F("used"):F("NOT used"));
        Serial.print(F(": robot vs walls deg="));Serial.print(e.b/10.0f,1);Serial.print(F(" samples L/R="));
        Serial.print(((uint16_t)e.c)>>8);Serial.print('/');Serial.print(((uint16_t)e.c)&0xFF);break;
      case E_EDGE: Serial.print(F("  CELL EDGE fixes="));Serial.print(e.a);Serial.print(F(" total shift cm="));Serial.print(e.b/10.0f,1);
        Serial.print(F(" last error cm="));Serial.print(e.c/10.0f,1);break;
      default: Serial.print(F("? code "));Serial.print(e.code);
    }
    Serial.println();
  }
  Serial.println(F("EVENT LOG END"));
}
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
// ---------- Map backup copy inside the robot's EEPROM (2026-12-14, user) ----------
// The first time a section's map is saved as PROVEN, the whole record is copied once to
// EE_BACKUP + its normal address (A 3000.., B 3512..; free space below the line record at 3800).
// At boot, a missing or broken record is copied back from that backup (restoreMapsFromBackup).
// Only a wipe on purpose (wipeMaps: laptop wipe / serial r) clears the backups.
const int EE_BACKUP=3000;
int recLen(int base){                          // record length from its stored size, 0 = impossible
  const uint8_t r=EEPROM.read(base+8),c=EEPROM.read(base+9);
  if(r==0||c==0||r>9||c>9)return 0;
  return 10+3*r*c+1;
}
bool recValid(int base,uint8_t magic){
  if(EEPROM.read(base)!=magic||EEPROM.read(base+1)!=EE_VERSION)return false;
  const int len=recLen(base);if(!len)return false;
  uint8_t c=0;
  for(int a=base+1;a<base+len-1;a++){c^=EEPROM.read(a);c=uint8_t((c<<1)|(c>>7));}
  return EEPROM.read(base+len-1)==c;
}
void recCopy(int from,int to){                 // magic written last, so a cut copy stays invalid
  const int len=recLen(from);
  EEPROM.update(to,0);
  for(int i=1;i<len;i++)EEPROM.update(to+i,EEPROM.read(from+i));
  EEPROM.update(to,EEPROM.read(from));
}
void mapBackupOnce(){
  const int b=eeBase();
  if(recValid(EE_BACKUP+b,eeMagic()))return;  // already saved once: keep it
  if(!recValid(b,eeMagic()))return;
  recCopy(b,EE_BACKUP+b);
  Serial.println(secB?F("MAP BACKUP: 9x9 proven map copied to the robot backup"):F("MAP BACKUP: 4x4 proven map copied to the robot backup"));
}
void restoreMapsFromBackup(){
  const int base[2]={EE_A,EE_B};const uint8_t magic[2]={EE_MAGIC_A,EE_MAGIC_B};
  for(uint8_t s=0;s<2;s++){
    const bool ok=recValid(base[s],magic[s]),bak=recValid(EE_BACKUP+base[s],magic[s]);
    Serial.print(s?F("9x9 map: "):F("4x4 map: "));
    if(ok)Serial.println(bak?F("OK (backup OK)"):F("OK (no backup yet)"));
    else if(bak){recCopy(EE_BACKUP+base[s],base[s]);Serial.println(recValid(base[s],magic[s])?F("RESTORED from the robot backup"):F("restore FAILED"));}
    else Serial.println(F("none"));
  }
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
  if(proven)mapBackupOnce();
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
void wipeMaps(){EEPROM.update(EE_A,0);EEPROM.update(EE_B,0);EEPROM.update(EE_BACKUP+EE_A,0);EEPROM.update(EE_BACKUP+EE_B,0);runCount=0;resetMap();}   // + the robot backups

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
// Speed-run route with turn cost: ctg[cell][h] = cost to the goal for the robot in that cell facing h.
// Confirmed edges only (same as floodRoute). Cell = SR_CELL_COST, 90 deg turn = SR_TURN_COST,
// U-turn = SR_UTURN_COST. 4x4: the goal cost includes the turn to face the exit edge.
const uint16_t INF16=0xFFFF;
uint16_t ctg[MAX_CELLS][4];
uint8_t turnCost(uint8_t from,uint8_t to){
  const uint8_t k=(to-from)&3;
  return k==0?0:(k==2?SR_UTURN_COST:SR_TURN_COST);
}
void turnRoute(){
  static bool done[MAX_CELLS][4];
  memset(done,0,sizeof(done));
  for(uint8_t i=0;i<MAX_CELLS;i++)for(uint8_t h=0;h<4;h++)ctg[i][h]=INF16;
  const uint8_t g=goalId();
  for(uint8_t h=0;h<4;h++)ctg[g][h]=(!secB && exitDir>=0)?turnCost(h,(uint8_t)exitDir):0;
  while(true){                                 // Dijkstra backwards from the goal (324 states max)
    uint16_t best=INF16;uint8_t bc=0,bh=0;
    for(uint8_t i=0;i<nCell;i++)for(uint8_t h=0;h<4;h++)
      if(!done[i][h] && ctg[i][h]<best){best=ctg[i][h];bc=i;bh=h;}
    if(best==INF16)break;
    done[bc][bh]=true;
    for(uint8_t h=0;h<4;h++){                  // facing h here: turn to bh, then on
      const uint16_t v=best+turnCost(h,bh);
      if(v<ctg[bc][h])ctg[bc][h]=v;
    }
    const int pr=bc/COLS-DR[bh],pc=bc%COLS-DC[bh];   // or came straight in from the cell behind, facing bh
    if(pr>=0&&pr<ROWS&&pc>=0&&pc<COLS){
      const uint8_t p=idAt(pr,pc);
      if(passable(p,bh,CONFIRMED,false)){
        const uint16_t v=best+SR_CELL_COST;
        if(v<ctg[p][bh])ctg[p][bh]=v;
      }
    }
  }
}
// Next move on the turn-cost route: direction d and number of straight cells n. false = no route.
bool turnRouteNext(uint8_t &d,uint8_t &n){
  const uint8_t here=idAt(row,col);
  blockStart=here!=START_ID;                   // never re-enter the start cell (as floodRoute)
  turnRoute();
  if(ctg[here][heading]==INF16 && blockStart){blockStart=false;turnRoute();}
  uint16_t best=INF16;
  for(uint8_t k=0;k<4;k++){                    // straight first, so it wins a tie
    const uint8_t c=(heading+k)&3;
    if(!passable(here,c,CONFIRMED,false))continue;
    const uint16_t nx=ctg[idAt(row+DR[c],col+DC[c])][c];
    if(nx==INF16)continue;
    const uint16_t v=turnCost(heading,c)+SR_CELL_COST+nx;
    if(v<best){best=v;d=c;}
  }
  if(best==INF16){blockStart=false;return false;}
  n=1;int r=row+DR[d],c=col+DC[d];
  const uint8_t g=goalId();
  while(n<8 && idAt(r,c)!=g && passable(idAt(r,c),d,CONFIRMED,false)){
    const uint16_t nx=ctg[idAt(r+DR[d],c+DC[d])][d];
    if(nx==INF16 || nx+SR_CELL_COST!=ctg[idAt(r,c)][d])break;   // straight on is not the best here
    r+=DR[d];c+=DC[d];++n;
  }
  blockStart=false;
  return true;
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
// 2026-12-14 (user): show while running that an end point was found: stop 3 s + board LED.
//   4x4 exit  : LED blinks fast (5x per second) for 3 s, then off.
//   9x9 finish: LED on for 3 s and STAYS ON for the rest of the run.
const unsigned long FOUND_STOP_MS = 3000;
bool exitSignalPending=false;                  // 4x4 exit seen while driving: signal at the next stop
void foundSignal(bool finish){
  haltMotors();
  Serial.println(finish?F("SIGNAL: 9x9 FINISH FOUND (3 s stop, LED on)"):F("SIGNAL: 4x4 EXIT FOUND (3 s stop, LED blinking)"));
  const unsigned long t0=millis();
  while(millis()-t0<FOUND_STOP_MS){
    updateGyro();evPump();
    digitalWrite(LED_PIN,finish?HIGH:(((millis()-t0)/100)%2==0?HIGH:LOW));
    delay(5);
  }
  digitalWrite(LED_PIN,finish?HIGH:LOW);
}
struct BandDetector { uint8_t st,deb; float wStart; };
BandDetector band={0,0,0};
bool bandWatch=false;                         // set while exploring A
struct BoxDetector { bool in; uint8_t deb,gap; float start; };
BoxDetector box={false,0,0,0};
extern int16_t mvMin3,mvMax3,mvMin4,mvMax4,mvDip;
extern float base3,base4;
void bandReset(){band.st=0;band.deb=0;band.wStart=0;box.in=false;box.deb=0;box.gap=0;
  mvMin3=1023;mvMax3=0;mvMin4=1023;mvMax4=0;mvDip=0;base3=-1;base4=-1;}
void markerHit(int r,int c,float len){
  ++rd.bands;
  Serial.print(F("IR BAND len cm="));Serial.print(len,1);Serial.print(F(" in cell "));
  Serial.print(r-START_ROW);Serial.print(',');Serial.println(c-START_COL);
  if(!possibleCell(r,c))return;
  if(idAt(r,c)==START_ID){Serial.println(F("  (start cell: ignored)"));return;}
  if(goalRow<0){
    if(extentFull() && !isCorner(r,c)){Serial.println(F("  (not a corner of the 4x4: ignored)"));return;}
    goalRow=r;goalCol=c;
    Serial.print(F("EXIT MARKER FOUND: cell "));Serial.print(r-START_ROW);Serial.print(',');Serial.println(c-START_COL);
    evLog(E_EXIT,0,0,evCellRC(r,c));
    exitSignalPending=true;                       // shown (3 s stop + LED) at the next cell stop
  }else if(r!=goalRow||c!=goalCol)Serial.println(F("  (exit cell already known: ignored)"));
}
void boxHit(float startPos,float len){
  const float mid=startPos+MARKER_BOX_CM*0.5f;    // box centre (its far end may not be crossed yet)
  const int k=(int)floorf((mid+CELL_CM*0.5f)/CELL_CM);
  Serial.print(F("IR BOX (11.5 cm black) len cm="));Serial.println(len,1);
  evLog(E_MARK,1,(int16_t)(len*10),evCellRC(row+k*DR[heading],col+k*DC[heading]));
  markerHit(row+k*DR[heading],col+k*DC[heading],len);
}
int16_t mvMin3=1023,mvMax3=0,mvMin4=1023,mvMax4=0,mvDip=0;
float base3=-1,base4=-1;                       // floor level of A3 / A4 during the move (-1 = take the first sample)
// 2026-12-12 event log (battery only, 4.06 V): the cell floor reads 1023 like the box, the white bands
// 826-852 (above the fixed A white limits 810/817 -> missed). So the marker is now found RELATIVE to
// the floor: a band = A3 AND A4 at least A_BAND_DIP below the running floor level for 1.5-6 cm; the
// box = the black right after a band, ended by the next band (or by the move end), 8-16 cm long.
// Works on USB (floor ~960, band ~560-730) and on battery (floor 1023, band ~830-850).
const float A_BAND_DIP = 120.0f;
const float A_BASE_DECAY = 0.05f;              // per sample (~3 ms)
// Move ended while still on the box: accept if already long enough.
void boxFinish(float pos){
  if(box.in){const float len=pos-box.start;box.in=false;
    if(len>=MARKER_MIN_BLACK_CM && len<=MARKER_MAX_BLACK_CM)boxHit(box.start,len);}
}
// pos = IR position ahead of the centre of the cell where the move started (cm).
void bandSample(float pos){
  const int16_t a3=analogRead(IR_PINS[3]),a4=analogRead(IR_PINS[4]);
  if(a3<mvMin3)mvMin3=a3;
  if(a3>mvMax3)mvMax3=a3;
  if(a4<mvMin4)mvMin4=a4;
  if(a4>mvMax4)mvMax4=a4;
  if(base3>=0){const int16_t d=(int16_t)min(base3-a3,base4-a4);if(d>mvDip)mvDip=d;}  // deepest A3+A4 dip
  const bool w=a3<base3-A_BAND_DIP && a4<base4-A_BAND_DIP;
  const bool b=a3>=base3-A_BAND_DIP*0.5f && a4>=base4-A_BAND_DIP*0.5f;
  // Floor level = peak hold with a slow decay (~15 counts/s). An average followed the soft edge of
  // the band down (log 135552: A3 1023 -> 841 but no band), a peak hold cannot.
  if(base3<0){base3=a3;base4=a4;}
  base3=(a3>base3)?a3:base3-A_BASE_DECAY;
  base4=(a4>base4)?a4:base4-A_BASE_DECAY;
  if(band.st!=2){
    if(b){band.st=1;band.deb=0;}
    else if(w && band.st==1){if(++band.deb>=2){
      band.st=2;band.deb=0;band.wStart=pos;
      if(box.in){                                 // next band: the box between them has ended
        const float len=pos-box.start;box.in=false;
        if(len>=MARKER_MIN_BLACK_CM && len<=MARKER_MAX_BLACK_CM)boxHit(box.start,len);
      }
    }}
    else band.deb=0;
  }else{
    if(b){
      if(++band.deb>=2){
        const float len=pos-band.wStart;band.st=1;band.deb=0;
        if(len>=BAND_MIN_CM && len<=BAND_MAX_CM){
          const float mid=band.wStart+len*0.5f;
          const int k=(int)floorf((mid+CELL_CM*0.5f)/CELL_CM);
          evLog(E_MARK,0,(int16_t)(len*10),evCellRC(row+k*DR[heading],col+k*DC[heading]));
          markerHit(row+k*DR[heading],col+k*DC[heading],len);
          box.in=true;box.start=pos;              // the box starts where the band ends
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
      if(millis()-settle>=(speedRun?SR_TURN_SETTLE_MS:TURN_SETTLE_MS))return true;
    }else{
      settle=0;
      int p=fabs(e)>TURN_SLOW_DEG?(speedRun?SR_TURN_PWM:TURN_PWM):TURN_SLOW_PWM;
      if(e>0)drive(p,-p);else drive(-p,p);
    }
    if(millis()-t0>4000UL){haltMotors();Serial.println(F("TURN TIMEOUT"));evLog(E_TURNTO,0,0,0);return false;}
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
    Serial.print(F("HEADING FIX deg="));Serial.println(yawDeg-gridYaw,1);evLog(E_HEADFIX,0,(int16_t)((yawDeg-gridYaw)*10),0);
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
bool fixLateral(float lat,float front,float minCm=LAT_FIX_CM){
  if(fabs(lat)<minCm)return false;
  const float a=LAT_FIX_DEG*0.01745329f;
  const float diag=fabs(lat)/sinf(a), gain=diag*cosf(a);
  if(front>0 && front-gain<FRONT_CENTRE_CM+3.0f){Serial.println(F("SIDE FIX skipped: no room ahead"));return false;}
  Serial.print(F("SIDE FIX: off centre cm="));Serial.println(lat,1);evLog(E_SIDEFIX,0,(int16_t)(lat*10),0);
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
  const uint8_t oldHeading=heading;
  uint8_t diff=(newHeading-heading)&3;
  if(diff==0)return true;
  if(fabs(alongCm)>(speedRun?SR_ALONG_FIX_CM:ALONG_FIX_CM)){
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
  evLog(E_TURN,(uint8_t)((oldHeading<<4)|newHeading),ok && heading==newHeading,0);
  // 2026-12-14 (faster turns): no blocking evFlush() here; the next move writes the log while driving (evPump).
  return ok && heading==newHeading;
}
// Drive up to n cells straight. Returns the number of cells advanced.
// frontHint: a fresh front reading (cm, -1 = no echo) or -2 to measure here.
bool lastMoveFault=false, lastMoveContact=false;
// ---- IR trace (diagnostic only, 4x4 moves): A3/A4 every 0.5 cm, printed after the move
// so it does not slow the drive loop. Position = IR distance from the start-cell centre.
const uint8_t TRACE_MAX=90;
const float TRACE_STEP_CM=0.5f;
int16_t trPos[TRACE_MAX],trA3[TRACE_MAX],trA4[TRACE_MAX];
uint8_t trN=0;
int16_t trMin[8];float trMinCm[8],trNext;          // lowest reading of every sensor in the move
void traceReset(float startPos){trN=0;for(uint8_t i=0;i<8;i++){trMin[i]=1024;trMinCm[i]=0;}trNext=startPos;}
void traceSample(float pos){
  int16_t v[8];
  for(uint8_t i=0;i<8;i++){v[i]=analogRead(IR_PINS[i]);if(v[i]<trMin[i]){trMin[i]=v[i];trMinCm[i]=pos;}}
  if(pos>=trNext && trN<TRACE_MAX){trPos[trN]=(int16_t)lroundf(pos*10.0f);trA3[trN]=v[3];trA4[trN]=v[4];++trN;trNext=pos+TRACE_STEP_CM;}
}
void tracePrint(){
  Serial.print(F("IR TRACE A3/A4 (white below "));Serial.print(IR_A_WHITE_BELOW[3]);Serial.print('/');
  Serial.print(IR_A_WHITE_BELOW[4]);Serial.print(F(", black from "));Serial.print(IR_A_BLACK[3]);Serial.print('/');
  Serial.print(IR_A_BLACK[4]);Serial.println(F("), cm from start-cell centre:"));
  for(uint8_t i=0;i<trN;i++){
    Serial.print(' ');Serial.print(trPos[i]/10.0f,1);Serial.print(':');Serial.print(trA3[i]);Serial.print('/');Serial.print(trA4[i]);
    if(i%8==7||i==trN-1)Serial.println();
  }
  Serial.print(F("IR MIN A0..A7 (value@cm, W = below its white limit):"));
  for(uint8_t i=0;i<8;i++){
    Serial.print(' ');Serial.print(trMin[i]);Serial.print('@');Serial.print(trMinCm[i],1);
    if(trMin[i]<IR_A_WHITE_BELOW[i])Serial.print('W');
  }
  Serial.println();
}
// Side wall <-> open change tracker for one side sensor (open-cell fix 2).
struct EdgeTrack {
  int8_t st;      // confirmed state: -1 unknown, 0 open, 1 wall
  float posSt;    // last sensor position that matched st
  float posCand;  // first sensor position of the new state
  uint8_t cand;   // readings in a row with the new state
  void reset(){st=-1;cand=0;}
  // pos = sensor position from the move's start-cell centre. Returns true + edge position on a confirmed change.
  bool feed(float d,float pos,float &edge,bool &toOpen){
    int8_t c;
    if(d>0 && d<EDGE_WALL_CM)c=1; else if(d<=0 || d>EDGE_OPEN_CM)c=0; else return false;
    if(st<0){st=c;posSt=pos;cand=0;return false;}
    if(c==st){posSt=pos;cand=0;return false;}
    if(cand==0)posCand=pos;
    if(++cand<2)return false;                  // 2 readings in a row confirm the change
    edge=0.5f*(posSt+posCand);toOpen=(c==0);
    st=c;posSt=pos;cand=0;
    return true;
  }
};
uint8_t moveForward(uint8_t n,int maxPwm,float frontHint){
  haltMotors();lastMoveFault=false;lastMoveContact=false;
  float f0=frontHint<-1.5f?pingMedian(FRONT_TRIG,FRONT_ECHO):frontHint;
  const float nominal=n*CELL_CM-alongCm;
  float encTarget=nominal;
  bool frontLocked=false;                    // target measured from a front wall: edges do not move it
  if(f0>0 && fabs((f0-FRONT_CENTRE_CM)-nominal)<=FRONT_PRIORITY_CM){
    encTarget=f0-FRONT_CENTRE_CM+2.0f;frontLocked=true;
    Serial.print(F("MOVE front wall at cm="));Serial.println(f0,1);
  }
  if(encTarget<1.0f)return 0;
  Serial.print(F("MOVE cells="));Serial.print(n);Serial.print(F(" cm="));Serial.println(encTarget,1);
  const float along0=alongCm;
  bandReset();
  const bool tracing=bandWatch;
  if(tracing)traceReset(along0+IR_TO_AXLE_CM);
  uint32_t l0,r0;takeTicks(l0,r0);
  uint32_t pl=l0,pr=r0;
  const unsigned long t0=millis();
  unsigned long movedL=t0,movedR=t0,lastPing=0,lastRamp=t0,tF=t0,tL=0,tR=0;
  // speed run, saved-path moves only: the whole speed profile +SR_MOVE_BOOST (start, slow-down curve, top)
  const int boost=(speedRun && maxPwm==REPLAY_PWM)?SR_MOVE_BOOST:0;
  maxPwm+=boost;
  float fNow=f0,lNow=-1,rNow=-1,base=START_PWM+boost;
  uint8_t slot=0,closeCount=0,reason=0; // 1 stall, 2 timeout, 3 gyro, 4 abort, 5 wall contact
  uint8_t contactL=0,contactR=0;
  float latEst=0,latAge=1000.0f,lastProg=0;
  EdgeTrack edL,edR;edL.reset();edR.reset();
  float adj=0,edgeLastErr=0;uint8_t edgeN=0;  // adj = edge correction added to the encoder distance
  while(true){
    if(serialAbort()){reason=4;break;}
    updateGyro();
    if(!gyroGood){reason=3;break;}
    const unsigned long now=millis();
    uint32_t l,r;takeTicks(l,r);
    const float prog=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
    if(bandWatch)bandSample(along0+prog+IR_TO_AXLE_CM);
    if(tracing)traceSample(along0+prog+IR_TO_AXLE_CM);
    runDiagSample(!secB);
    evPump();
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
      // which sensor: explore F,L,F,R (each side every 60 ms); speed run F,L,R (each side every 45 ms)
      const uint8_t which=speedRun?slot:(slot%2==0?0:(slot==1?1:2));
      if(which==0){
        float d=ping(FRONT_TRIG,FRONT_ECHO,6000UL);
        fNow=d;tF=now;
        if(d>0 && d<=FRONT_CENTRE_CM+FRONT_STOP_EXTRA_CM)++closeCount; else closeCount=0;
        if(closeCount>=2 || (d>0 && d<FRONT_SAFETY_CM))break;
      }else if(which==1){
        lNow=ping(LEFT_TRIG,LEFT_ECHO,SIDE_PING_US);tL=now;freshSide=true;
        contactL=(lNow>0 && lNow<SIDE_CONTACT_CM)?contactL+1:0;
      }else{
        rNow=ping(RIGHT_TRIG,RIGHT_ECHO,SIDE_PING_US);tR=now;freshSide=true;
        contactR=(rNow>0 && rNow<SIDE_CONTACT_CM)?contactR+1:0;
      }
      if(which!=0){                           // a side was just pinged: look for a cell edge
        const float sPos=along0+adj+prog+SIDE_SENSOR_FORWARD_CM;
        float edge;bool toOpen;
        const bool hit=(which==1)?edL.feed(lNow,sPos,edge,toOpen):edR.feed(rNow,sPos,edge,toOpen);
        if(hit && fabs(yawErr)<=EDGE_MAX_YAW_DEG){
          const float e=toOpen?edge-EDGE_LAG_CM:edge+EDGE_LAG_CM;
          const float b=CELL_CM*roundf((e-CELL_CM*0.5f)/CELL_CM)+CELL_CM*0.5f;
          const float err=b-e;                 // + = robot is further than the encoder says
          if(fabs(err)<=EDGE_TRUST_CM){
            const float d=constrain(adj+EDGE_GAIN*err,-6.0f,6.0f)-adj;
            adj+=d;if(!frontLocked)encTarget-=d;
            edgeLastErr=err;++edgeN;
            Serial.print(F("CELL EDGE "));Serial.print(which==1?'L':'R');Serial.print(toOpen?F(" wall->open"):F(" open->wall"));
            Serial.print(F(" err cm="));Serial.print(err,1);Serial.print(F(" shift="));Serial.println(adj,1);
          }
        }
      }
      slot=speedRun?(slot+1)%3:(slot+1)&3;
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
    float want=min((float)maxPwm,MIN_PWM+boost+DECEL_PWM_PER_CM*max(0.0f,remaining));
    if(fabs(yawDeg-gridYaw)>8.0f)want=min(want,80.0f);
    if(dangerL||dangerR)want=min(want,(float)DANGER_PWM);
    float dt=(now-lastRamp)*0.001f;lastRamp=now;
    base=(want>base)?min(want,base+RAMP_PWM_PER_S*dt):want;
    // speed run: stronger heading hold so the wall correction keeps up at REPLAY_PWM
    const float hKp=speedRun?SR_HEAD_KP:HEAD_KP, tMax=speedRun?(float)SR_TRIM_MAX:(float)TRIM_MAX;
    float trim=hKp*(gridYaw+yawOffset-yawDeg)-HEAD_KD*gyroRate;
    trim=constrain(trim,-tMax,tMax);
    drive(constrain((int)roundf(base+trim),0,255),constrain((int)roundf(base-trim),0,255));
    delay(2);
  }
  haltMotors();waitMs(speedRun?SR_MOVE_END_MS:100UL);
  const float prog=travelledCm(l0,r0);
  if(bandWatch)boxFinish(along0+prog+IR_TO_AXLE_CM);
  if(reason){
    lastMoveFault=true;
    lastMoveContact=(reason==1||reason==5);
    Serial.print(F("MOVE FAULT: "));
    Serial.print(reason==1?F("encoder stall"):reason==2?F("timeout"):reason==3?F("gyro"):reason==4?F("abort"):F("wall contact"));
    Serial.print(F(" L/R="));Serial.print(lNow,1);Serial.print('/');Serial.print(rNow,1);
    Serial.print(F(" yawErr="));Serial.println(yawDeg-gridYaw,1);
  }
  const float total=alongCm+prog+adj;
  if(edgeN)evLog(E_EDGE,edgeN,(int16_t)(adj*10),(int16_t)(edgeLastErr*10));
  int moved=(int)floorf((total+CELL_CM*0.5f)/CELL_CM);
  moved=constrain(moved,0,(int)n);
  evLog(E_MOVE,reason,(int16_t)(prog*10),moved);
  if(tracing){evLog(E_IR3,0,mvMin3,mvMax3);evLog(E_IR4,0,mvMin4,mvMax4);}
  evLog(E_VCC,0,(int16_t)readVccMv(),tracing?mvDip:-1);
  // 2026-12-14 (faster turns): no blocking evFlush() here; written at the cell scan (explore),
  // during the next move (replay), or by stopRun / finish.
  alongCm=total-moved*CELL_CM;
  float f=speedRun?ping(FRONT_TRIG,FRONT_ECHO,16000UL):pingMedian(FRONT_TRIG,FRONT_ECHO);   // speed run: one ping
  if(f>0 && f<FRONT_WALL_CM){
    float a=FRONT_CENTRE_CM-f;
    if(fabs(a-alongCm)<=FRONT_PRIORITY_CM)alongCm=a;
  }
  alongCm=constrain(alongCm,-10.0f,10.0f);
  Serial.print(F("MOVE END cm="));Serial.print(prog,1);Serial.print(F(" cells="));Serial.print(moved);
  Serial.print(F(" offset cm="));Serial.println(alongCm,1);
  if(tracing)tracePrint();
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
  rd.stopped=1;rd.secB=secB;rd.tSec=(uint16_t)secs();if(LOGS_ON)EEPROM.put(EE_RUN,rd);
  Serial.print(F("STOPPED: "));Serial.println(why);
  {const char *w=(const char*)why;char ch[4];for(uint8_t i=0;i<4;i++){ch[i]=pgm_read_byte(w+i);if(!ch[i]){for(;i<4;i++)ch[i]=' ';}}
   evLog(E_STOP,state,(int16_t)((ch[0]<<8)|(uint8_t)ch[1]),(int16_t)((ch[2]<<8)|(uint8_t)ch[3]));evFlush();}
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
  if(exitSignalPending){exitSignalPending=false;foundSignal(false);}   // 4x4 exit was seen in the last move
  fixHeading();
  biasBegin();                                       // gyro zero measured during the pings (robot still)
  const float f=pingMedian(FRONT_TRIG,FRONT_ECHO);
  const float l=pingMedian(LEFT_TRIG,LEFT_ECHO);
  const float r=pingMedian(RIGHT_TRIG,RIGHT_ECHO);
  refreshGyroBias();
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
    evLog(E_FINISH,0,0,evCell());
    foundSignal(true);                            // robot is stopped on the finish: 3 s + LED stays on
    printIR();
  }
  Serial.print(secB?F("B CELL "):F("A CELL "));Serial.print(row-START_ROW);Serial.print(',');Serial.print(col-START_COL);
  Serial.print(F(" facing "));Serial.print(DIR_CH[heading]);
  Serial.print(F(" F/L/R="));Serial.print(f,1);Serial.print('/');Serial.print(l,1);Serial.print('/');Serial.print(r,1);
  Serial.print(F(" visited="));Serial.print(visitedCount);Serial.print(F(" t="));Serial.println(secs(),1);
  if(secB)rd.cellsB=visitedCount; else rd.cellsA=visitedCount;
  rd.secB=secB;rd.tSec=(uint16_t)secs();if(LOGS_ON)EEPROM.put(EE_RUN,rd);
  evLog(E_CELL,(uint8_t)(heading|(secB?4:0)),evCell(),visitedCount);
  evLog(E_FLR,r>0?(uint8_t)min(254.0f,r*2.0f):255,(int16_t)(f*10),(int16_t)(l*10));
  evFlush();
}
void recoverFromContact(){
  Serial.print(F("WALL CONTACT RECOVERY: back cm="));Serial.println(RECOVER_BACK_CM,1);evLog(E_WALLREC,0,0,0);
  const float a=(yawDeg-gridYaw)*0.01745329f;
  alongCm-=driveShort(-RECOVER_BACK_CM,yawDeg)*cosf(a);
  if(alongCm<-CELL_CM*0.5f){row-=DR[heading];col-=DC[heading];alongCm+=CELL_CM;}
  if(!rotateTo(gridYaw))snapHeadingToGyro();
  if(!speedRun)fixLateral(measureLateral(),pingMedian(FRONT_TRIG,FRONT_ECHO));   // speed run: the next move steers it out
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
  evLog(E_PROVEN,secB,0,0);evFlush();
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
int lineL=0,lineR=0;                            // last line-follower wheel commands (slew limiter)
// Smooth: the forward speed (average) changes slowly (this is what pitches the IR array onto the
// floor), the steering (difference) faster, so the PD can still hold the line.
void lineDrive(int l,int r){
  int avg=(lineL+lineR)/2,dif=(lineL-lineR)/2;
  avg+=constrain((l+r)/2-avg,-LINE_DECEL_PWM,LINE_SLEW_PWM);
  dif+=constrain((l-r)/2-dif,-LINE_DIFF_SLEW,LINE_DIFF_SLEW);
  lineL=avg+dif;lineR=avg-dif;
  drive(lineL,lineR);
}
void startB(float along);

// Drive along the saved / proven route to the goal (A: exit cell, B: finish).
void routeStep(){
  if(row==goalRow && col==goalCol){
    if(!secB){
      if(leaveA())state=ST_LINE; else stopRun(F("could not face the 4x4 exit"));
    }else{
      haltMotors();state=ST_DONE;digitalWrite(LED_PIN,HIGH);
      Serial.print(F("RUN "));Serial.print(runCount+1);Serial.print(F(" 9x9 FINISH REACHED, total s="));Serial.println(secs(),2);
      evLog(E_FINREACH,0,0,0);evFlush();
      if(!irOnFinishB())Serial.println(F("(IR does not see white here - check the position)"));
      printIR();
    }
    return;
  }
  if(speedRun){
    // SPEED RUN: route with turn cost (fewer turns, maybe a few cells longer), confirmed edges only.
    // No fixHeading stop; the heading is corrected while driving / in the turn.
    uint8_t d=0,n=0;
    if(!turnRouteNext(d,n)){stopRun(F("robot is off the saved route"));return;}
    // The next turn is known. One quick ping per side for the offset that becomes the
    // along position after the turn, pivot at once, one front ping, drive. No side fix: after the
    // turn the sideways offset is the old along offset (centred before the turn), the move steers it out.
    if(d!=heading){
      float l=ping(LEFT_TRIG,LEFT_ECHO,SIDE_PING_US),rr=ping(RIGHT_TRIG,RIGHT_ECHO,SIDE_PING_US),lat;
      lateralOffset(l,rr,12.0f,lat,yawDeg-gridYaw);
      if(!turnTo(d,lat)){if(aborted)stopRun(F("abort"));return;}
    }
    handleMoveResult(moveForward(n,REPLAY_PWM,ping(FRONT_TRIG,FRONT_ECHO,16000UL)));
    if(aborted)stopRun(F("abort"));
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
  // 2026-12-14 (faster turns): the front reading for the side fix is reused by the move
  // (measured again only if the side fix moved the robot).
  float front=pingMedian(FRONT_TRIG,FRONT_ECHO);
  if(fixLateral(measureLateral(),front))front=-2.0f;
  handleMoveResult(moveForward(n,REPLAY_PWM,front));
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
// Line follower = the user's line_test.cpp logic (2026-12-13):
// signal = value - per-sensor threshold, weighted position, PD (KP 0.018, KD 0.035), base 75 / max 90 /
// min 25, no wheel reverse while following. Line lost (3 samples) -> smooth stop, slow reverse until any
// sensor sees black (max 6 cm), turn in place toward the line until centred (limited, never spins
// round onto the old line) -> carry on; turn limit reached = stop.
// A0 is on the RIGHT: negative error = line on the right = turn clockwise.
// Kept from before: 9x9 board detection (hand-off), front-wall stop, gyro check, event log.
// Returns true when the black 9x9 board is under the array (edgeL/R = encoder counts at its edge).
const int LT_THRESHOLD[8] = {835, 807, 830, 843, 848, 810, 848, 920};
// 2026-12-14 (user: +25): base 75 -> 100, max 90 -> 115 (max must stay above base for steering room).
const int LT_BASE_SPEED = 100, LT_MAX_SPEED = 115, LT_MIN_SPEED = 25, LT_SEARCH_SPEED = 40;
const float LT_KP = 0.018f, LT_KD = 0.035f;
const uint8_t LT_LOST_CONFIRM = 3;
const int LT_REVERSE_SPEED = 40;
const float LT_REVERSE_MAX_CM = 6.0f, LT_PIVOT_MAX_CM = 15.0f;
const int LT_CENTRED_ERROR = 1000, LT_RAMP_STEP = 3;
// 2026-12-14 (user: at the sharp turn the robot reversed twice). Line lost while it was on the outer
// sensors (|error| >= LT_SHARP_EDGE_ERR = A0/A1 or A6/A7) = the line turned away: pivot toward it at
// once, slowing from the line speed straight into the pivot, no reverse. Gyro limit LT_SHARP_MAX_DEG;
// not found -> turn back and use the old reverse recovery.
const int LT_SHARP_EDGE_ERR = 1500;           // was 2000 (log: lost at 180 cm off the A2 side -> reversed)
const float LT_SHARP_MAX_DEG = 120.0f;
// 2026-12-14 (user: sharp turn missed at the higher speed). (a) The line counts as "left at the edge"
// if it was at |error| >= LT_SHARP_EDGE_ERR at ANY time in the last LT_EDGE_MEMORY_MS (at speed it can
// jump off between two readings). (b) Slow down before the line is lost: |error| >= LT_EDGE_SLOW_ERR
// lowers the base speed to LT_EDGE_PWM (down 6 / up 3 PWM per 6 ms loop), so the axle does not run
// past the corner before the pivot.
const unsigned long LT_EDGE_MEMORY_MS = 100;
const int LT_EDGE_SLOW_ERR = 2500, LT_EDGE_PWM = 60;
const int LT_BASE_DOWN = 6, LT_BASE_UP = 3;
// 2026-12-13 hand-push trace on the upward ramp before Section B (logs/ir_trace_20261213_115941.log):
// the white next to the line read 650-1020 (A0-A2 above their thresholds) while the line read 1023,
// so the white counted as line and the robot steered off toward A0. A sensor now counts as line only
// when it is ALSO within LT_REL_MARGIN of the darkest sensor of the same reading. Flat bridge (white
// ~50, line 1023): unchanged. All sensors dark: all count (error ~0, drives straight, as before).
const int LT_REL_MARGIN = 60;
const uint8_t LT_ALL_DARK = 6;             // this many sensors on "line" = whole array dark (ramp crest / board)
bool ltReadLine(int &error){
  long positionTotal=0,signalTotal=0;
  int v[8],mx=0;uint8_t dark=0;
  for(uint8_t i=0;i<8;i++){v[i]=analogRead(IR_PINS[i]);if(v[i]>mx)mx=v[i];}
  for(uint8_t i=0;i<8;i++){
    const int thr=max(LT_THRESHOLD[i],mx-LT_REL_MARGIN);
    const int signal=max(0,v[i]-thr);
    if(signal>0){positionTotal+=long(signal)*LINE_POS[i];signalTotal+=signal;++dark;}
  }
  if(signalTotal==0)return false;
  error=(dark>=LT_ALL_DARK)?0:positionTotal/signalTotal;   // (nearly) all dark: no direction, drive straight
  return true;
}
void ltSet(int l,int r){lineL=l;lineR=r;drive(l,r);}
void ltStep(int l,int r){      // one ramp step toward the target (gyro + log keep running)
  ltSet(lineL+constrain(l-lineL,-LT_RAMP_STEP,LT_RAMP_STEP),lineR+constrain(r-lineR,-LT_RAMP_STEP,LT_RAMP_STEP));
  updateGyro();evPump();delay(6);
}
void ltRampTo(int l,int r){while(lineL!=l||lineR!=r)ltStep(l,r);}
// Returns true when the line is back near the centre; false = give up (robot stopped).
// 2026-12-13 (user: on a straight the recovery turned too far and the robot reached the 9x9 start
// tilted). The IR is only 4.7 cm ahead of the axle, so pivoting an edge-sensor line to the centre
// needs ~35-40 deg. Now: reverse until the line is near the centre (reversing along the heading
// brings it back by itself); line seen but not centred at the end of the reverse = just follow again
// (the PD straightens gently, no pivot). Pivot in place only when the line is not under the array
// at all after the reverse (the L corner: the line turned away).
bool ltRecover(int &lastError,float lineCm,int recentEdge){
  // recentEdge: error of the line at the edge within the last LT_EDGE_MEMORY_MS (0 = none)
  const int edgeE=abs(lastError)>=LT_SHARP_EDGE_ERR?lastError:recentEdge;
  int dir=((edgeE?edgeE:lastError)<0)?+1:-1;   // +1 = line on the A0 side = turn right
  int e=0;
  Serial.println(dir>0?F("LINE LOST: recovery (line was on the right)"):F("LINE LOST: recovery (line was on the left)"));
  evLog(E_LOST,0,(int16_t)lineCm,(int16_t)(yawDeg*10));evIrSnap();++diag.lost;
  if(edgeE!=0){                                  // line left at the edge = sharp turn: pivot now
    Serial.print(F("  line left at the edge (error="));Serial.print(edgeE);Serial.println(F("): sharp turn, pivot without reversing"));
    const float y0=yawDeg;uint8_t centred=0;
    const unsigned long t0=millis();
    while(fabs(yawDeg-y0)<LT_SHARP_MAX_DEG && millis()-t0<3000UL){
      ltStep(dir*LT_SEARCH_SPEED,-dir*LT_SEARCH_SPEED);   // ramps from the line speed into the pivot
      if(ltReadLine(e)&&abs(e)<LT_CENTRED_ERROR){if(++centred>=2)break;}
      else centred=0;
    }
    ltRampTo(0,0);
    if(centred>=2){
      Serial.print(F("  line found, turned deg="));Serial.println(yawDeg-y0,1);
      evLog(E_FOUND,2,(int16_t)lineCm,(int16_t)((yawDeg-y0)*10));
      lastError=e;return true;
    }
    Serial.println(F("  sharp pivot: no line, turning back -> reverse recovery"));
    rotateTo(y0);
  }
  ltRampTo(0,0);
  bool seenNow=false,seenAny=false;int lastSeen=0;
  uint32_t l0,r0;takeTicks(l0,r0);
  const unsigned long ms0=millis();
  while(travelledCm(l0,r0)<LT_REVERSE_MAX_CM && millis()-ms0<2000UL){
    ltStep(-LT_REVERSE_SPEED,-LT_REVERSE_SPEED);
    seenNow=ltReadLine(e);
    if(seenNow){seenAny=true;lastSeen=e;if(abs(e)<LT_CENTRED_ERROR)break;}
  }
  ltRampTo(0,0);
  if(ltReadLine(e)){                             // line under the array after the reverse: follow again
    Serial.print(F("  reverse: line found after cm="));Serial.print(travelledCm(l0,r0),1);
    Serial.print(F(" error="));Serial.println(e);
    lastError=e;evLog(E_FOUND,1,(int16_t)lineCm,0);return true;
  }
  if(seenAny){dir=(lastSeen<0)?+1:-1;Serial.println(F("  reverse: line passed, turning toward it"));}
  else Serial.println(F("  reverse: no line, turning"));
  takeTicks(l0,r0);
  uint8_t centred=0;
  while(travelledCm(l0,r0)<LT_PIVOT_MAX_CM){
    ltStep(dir*LT_SEARCH_SPEED,-dir*LT_SEARCH_SPEED);
    if(ltReadLine(e)&&abs(e)<LT_CENTRED_ERROR){if(++centred>=2)break;}
    else centred=0;
  }
  ltRampTo(0,0);
  if(centred<2){Serial.println(F("  turn limit reached: FAIL-SAFE STOP"));evLog(E_LINESTOP,3,0,0);printIR();return false;}
  Serial.print(F("  line found, turned cm="));Serial.println(travelledCm(l0,r0),1);
  evLog(E_FOUND,0,(int16_t)lineCm,0);
  lastError=e;
  return true;
}
// 2026-12-13 fix 2: the line direction is kept over the WHOLE line stage (reset once in lineStage()),
// so a rejected false board (ramp crest) does not restart the average on the wobbly ramp part.
// The board test only stores bNorth; yawDeg is shifted by it only when the 9x9 start is accepted.
float axisAvg=0,bNorth=0;
int lineAxis=1000;
void wallNorthApply();
void bAcceptNorth(){wallNorthApply();yawDeg-=bNorth;bNorth=0;gridYaw=0;heading=0;}
bool followLineToB(uint32_t &edgeL,uint32_t &edgeR){
  int lastError=0;
  uint8_t blackSamples=0,frontClose=0,lostCount=0;
  const int ltBase=LT_BASE_SPEED+(speedRun?SR_LINE_BOOST:0), ltMax=LT_MAX_SPEED+(speedRun?SR_LINE_BOOST:0);   // speed run: +25
  int curBase=ENTRY_PWM;                         // base speed now (slows near a sharp turn)
  int edgeErr=0;unsigned long edgeMs=0;          // last time the line was at the edge
  unsigned long lastPing=0,tLoop=micros();
  uint32_t l0,r0;takeTicks(l0,r0);
  lineL=ENTRY_PWM;lineR=ENTRY_PWM;               // the acquire drive hands over still moving at ENTRY_PWM
  Serial.println(F("LINE FOLLOW: start"));
  while(!serialAbort()){
    while(micros()-tLoop<LINE_PERIOD_US){}
    tLoop=micros();
    evPump();
    updateGyro();if(!gyroGood){haltMotors();Serial.println(F("LINE STOP: gyro"));evLog(E_LINESTOP,1,0,0);return false;}
    const unsigned long now=millis();
    if(now-lastPing>=30UL){
      lastPing=now;
      const float f=ping(FRONT_TRIG,FRONT_ECHO,3000UL);
      frontClose=(f>0 && f<LINE_FRONT_STOP_CM)?frontClose+1:0;
      if(frontClose>=LINE_FRONT_CLOSE){haltMotors();Serial.print(F("LINE STOP: front close cm="));Serial.println(f,1);evLog(E_LINESTOP,2,0,0);return false;}
    }
    const LineRead lr=readLine();                // board detection only
    int error=0;
    const bool lineFound=ltReadLine(error);
    uint32_t l,r;takeTicks(l,r);
    const float lineCm=((l-l0)/LEFT_TICKS_PER_CM+(r-r0)/RIGHT_TICKS_PER_CM)*0.5f;
    diagSample(lineCm);
    // ---- 9x9 board: nearly the whole array black while driving straight along a grid axis
    const float axisErr=yawDeg-90.0f*roundf(yawDeg/90.0f);
    if(lr.dark>=B_BLACK_SENSORS &&           // 2026-12-13 (user): line length NOT used
       fabs(axisErr)<=B_MAX_AXIS_DEG && fabs(gyroRate)<=B_MAX_RATE_DPS){
      if(blackSamples==0){edgeL=l;edgeR=r;}
      if(blackSamples<255)++blackSamples;
      const float blackCm=((l-edgeL)/LEFT_TICKS_PER_CM+(r-edgeR)/RIGHT_TICKS_PER_CM)*0.5f;
      if(blackSamples>=B_BLACK_SAMPLES && blackCm>=B_BLACK_CM){
        haltMotors();
        // North of the 9x9 = the averaged direction of the straight line just followed.
        bNorth=(lineAxis!=1000)?lineAxis*90.0f+axisAvg:90.0f*roundf(yawDeg/90.0f);
        evLog(E_BOARD,0,(int16_t)lineCm,0);
        Serial.print(F("9x9 BOARD DETECTED after line cm="));Serial.print(lineCm,1);
        Serial.print(F(", 9x9 north (line direction) deg="));Serial.println(bNorth,2);
        printIR();
        return true;
      }
    }else blackSamples=0;
    // ---- direction of the line (for the 9x9 north): average on calm, straight sections
    if(lineFound && abs(error)<600 && fabs(gyroRate)<15.0f){
      const int ax=(int)lroundf(yawDeg/90.0f);
      if(ax!=lineAxis){lineAxis=ax;axisAvg=yawDeg-ax*90.0f;}
      else axisAvg+=0.02f*((yawDeg-ax*90.0f)-axisAvg);
    }
    // ---- LINE LOST: fail-safe recovery
    if(!lineFound){
      if(++lostCount<LT_LOST_CONFIRM)continue;   // short gap: keep the last command
      lostCount=0;
      const int recentEdge=(edgeErr!=0 && millis()-edgeMs<=LT_EDGE_MEMORY_MS)?edgeErr:0;
      if(!ltRecover(lastError,lineCm,recentEdge)){haltMotors();return false;}
      edgeErr=0;curBase=min(curBase,(int)LT_EDGE_PWM);   // wheels stopped: speed up gently again
      tLoop=micros();
      continue;
    }
    lostCount=0;
    if(abs(error)>=LT_SHARP_EDGE_ERR){edgeErr=error;edgeMs=millis();}   // remember the line at the edge
    {const int target=abs(error)>=LT_EDGE_SLOW_ERR?min(ltBase,LT_EDGE_PWM):ltBase;   // slow before a sharp turn
     curBase+=constrain(target-curBase,-LT_BASE_DOWN,LT_BASE_UP);}
    // ---- PD CONTROL (never reverse a wheel while following)
    const int derivative=error-lastError;
    const float correction=-((LT_KP*error)+(LT_KD*derivative));
    lastError=error;
    int ls=constrain((int)(curBase+correction),0,ltMax);
    int rs=constrain((int)(curBase-correction),0,ltMax);
    if(ls>0&&ls<LT_MIN_SPEED)ls=LT_MIN_SPEED;
    if(rs>0&&rs<LT_MIN_SPEED)rs=LT_MIN_SPEED;
    ltSet(ls,rs);
  }
  haltMotors();return false;
}
// On the 9x9 board, heading 0 = along the line.
// 9x9 START (user, 2026-12-13): accepted ONLY on this sequence, the line length is NOT used:
//   black >= 7 cm (board test in the line follower) -> white band 3.5 -> black box 11.5 ->
//   white band 3.5 (centre sensors A3+A4) -> BOTH side walls 2-9 cm.
// Anything that does not match (white longer than a band = still on the bridge, box too short /
// too long) = not the 9x9: back to line following (ENTRY_REJECT). Marker OK but side walls not
// both 2-9 cm, no marker within 40 cm or a wall ahead = stop (ENTRY_STOP).
const float B_WALL_MIN_CM = 2.0f, B_WALL_MAX_CM = 9.0f;   // user 2026-12-13: was 3-7 (log 111151: L/R 3.0/8.1, robot 2.5 cm off centre)
const uint8_t B_ENTRY_TRIES = 3;               // false boards allowed before the run stops
enum EntryResult : uint8_t {ENTRY_OK, ENTRY_REJECT, ENTRY_STOP};
// Both side walls of the 9x9 start cell at 2-9 cm? Logs the readings.
bool bStartWalls(){
  const float l=pingMedian(LEFT_TRIG,LEFT_ECHO),r=pingMedian(RIGHT_TRIG,RIGHT_ECHO);
  const bool ok=l>=B_WALL_MIN_CM && l<=B_WALL_MAX_CM && r>=B_WALL_MIN_CM && r<=B_WALL_MAX_CM;
  Serial.print(F("9x9 START: side walls L/R="));Serial.print(l,1);Serial.print('/');Serial.print(r,1);
  Serial.println(ok?F(" -> start cell confirmed"):F(" -> NOT both 2-9 cm"));
  evLog(E_BWALLS,ok,(int16_t)(l*10),(int16_t)(r*10));
  return ok;
}
EntryResult entryReject(uint8_t why,float cm,const __FlashStringHelper *txt){
  haltMotors();
  Serial.print(F("9x9 ENTRY REJECTED: "));Serial.print(txt);Serial.print(F(" at entry cm="));Serial.println(cm,1);
  evLog(E_BREJECT,why,(int16_t)(cm*10),0);printIR();
  return ENTRY_REJECT;
}
// 2026-12-13 (user): the 9x9 start cell is the only place with walls on BOTH sides (the bridge has
// none), and they begin at the near edge of the start tile. During the entry both side sensors are
// pinged; both walls 2-9 cm on 3 readings in a row = in the start cell (wallStart = entry cm then).
// Marker missed but walls seen -> start by the walls (axle centred 12.5 cm + side-sensor offset after
// wallStart). No walls by B_NO_WALL_CM -> not the 9x9 (ramp crest): back to the line at once.
const float B_NO_WALL_CM = 20.0f;
const float B_WALL_TO_CENTRE_CM = CELL_CM*0.5f+SIDE_SENSOR_FORWARD_CM;   // travel from wall start to axle at cell centre
// 2026-12-13 (log 135306: board detected late, walls already beside the robot when the entry began ->
// "walls begin" too late -> started one cell too far -> 9x9 map shifted, stopped after 3 cells; log 122903:
// ~10 cm short). The start by walls now MEASURES the entrance edge of the start cell (the bridge / board
// margin has no walls; the start cell has both): slow drive with the side sensors, heading held, until
// the both-walls state changes. Side sensor at the edge = axle B_WALL_TO_CENTRE_CM (15.2) behind the centre.
const float B_EDGE_SEEK_CM = 30.0f;            // max travel of each edge search
bool bWallIn(float d){return d>=B_WALL_MIN_CM && d<=B_WALL_MAX_CM;}
// 2026-12-14 (user: in the speed run the robot sometimes starts the 9x9 tilted). The 9x9 north came
// only from the averaged line direction (gyro drift on the bridge, wobble at line speed 125, line
// not exactly square to the walls). The start cell has walls on both sides, and the entry pings
// them every 60 ms while driving straight, so the angle to the walls is measured on the way in:
// a straight-line fit of gap vs travel per side; robot turned theta clockwise from the walls ->
// left gap grows by sin(theta) per cm, right gap shrinks by sin(theta) per cm. The 9x9 north =
// average robot yaw while sampling - theta. Used only with enough wall (WN_MIN_N samples over
// WN_MIN_SPAN_CM per side), |theta| <= WN_MAX_DEG, and L/R agreeing within WN_AGREE_DEG.
const uint8_t WN_MIN_N = 5;
const float WN_MIN_SPAN_CM = 6.0f, WN_MAX_DEG = 15.0f, WN_AGREE_DEG = 5.0f;
struct WallFit { uint8_t n; float sx,sy,sxx,sxy,lo,hi; };
WallFit wfL,wfR; float wfYawSum=0; uint16_t wfYawN=0;
void wallFitReset(){memset(&wfL,0,sizeof(wfL));memset(&wfR,0,sizeof(wfR));wfYawSum=0;wfYawN=0;}
void wallFitAdd(WallFit &w,float d,float cm){
  if(!bWallIn(d)||w.n>=200)return;
  if(w.n==0){w.lo=cm;w.hi=cm;}
  ++w.n;w.sx+=cm;w.sy+=d;w.sxx+=cm*cm;w.sxy+=cm*d;
  if(cm<w.lo)w.lo=cm;
  if(cm>w.hi)w.hi=cm;
  wfYawSum+=yawDeg;++wfYawN;
}
bool wallFitSlope(const WallFit &w,float &slope){       // gap change per cm of travel
  if(w.n<WN_MIN_N || w.hi-w.lo<WN_MIN_SPAN_CM)return false;
  const float den=w.n*w.sxx-w.sx*w.sx;
  if(fabs(den)<1e-3f)return false;
  slope=(w.n*w.sxy-w.sx*w.sy)/den;
  return fabs(slope)<0.5f;
}
void wallNorthApply(){                          // called by bAcceptNorth(): replace bNorth by the wall direction
  float sL,sR;
  const bool okL=wallFitSlope(wfL,sL), okR=wallFitSlope(wfR,sR);
  float th;uint8_t used=0;
  if(okL&&okR){
    const float tL=asinf(sL)*57.2958f, tR=asinf(-sR)*57.2958f;
    if(fabs(tL-tR)<=WN_AGREE_DEG){th=0.5f*(tL+tR);used=1;} else th=0.5f*(tL+tR);
  }else if(okL){th=asinf(sL)*57.2958f;used=1;}
  else if(okR){th=asinf(-sR)*57.2958f;used=1;}
  else th=0;
  if(used && fabs(th)>WN_MAX_DEG)used=0;
  Serial.print(F("9x9 WALL NORTH: samples L/R="));Serial.print(wfL.n);Serial.print('/');Serial.print(wfR.n);
  Serial.print(F(" robot vs walls deg="));Serial.print(th,1);
  if(used && wfYawN){
    const float wallYaw=wfYawSum/wfYawN-th;
    Serial.print(F(" -> north "));Serial.print(bNorth,1);Serial.print(F(" -> "));Serial.println(wallYaw,1);
    bNorth=wallYaw;
  }else Serial.println(F(" -> not used, north stays the line direction"));
  evLog(E_BNORTH,used,(int16_t)(th*10),(int16_t)((min(wfL.n,(uint8_t)255)<<8)|min(wfR.n,(uint8_t)255)));
}
// Drive dir (+1 forward, -1 back) until "both side walls" == wantBoth on 2 L+R readings in a row.
// Returns the cm travelled to the first of those readings, -1 = not found within maxCm.
float bWallSeek(int dir,bool wantBoth,float maxCm){
  uint32_t l0,r0;takeTicks(l0,r0);
  float l=-1,r=-1,firstCm=0;uint8_t slot=0,votes=0;
  unsigned long last=0;const unsigned long t0=millis();
  while(!serialAbort()){
    updateGyro();
    const float cm=travelledCm(l0,r0);
    if(cm>=maxCm||millis()-t0>6000UL)break;
    if(millis()-last>=20UL){
      last=millis();
      if(slot==0)l=ping(LEFT_TRIG,LEFT_ECHO,SIDE_PING_US);
      else if(slot==1){
        r=ping(RIGHT_TRIG,RIGHT_ECHO,SIDE_PING_US);
        if((bWallIn(l)&&bWallIn(r))==wantBoth){if(votes==0)firstCm=cm;
          if(++votes>=2){haltMotors();waitMs(80);return firstCm;}}
        else votes=0;
      }else{const float f=ping(FRONT_TRIG,FRONT_ECHO,3000UL);if(f>0 && f<FRONT_CENTRE_CM)break;}   // forward only
      slot=(slot+1)%(dir>0?3:2);
    }
    const int t=constrain((int)roundf(HEAD_KP*(0.0f-yawDeg)),-10,10);
    drive(dir*SHIFT_PWM+t,dir*SHIFT_PWM-t);
    delay(4);
  }
  haltMotors();waitMs(80);return -1.0f;
}
EntryResult startByWalls(uint32_t edgeL,uint32_t edgeR,float wallStart,const __FlashStringHelper *why){
  haltMotors();waitMs(120);
  const float est=travelledCm(edgeL,edgeR)-wallStart-B_WALL_TO_CENTRE_CM;   // old estimate: axle past the centre (+)
  Serial.print(F("9x9 START BY SIDE WALLS ("));Serial.print(why);Serial.print(F("), estimate axle past centre cm="));Serial.println(est,1);
  evLog(E_BMARK,4,(int16_t)(est*10),0);
  bAcceptNorth();                               // heading 0 = line direction from here on
  const float l=pingMedian(LEFT_TRIG,LEFT_ECHO),r=pingMedian(RIGHT_TRIG,RIGHT_ECHO);
  float along=est;uint8_t how=5;float d=-1;
  uint32_t s0L,s0R;takeTicks(s0L,s0R);int seekDir=-1;          // robot movement during the searches (fallback)
  if(bWallIn(l)||bWallIn(r)){
    // In / past the start cell: back to the start cell (both walls), then back until they end = entrance.
    if((bWallIn(l)&&bWallIn(r)) || bWallSeek(-1,true,B_EDGE_SEEK_CM)>=0)d=bWallSeek(-1,false,B_EDGE_SEEK_CM);
    if(d>=0)how=3;
  }else{
    // No wall at all: still short of the start cell -> forward until both walls begin = entrance.
    seekDir=1;d=bWallSeek(+1,true,B_EDGE_SEEK_CM);
    if(d>=0)how=4;
  }
  if(how!=5){
    const float l2=pingMedian(LEFT_TRIG,LEFT_ECHO),r2=pingMedian(RIGHT_TRIG,RIGHT_ECHO);
    evLog(E_BWALLS,how,(int16_t)(l2*10),(int16_t)(r2*10));
    Serial.println(how==3?F("9x9 START: entrance edge found reversing"):F("9x9 START: entrance edge found forward"));
    // Sensor at the edge (+ the travel after the first reading, ~0.5 cm): axle 15.2 cm behind the centre.
    along=-B_WALL_TO_CENTRE_CM;
    along+=driveShort(B_WALL_TO_CENTRE_CM,0.0f);
  }else{
    Serial.println(F("9x9 START: entrance edge NOT found, using the estimate"));
    evLog(E_BWALLS,5,(int16_t)(l*10),(int16_t)(r*10));
    along+=seekDir*travelledCm(s0L,s0R);          // the searches moved the robot
    if(along>2.0f)along-=driveShort(-along,0.0f);
  }
  bStartWalls();
  startB(along);return ENTRY_OK;
}
EntryResult enterB(uint32_t edgeL,uint32_t edgeR){
  const unsigned long t0=millis();
  uint8_t st=0,deb=0,frontClose=0;             // st: 0 black, 1 near white band, 2 black box, 3 far white band
  float w1Start=0,boxStart=0,boxEnd=0;
  unsigned long lastPing=0;
  uint8_t pingSlot=0,wallVotes=0;
  float sideL=-1,sideR=-1,wallFirst=-1,wallStart=-1;  // wallStart >= 0: both side walls confirmed
  float bb3=-1,bb4=-1;                          // floor level (peak hold), as in the 4x4 marker
  int16_t bmin3=1023,bmin4=1023;                // lowest A3/A4 inside the current band (log)
  Serial.println(F("9x9 ENTRY: looking for the start marker (white 3.5 / black 11.5 / white 3.5)"));
  wallFitReset();                               // start-cell wall angle measured during this entry
  while(!serialAbort()){
    updateGyro();if(!gyroGood){haltMotors();return ENTRY_STOP;}
    const float cm=travelledCm(edgeL,edgeR);   // IR travel since the board edge
    if(millis()-t0>B_ENTRY_TIMEOUT_MS||cm>B_MARKER_MAX_CM){
      haltMotors();Serial.print(F("9x9 ENTRY: start marker not found, cm="));Serial.println(cm,1);printIR();
      evLog(E_BNOTFOUND,0,(int16_t)(cm*10),0);
      if(wallStart>=0)return startByWalls(edgeL,edgeR,wallStart,F("marker not found"));
      return ENTRY_STOP;
    }
    if(wallStart<0 && cm>B_NO_WALL_CM)return entryReject(6,cm,F("no side walls (not the 9x9 start)"));
    if(millis()-lastPing>=20UL){                // front, left, right in turn
      lastPing=millis();
      if(pingSlot==0){
        const float f=ping(FRONT_TRIG,FRONT_ECHO,3000UL);
        frontClose=(f>0 && f<FRONT_CENTRE_CM)?frontClose+1:0;
        if(frontClose>=3){
          haltMotors();Serial.print(F("9x9 ENTRY: wall ahead (no marker) cm="));Serial.println(f,1);
          evLog(E_BREJECT,5,(int16_t)(cm*10),(int16_t)(f*10));
          if(wallStart>=0){bAcceptNorth();startB(FRONT_CENTRE_CM-f);return ENTRY_OK;}
          return ENTRY_STOP;
        }
      }else{
        if(pingSlot==1){sideL=ping(LEFT_TRIG,LEFT_ECHO,SIDE_PING_US);wallFitAdd(wfL,sideL,cm);}
        else{sideR=ping(RIGHT_TRIG,RIGHT_ECHO,SIDE_PING_US);wallFitAdd(wfR,sideR,cm);}
        if(pingSlot==2 && wallStart<0){
          const bool both=sideL>=B_WALL_MIN_CM && sideL<=B_WALL_MAX_CM && sideR>=B_WALL_MIN_CM && sideR<=B_WALL_MAX_CM;
          if(both){if(wallVotes==0)wallFirst=cm;
            if(++wallVotes>=3){wallStart=wallFirst;
              Serial.print(F("9x9 ENTRY: both side walls from cm="));Serial.print(wallStart,1);
              Serial.print(F(" L/R="));Serial.print(sideL,1);Serial.print('/');Serial.println(sideR,1);
              evLog(E_BWALLS,2,(int16_t)(sideL*10),(int16_t)(sideR*10));}}
          else wallVotes=0;
        }
      }
      pingSlot=(pingSlot+1)%3;
    }
    // White = below the B start limits OR a clear dip below the floor level (works at any supply
    // voltage: the board margin / box read ~1023 on battery, ~960+ on USB).
    const int16_t a3=analogRead(IR_PINS[3]),a4=analogRead(IR_PINS[4]);
    if(bb3<0){bb3=a3;bb4=a4;}
    bb3=(a3>bb3)?a3:bb3-A_BASE_DECAY;bb4=(a4>bb4)?a4:bb4-A_BASE_DECAY;
    const bool relW=a3<bb3-A_BAND_DIP && a4<bb4-A_BAND_DIP, relB=a3>=bb3-A_BAND_DIP*0.5f && a4>=bb4-A_BAND_DIP*0.5f;
    const bool w=(irWhiteBS(3)&&irWhiteBS(4))||relW, b=!irWhiteBS(3)&&!irWhiteBS(4)&&relB;
    if(st==1||st==3){if(a3<bmin3)bmin3=a3;if(a4<bmin4)bmin4=a4;}
    if(st==0){                                  // black margin, waiting for the near white band
      if(w){if(++deb>=2){st=1;deb=0;w1Start=cm;bmin3=a3;bmin4=a4;}}else deb=0;
    }else if(st==1){                            // near white band (3.5 cm)
      if(cm-w1Start>BAND_MAX_CM)return wallStart>=0?startByWalls(edgeL,edgeR,wallStart,F("white longer than a band (bridge, not the 9x9)")):entryReject(1,cm,F("white longer than a band (bridge, not the 9x9)"));
      if(b){if(++deb>=2){
        deb=0;
        const float len=cm-w1Start;
        evLog(E_BBAND,0,(int16_t)(w1Start*10),(int16_t)(uint16_t)(((uint16_t)(bmin3>>2)<<8)|(uint16_t)(bmin4>>2)));
        if(len<BAND_MIN_CM){st=0;}             // too short: noise, keep looking
        else{st=2;boxStart=cm;Serial.print(F("9x9 START MARKER: near band cm="));Serial.println(len,1);}
      }}else deb=0;
    }else if(st==2){                            // black box (11.5 cm)
      if(cm-boxStart>MARKER_MAX_BLACK_CM)return wallStart>=0?startByWalls(edgeL,edgeR,wallStart,F("black box too long")):entryReject(3,cm,F("black box too long"));
      if(w){if(++deb>=2){
        deb=0;boxEnd=cm;
        const float boxLen=boxEnd-boxStart;
        if(boxLen<MARKER_MIN_BLACK_CM)return wallStart>=0?startByWalls(edgeL,edgeR,wallStart,F("black box too short")):entryReject(2,cm,F("black box too short"));
        st=3;bmin3=a3;bmin4=a4;
      }}else deb=0;
    }
    if(st==3){                                  // far white band (3.5 cm): held >= 2 cm, or ended
      bool done=cm-boxEnd>=MARKER_MIN_WHITE_CM;
      if(!done && b){if(++deb>=2)done=true;}else if(!done)deb=0;
      if(done){
        haltMotors();waitMs(120);
        const float boxLen=boxEnd-boxStart,centre=(boxStart+boxEnd)*0.5f;
        Serial.print(F("9x9 START MARKER: white / black box cm="));Serial.print(boxLen,1);Serial.println(F(" / white"));
        evLog(E_BMARK,1,(int16_t)(boxLen*10),0);
        // Fix 1 (2026-12-13): walls already confirmed while driving (3 readings 2-9 cm) also count;
        // the stationary re-check alone could stop the run on one reading just outside 2-9 cm.
        if(!bStartWalls() && wallStart<0)return ENTRY_STOP;   // marker OK but never both side walls 2-9 cm
        bAcceptNorth();
        startB(travelledCm(edgeL,edgeR)-centre-IR_TO_AXLE_CM);return ENTRY_OK;
      }
    }
    const int t=constrain((int)roundf(HEAD_KP*(bNorth-yawDeg)-HEAD_KD*gyroRate),-8,8);   // hold the line direction
    evPump();
    drive(ENTRY_PWM+t,ENTRY_PWM-t);
    delay(4);
  }
  haltMotors();return ENTRY_STOP;
}
void lineStage(){
  Serial.print(F("LINE STAGE, t s="));Serial.println(secs(),1);evLog(E_LINE,0,0,0);evFlush();
  uint32_t edgeL=0,edgeR=0;
#ifndef LINE_TO_B_TEST
  if(!exitDrive()){stopRun(F("bridge line not found after the 4x4 exit"));return;}
#endif
  diagBegin();
  axisAvg=0;lineAxis=1000;bNorth=0;             // line direction: once per line stage (kept across rejects)
  for(uint8_t tries=1;;tries++){
    const bool lineOk=followLineToB(edgeL,edgeR);
    diagEnd(lineOk?1:2);
    evFlush();
    if(!lineOk){stopRun(F("line following stopped"));return;}
    const EntryResult er=enterB(edgeL,edgeR);
    evFlush();
#ifdef LINE_TO_B_TEST
    if(er==ENTRY_OK){scanCell();stopRun(F("TRANSITION TEST done (first 9x9 cell scanned)"));return;}
#endif
    if(er==ENTRY_OK)return;
    if(er==ENTRY_STOP){stopRun(F("9x9 start not confirmed (marker + 2 side walls 2-9 cm)"));return;}
    if(tries>=B_ENTRY_TRIES){stopRun(F("9x9 entry rejected 3 times"));return;}
    Serial.println(F("NOT THE 9x9: back to line following"));
  }
}
// Switch to Section B. along = axle position relative to the start cell centre.
// 2026-12-14 (user: set position and angle before the 9x9 speed path). Once, in the start cell,
// before the saved path: heading already squared by fixHeading() to the wall north; sideways
// offset between the two start-cell walls fixed if >= B_SET_LAT_CM; position along the cell from
// a front wall if there is one. ~0.5 s, only before the 9x9 route (speed run).
const float B_SET_LAT_CM = 1.0f;
void bStartSet(){
  const float l=pingMedian(LEFT_TRIG,LEFT_ECHO),r=pingMedian(RIGHT_TRIG,RIGHT_ECHO);
  float f=pingMedian(FRONT_TRIG,FRONT_ECHO),lat;
  const bool haveLat=lateralOffset(l,r,12.0f,lat,yawDeg-gridYaw);
  Serial.print(F("9x9 START SET: L/R/F="));Serial.print(l,1);Serial.print('/');Serial.print(r,1);Serial.print('/');Serial.print(f,1);
  Serial.print(F(" side offset cm="));Serial.println(haveLat?lat:0.0f,1);
  if(haveLat && fixLateral(lat,f,B_SET_LAT_CM))f=pingMedian(FRONT_TRIG,FRONT_ECHO);
  if(f>0 && f<FRONT_WALL_CM){alongCm=constrain(FRONT_CENTRE_CM-f,-10.0f,10.0f);
    Serial.print(F("9x9 START SET: front wall, offset cm="));Serial.println(alongCm,1);}
  fixHeading();
}
void startB(float along){
  haltMotors();
  configureSection(true);
  resetMap();
  const bool have=loadMap();
  row=START_ROW;col=START_COL;heading=0;gridYaw=0;completedMoves=0;failCount=0;
  alongCm=constrain(along,-10.0f,10.0f);
  Serial.print(F("9x9 START: axle offset cm="));Serial.print(alongCm,1);Serial.print(F(" t s="));Serial.println(secs(),1);
  evLog(E_BSTART,0,(int16_t)(alongCm*10),0);evFlush();
  fixHeading();
  if(have && proven && goalRow>=0){state=ST_B_ROUTE;Serial.println(F("9x9: drive the saved shortest path"));printRoute();bStartSet();}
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
    // 2026-12-13 (user): the double reset also wipes the event log and the run / line records.
    {const uint16_t z=0;EEPROM.put(EE_LOGN,z);}
    EEPROM.update(EE_RUN,0);EEPROM.update(EE_DIAG,0);
    Serial.println(F("DOUBLE RESET: saved maps + event log WIPED. Press RESET once to start run 1."));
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

// ---------- Laptop map backup / restore (tools/map_backup.py) ----------
// At boot the robot prints "MAINT?" and listens MAINT_WINDOW_MS for 'k'. With 'k' it never drives:
// the double-reset check is skipped (and its flag cleared), motors stay off, and these line commands work:
//   D            -> "EE aaaa hh hh ..." lines for EEPROM 0..MAINT_END-1 (A + B map records), then "DUMP END"
//   W aaaa hh..  -> write up to 16 bytes at aaaa (only inside 0..MAINT_END-1), reply "OK aaaa" or "ERR"
// Without 'k' the boot goes on as before (only MAINT_WINDOW_MS later). The event log (800+) is never touched.
const int MAINT_END=800;
const uint16_t MAINT_WINDOW_MS=400;
int8_t hexVal(char c){
  if(c>='0'&&c<='9')return c-'0';
  c|=0x20;
  return (c>='a'&&c<='f')?c-'a'+10:-1;
}
void maintDump(){
  char buf[8];
  for(int a=0;a<MAINT_END;a+=16){
    snprintf(buf,sizeof(buf),"EE %04X",a);Serial.print(buf);
    for(int i=0;i<16;i++){snprintf(buf,sizeof(buf)," %02X",EEPROM.read(a+i));Serial.print(buf);}
    Serial.println();
  }
  Serial.println(F("DUMP END"));
}
void maintWrite(const char *s){
  // s = "aaaa hh hh ..." (after the W)
  while(*s==' ')s++;
  long addr=0;uint8_t nd=0;
  while(hexVal(*s)>=0){addr=addr*16+hexVal(*s);s++;nd++;}
  if(nd==0){Serial.println(F("ERR address"));return;}
  uint8_t data[16];uint8_t n=0;
  while(*s){
    while(*s==' ')s++;
    if(!*s)break;
    const int8_t h=hexVal(s[0]),l=s[1]?hexVal(s[1]):-1;
    if(h<0||l<0||n>=16){Serial.println(F("ERR data"));return;}
    data[n++]=uint8_t(h*16+l);s+=2;
  }
  if(n==0||addr<0||addr+n>MAINT_END){Serial.println(F("ERR range"));return;}
  for(uint8_t i=0;i<n;i++)EEPROM.update(int(addr)+i,data[i]);
  char buf[12];snprintf(buf,sizeof(buf),"OK %04X",int(addr));Serial.println(buf);
}
void maintenanceMode(){
  haltMotors();
  EEPROM.update(DOUBLE_RESET_ADDR,0);              // this boot never counts as a reset press
  Serial.println(F("MAINT MODE: motors off. D = dump maps, W aaaa hh.. = write, X = wipe maps. Press RESET to run."));
  char line[80];uint8_t len=0;
  while(true){
    haltMotors();
    digitalWrite(LED_PIN,(millis()/500)%2);        // slow blink = maintenance mode
    while(Serial.available()){
      const char ch=Serial.read();
      if(ch=='\n'||ch=='\r'){
        line[len]=0;
        if(len>0){
          const char c=line[0]|0x20;
          if(c=='d')maintDump();
          else if(c=='w')maintWrite(line+1);
          else if(c=='x'){wipeMaps();Serial.println(F("MAPS WIPED"));}
          else Serial.println(F("ERR command"));
        }
        len=0;
      }
      else if(len<sizeof(line)-1)line[len++]=ch;
    }
  }
}
// Manual wipe without a laptop (2026-12-14, user): a jumper from pin 53 to the GND pin next to it (end of the
// double header) at power-on / RESET. Pin 53 has the internal pull-up, so with no jumper it reads HIGH: a
// loose pin can never wipe (a 5 V jumper would need an external pull-down, else a floating pin could).
// Must read LOW for the whole 1 s check. After the wipe the robot stays stopped (LED fast blink) until the
// jumper is removed, then waits for RESET, so a jumper left in cannot wipe every boot without warning.
const uint8_t WIPE_PIN=53;
void checkWipeJumper(){
  pinMode(WIPE_PIN,INPUT_PULLUP);delay(5);
  for(uint8_t i=0;i<100;i++){if(digitalRead(WIPE_PIN)==HIGH)return;delay(10);}
  haltMotors();wipeMaps();
  Serial.println(F("WIPE JUMPER (pin 53 - GND): maps + robot backups WIPED. Remove the jumper, then press RESET."));
  while(digitalRead(WIPE_PIN)==LOW){haltMotors();digitalWrite(LED_PIN,(millis()/100)%2);delay(5);}
  Serial.println(F("Jumper removed. Press RESET to start run 1."));
  while(true){haltMotors();digitalWrite(LED_PIN,HIGH);delay(50);}
}
bool maintenanceRequested(){
  Serial.println(F("MAINT? send k"));
  const unsigned long t=millis();
  while(millis()-t<MAINT_WINDOW_MS){
    if(Serial.available()&&(Serial.read()|0x20)=='k')return true;
  }
  return false;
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
  if(maintenanceRequested())maintenanceMode();   // laptop map backup / restore; never returns
  checkWipeJumper();                             // jumper pin 53 -> GND at power-on = wipe the maps (never returns)
  printIR();
  vccBootMv=readVccMv();
  diagPrint();
  runDiagPrint();
  evPrint();
  // 2026-12-14 (user): no double-reset wipe any more (power / USB / port resets wiped the maps by accident).
  // Wipe only on purpose: tools/map_backup.py wipe, or serial r while stopped.
  EEPROM.update(DOUBLE_RESET_ADDR,0);
  runDiagBegin();

  restoreMapsFromBackup();                       // missing / broken map -> copy back from the robot backup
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
#ifdef LINE_TO_B_TEST
  // Transition test (env line_to_b): robot placed on the bridge line before the upward ramp.
  // Line following -> 9x9 entry -> first 9x9 cell scan -> stop. No 4x4, no maps saved.
  state=ST_LINE;
  Serial.println(F("LINE -> 9x9 TRANSITION TEST: place the robot on the bridge line"));
#else
  if(mode==3){runCount++;saveMap();}
  speedRun=(mode==3);                           // speed run: no event log, no line record
  if(speedRun)Serial.println(F("SPEED RUN: event log OFF (the old log is kept)"));
#endif
  runStartMs=millis();
  Serial.println(F("GO"));
  evLog(E_GO,mode,(int16_t)vccBootMv,0);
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