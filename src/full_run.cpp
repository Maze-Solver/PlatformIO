// olunga oodutham=====================================================================================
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
// In-move side ping timeout. Was 3000 us: every in-move side reading in today's logs was -1 (no
// echo) while stationary 16 ms pings saw the walls, so the robot never centred while driving.
const unsigned long SIDE_PING_US = 8000UL;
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
const float SHARP_MAX_DEG = 110.0f;           // L corner is 90 deg (was 150: could turn onto the old line)
// L corners (2026-12-12): brake before a pivot / search so the axle does not coast past
// the corner (IR is only 4.7 cm ahead of the axle: once the axle is past, a pivot cannot
// bring the array back onto the new line).
// 2026-12-12 (user: sudden brakes make the IR array hit the floor): no reverse pulse any more.
// Every line-follower wheel command is slew-limited (LINE_SLEW_PWM per 6 ms loop = ~1300 PWM/s),
// and "brake" = ramp both wheels down to 0 (75 -> 0 in ~60 ms) before a pivot / search.
// 2026-12-13 (user: smooth the sudden decelerations): speed-up 6 -> 4 per loop, slow-down its own
// LINE_DECEL_PWM 3 per loop (75 -> 0 in ~150 ms), brake time limit 120 -> 220 ms so it can finish.
const int LINE_SLEW_PWM = 4;                   // forward speed (average of both wheels) increase per 6 ms loop
// 2026-12-13 (user: smoother deceleration): 3 -> 2 (75 -> 0 in ~225 ms)
const int LINE_DECEL_PWM = 2;                  // forward speed decrease (toward 0) per 6 ms loop
const int LINE_DIFF_SLEW = 10;                 // steering (half the wheel difference) per 6 ms loop (S2: was 30)
// 2026-12-13 smoothing S1-S4 and fail-safes F1-F5 (user approved; see followLineToB)
const float LINE_POS_ALPHA = 0.5f;             // S1 line position filter per loop
const float LINE_POS_STEP = 600.0f;            // S1 max change of the filtered position per loop
const float LINE_STEER_MAX = 45.0f;            // S2 steering cap (half the wheel difference, PWM)
const int LINE_INNER_MIN = 15;                 // S3 inner wheel never below this (no 0 <-> 25 flipping)
const float LINE_RATE_SLOW_DPS = 90.0f;        // S3 turn rate that gives the full curve slow-down
const float LINE_COAST_CM = 4.0f;              // S4 short loss: keep going this far ...
const unsigned long LINE_COAST_MS = 400;       //    ... or this long
const int LINE_COAST_PWM = 40;
const int LINE_GOOD_ERR = 600;                 // F1 last good point = line within this of the centre
const float LINE_BACK_EXTRA_CM = 2.0f;         // F1 reverse this much past the last good point
const float LINE_BACK_MIN_CM = 2.0f, LINE_BACK_MAX_CM = 10.0f;
const unsigned long LINE_BACK_MS = 2500;
const uint8_t LINE_FOUND_VOTES = 3;            // samples in a row to accept the line again
const float SEARCH_MAX_DEG = 100.0f;           // F2 pivot at most this far either side of the last good heading
const unsigned long LINE_PIVOT_MS = 8000;
const float LINE_REF_CM = 20.0f;               // F3 travel direction follows the line over ~20 cm
const float LINE_SPIN_DEG = 150.0f;            // F3 this far off the travel direction = spun round
const float LINE_OFF_CM = 4.0f;                // F4 7+ black this long before B_MIN_LINE_CM = off the bridge
const uint8_t LINE_MAX_RECOVER = 8;            // F5 limits for the whole line stage
const float LINE_MAX_CM = 600.0f;
const unsigned long LINE_MAX_MS = 60000;
// Line lost (user): first reverse a little, slowly, looking for the line; then the pivot search.
const float LINE_REVERSE_CM = 5.0f;
const int LINE_REVERSE_PWM = 40;
const unsigned long SHARP_BRAKE_MS = 350;      // ramp-down time limit (220 -> 350 for LINE_DECEL_PWM 2)
// 2026-12-13 (user: only ONE sharp L on the bridge, the rest are curves; smooth deceleration):
// 1 the L pivot is allowed once per line stage; 2 only on a calm approach (|gyro rate| < LINE_L_CALM_DPS);
// 3 line near the edge sensors -> slow toward LINE_EDGE_PWM before it is lost;
// 5 line lost on a curve -> ARC toward the last-seen side (no stop) up to LINE_ARC_MAX_DEG / LINE_ARC_MAX_CM,
//   only then brake + reverse (F1); 7 first sign of the L (3 dark from one edge) -> slow to LINE_L_APPROACH_PWM.
const float LINE_L_CALM_DPS = 30.0f;
const float LINE_EDGE_POS = 1500.0f, LINE_EDGE_FULL = 2500.0f;   // |posF| where the edge slow-down starts / is full
const int LINE_EDGE_PWM = 48;
const float LINE_EDGE_STEP = 1.0f;             // base PWM drop per loop for edge / L approach (normal 0.5)
const int LINE_ARC_OUTER = 45, LINE_ARC_INNER = 10;
const float LINE_ARC_MAX_DEG = 45.0f, LINE_ARC_MAX_CM = 12.0f;
const float LINE_ARC_POS = 800.0f;             // |posF| at the loss above which it was a curve (arc at once)
const uint8_t LINE_ARC_VOTES = 2;
const int LINE_L_APPROACH_PWM = 40;
const unsigned long LINE_L_APPROACH_MS = 150;
const uint8_t SHARP_MAX_DARK = 6;             // corner may cover up to 6 sensors (board = 7+)
const uint8_t SHARP_CENTRED_VOTES = 2;        // centred samples in a row to end the pivot
// 2026-12-13: the track has ONE L, ~200 cm from the 4x4 exit, and it is a RIGHT turn (A0 side,
// clockwise). False L triggers at ~45 cm (tape joints) used up the one pivot or turned the wrong
// way. So: no L pivot before this line distance, and only on the A0 side.
const float SHARP_MIN_LINE_CM = 150.0f;
const int8_t SHARP_ONLY_SIDE = 1;             // 1 = A0 side (right turn), -1 = A7 side, 0 = either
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
// 2026-12-14 (user: keep moving until the side walls are found, no stop). Log 20261214_100048: false
// board on the ramp crest at 305 cm, no marker, walls 164/39 -> it stopped.
const float B_NO_WALL_CM = 30.0f;             // no L+R walls by then = false board -> back to the line
const float B_WALL_TO_CENTRE_CM = 15.2f;      // both walls first seen -> axle at the start cell centre after this
const uint8_t B_WALL_VOTES = 2;               // L+R both < B_START_WALL_CM on this many ping rounds
const uint8_t B_ENTRY_TRIES = 4;              // board detections per line stage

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
uint8_t gyroFails=0;                          // consecutive failed reads (fix 2)
const uint8_t GYRO_MAX_FAILS=5;               // this many in a row = gyro really lost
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
  Wire.begin();Wire.setClock(400000UL);
  Wire.setWireTimeout(3000,true);             // fix 2: a stuck I2C bus times out (3 ms) and resets, never hangs
  delay(100);
  if(!gyroWrite(0x6B,0x00)||!gyroWrite(0x1B,0x00))return false;
  delay(100);
  int32_t sum=0;
  for(int i=0;i<400;i++){int16_t z;if(!gyroRead(z))return false;sum+=z;delay(3);}
  gyroBias=sum/400.0f;yawDeg=0;gyroRate=0;lastGyroUs=micros();gyroGood=true;gyroFails=0;
  return true;
}
void updateGyro(){
  if(!gyroGood)return;
  int16_t z;
  // fix 2: one bad read (motor noise) is skipped; the next good read integrates over the gap
  // (dt < 0.1 s). Only GYRO_MAX_FAILS in a row stop the run.
  if(!gyroRead(z)){
    Wire.clearWireTimeoutFlag();
    if(++gyroFails>=GYRO_MAX_FAILS)gyroGood=false;
    return;
  }
  gyroFails=0;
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
  EEPROM.put(EE_RUN,rd);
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
void diagEnd(uint8_t result){diag.result=result;EEPROM.put(EE_DIAG,diag);}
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
  E_BBAND,E_BMARK,E_BWALLS,E_BNOTFOUND,E_LIR,E_FOUND,E_RECOVER,E_BREJECT };
const uint8_t EVQ=40;
// Ring queue; evPump() writes ONE byte per call when the EEPROM is idle (no waiting), so the
// line follower and the moves are never stopped by logging. evFlush() drains it (blocking).
Ev evq[EVQ]; uint8_t evHead=0,evTail=0,pumpB=0,evDropped=0; uint16_t evCount=0; bool evArmed=false;
extern volatile uint32_t rightTicks;
extern unsigned long runStartMs;
int16_t evCellRC(int r,int c){return (int16_t)((((int8_t)(r-START_ROW))<<8)|(uint8_t)(int8_t)(c-START_COL));}
int16_t evCell(){return evCellRC(row,col);}
void evLog(uint8_t code,uint8_t a,int16_t b,int16_t c){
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
      case E_LINESTOP: Serial.print(F("LINE STOP: "));Serial.print(e.a==1?F("gyro"):e.a==2?F("front close"):e.a==3?F("line lost (search time)"):
        e.a==4?F("line lost (both sides searched)"):e.a==5?F("too many recoveries"):e.a==6?F("line too long (distance)"):F("line stage too long (time)"));
        Serial.print(F(" recoveries="));Serial.print(e.b);break;
      case E_RECOVER: Serial.print(F("LINE RECOVERY "));Serial.print(e.a==1?F("(line lost)"):e.a==2?F("(off the bridge)"):F("(spun round)"));
        Serial.print(F(" at line cm="));Serial.print(e.b);Serial.print(F(" heading off last good by deg="));Serial.print(e.c/10.0f,1);break;
      case E_BOARD: Serial.print(F("9x9 BOARD DETECTED after line cm="));Serial.print(e.b);break;
      case E_BSTART: Serial.print(F("9x9 START axle offset cm="));Serial.print(e.b/10.0f,1);break;
      case E_FINISH: Serial.print(F("9x9 FINISH FOUND at "));evPrintCell(e.c);break;
      case E_FINREACH: Serial.print(F("9x9 FINISH REACHED"));break;
      case E_STOP: Serial.print(F("STOPPED: "));Serial.write((char)(e.b>>8));Serial.write((char)(e.b&0xFF));
        Serial.write((char)(e.c>>8));Serial.write((char)(e.c&0xFF));Serial.print(F("... (state "));Serial.print(e.a);Serial.print(')');break;
      case E_LOST: Serial.print(e.a==8?F("LINE LOST: curve arc at line cm="):F("LINE LOST: search at line cm="));Serial.print(e.b);Serial.print(F(" dark="));Serial.print(e.a);
        Serial.print(F(" yaw="));Serial.print(e.c/10.0f,1);break;
      case E_SHARP: Serial.print(F("SHARP CORNER A"));Serial.print(e.a);Serial.print(F(" side at line cm="));Serial.print(e.b);
        Serial.print(F(" yaw="));Serial.print(e.c/10.0f,1);break;
      case E_BBAND: Serial.print(F("9x9 START: white band at entry cm="));Serial.print(e.b/10.0f,1);
        Serial.print(F(" band min A3/A4="));Serial.print((((uint16_t)e.c)>>8)<<2);Serial.print('/');Serial.print((((uint16_t)e.c)&0xFF)<<2);break;
      case E_BMARK: Serial.print(F("9x9 START MARKER accepted: "));
        Serial.print(e.a==1?F("black box"):e.a==2?F("two bands"):e.a==3?F("far band only"):e.a==4?F("side walls (IR unclear)"):e.a==6?F("near band only"):F("wall ahead"));
        Serial.print(F(" len cm="));Serial.print(e.b/10.0f,1);break;
      case E_BWALLS: Serial.print(F("9x9 START side walls L/R="));Serial.print(e.b/10.0f,1);Serial.print('/');Serial.print(e.c/10.0f,1);
        Serial.print(e.a==2?F(" seen while driving"):e.a==4?F(" -> start by walls"):e.a?F(" confirmed"):F(" NOT both"));break;
      case E_LIR: Serial.print(F("  IR A0..A7 ~"));
        for(uint8_t i=0;i<8;i++){const uint16_t v=i<4?(uint16_t)e.b:(uint16_t)e.c;Serial.print(' ');Serial.print(((v>>(4*(i&3)))&0xF)*64);}
        break;
      case E_FOUND: Serial.print(F("LINE FOUND again ("));Serial.print(e.a==1?F("while reversing"):e.a==2?F("L corner pivot"):e.a==3?F("curve arc"):F("pivot search"));
        Serial.print(F(") at line cm="));Serial.print(e.b);break;
      case E_BNOTFOUND: Serial.print(F("9x9 START marker not found, entry cm="));Serial.print(e.b/10.0f,1);break;
      case E_BREJECT: Serial.print(F("9x9 BOARD REJECTED (no side walls), back to the line, entry cm="));Serial.print(e.b/10.0f,1);
        Serial.print(F(" try="));Serial.print(e.a);break;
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
      if(millis()-settle>=TURN_SETTLE_MS)return true;
    }else{
      settle=0;
      int p=fabs(e)>TURN_SLOW_DEG?TURN_PWM:TURN_SLOW_PWM;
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
bool fixLateral(float lat,float front){
  if(fabs(lat)<LAT_FIX_CM)return false;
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
  evLog(E_TURN,(uint8_t)((oldHeading<<4)|newHeading),ok && heading==newHeading,0);
  evFlush();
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
  const bool tracing=bandWatch;
  if(tracing)traceReset(along0+IR_TO_AXLE_CM);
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
      if(slot%2==0){
        float d=ping(FRONT_TRIG,FRONT_ECHO,6000UL);
        fNow=d;tF=now;
        if(d>0 && d<=FRONT_CENTRE_CM+FRONT_STOP_EXTRA_CM)++closeCount; else closeCount=0;
        if(closeCount>=2 || (d>0 && d<FRONT_SAFETY_CM))break;
      }else if(slot==1){
        lNow=ping(LEFT_TRIG,LEFT_ECHO,SIDE_PING_US);tL=now;freshSide=true;
        contactL=(lNow>0 && lNow<SIDE_CONTACT_CM)?contactL+1:0;
      }else{
        rNow=ping(RIGHT_TRIG,RIGHT_ECHO,SIDE_PING_US);tR=now;freshSide=true;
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
  if(bandWatch)boxFinish(along0+prog+IR_TO_AXLE_CM);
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
  evLog(E_MOVE,reason,(int16_t)(prog*10),moved);
  if(tracing){evLog(E_IR3,0,mvMin3,mvMax3);evLog(E_IR4,0,mvMin4,mvMax4);}
  evLog(E_VCC,0,(int16_t)readVccMv(),tracing?mvDip:-1);
  evFlush();
  alongCm=total-moved*CELL_CM;
  float f=pingMedian(FRONT_TRIG,FRONT_ECHO);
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
  const State was=state;                       // fix 4: log the state the run stopped IN
  haltMotors();state=ST_STOPPED;bandWatch=false;
  rd.stopped=1;rd.secB=secB;rd.tSec=(uint16_t)secs();EEPROM.put(EE_RUN,rd);
  Serial.print(F("STOPPED: "));Serial.println(why);
  {const char *w=(const char*)why;char ch[4];for(uint8_t i=0;i<4;i++){ch[i]=pgm_read_byte(w+i);if(!ch[i]){for(;i<4;i++)ch[i]=' ';}}
   evLog(E_STOP,was,(int16_t)((ch[0]<<8)|(uint8_t)ch[1]),(int16_t)((ch[2]<<8)|(uint8_t)ch[3]));evFlush();}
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
    evLog(E_FINISH,0,0,evCell());
    printIR();
  }
  Serial.print(secB?F("B CELL "):F("A CELL "));Serial.print(row-START_ROW);Serial.print(',');Serial.print(col-START_COL);
  Serial.print(F(" facing "));Serial.print(DIR_CH[heading]);
  Serial.print(F(" F/L/R="));Serial.print(f,1);Serial.print('/');Serial.print(l,1);Serial.print('/');Serial.print(r,1);
  Serial.print(F(" visited="));Serial.print(visitedCount);Serial.print(F(" t="));Serial.println(secs(),1);
  if(secB)rd.cellsB=visitedCount; else rd.cellsA=visitedCount;
  rd.secB=secB;rd.tSec=(uint16_t)secs();EEPROM.put(EE_RUN,rd);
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
  const int want=(l+r)/2;
  const int lim=(abs(want)<abs(avg))?LINE_DECEL_PWM:LINE_SLEW_PWM;   // slowing down: gentler step
  avg+=constrain(want-avg,-lim,lim);
  dif+=constrain((l-r)/2-dif,-LINE_DIFF_SLEW,LINE_DIFF_SLEW);
  lineL=avg+dif;lineR=avg-dif;
  drive(lineL,lineR);
}
// 9x9 entry result (user 2026-12-14: keep moving until the side walls are found, no stop):
// no side walls near the "board" = false board (ramp crest) -> back to line following.
enum EntryResult : uint8_t {ENTRY_FAIL=0, ENTRY_OK=1, ENTRY_BACK=2};
EntryResult enterB(uint32_t edgeL,uint32_t edgeR);
void startB(float along);
// Line state kept across a "back to the line" (reset once per line stage in lineStage()).
float gLineCm=0,gAxisAvg=0,bNorth=0;
int gLineAxis=1000;
bool gSharpUsed=false;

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
// the one sharp L corner (gyro limited).
// Steering signs as on the tested robot: line toward A0 -> turn clockwise (A0 is on the right).
// Returns true when the black 9x9 board is under the array (edgeL/R = encoder counts at its edge).
// 2026-12-13 (user approved S1-S4, F1-F5):
//   S1 line position filtered (step-limited average), S2 steering slew 10/loop and capped at
//   LINE_STEER_MAX, S3 inner wheel never below LINE_INNER_MIN and speed drops with line error AND
//   turn rate, S4 short losses (< LINE_COAST_CM) are driven through slowly with the last steering.
//   F1 recovery = reverse back to the last good line sample (line centred), holding its heading,
//   then F2 pivot at most SEARCH_MAX_DEG either side of that heading (last-seen side first).
//   F3 heading > LINE_SPIN_DEG from the slow travel direction = spun round: turn back, then F1.
//   F4 7+ black sensors for LINE_OFF_CM before B_MIN_LINE_CM = off the bridge: F1.
//   F5 more than LINE_MAX_RECOVER recoveries / LINE_MAX_CM of line / LINE_MAX_MS: stop.
void lineWheels(float base,float corr){             // S3: both wheels forward, inner >= LINE_INNER_MIN
  lineDrive(constrain((int)roundf(base+corr),LINE_INNER_MIN,LINE_MAX_PWM),
            constrain((int)roundf(base-corr),LINE_INNER_MIN,LINE_MAX_PWM));
}
bool followLineToB(uint32_t &edgeL,uint32_t &edgeR){
  enum Mode : uint8_t {NORMAL, SHARP, BACK, PIVOT, ARC};
  Mode mode=NORMAL;
  bool &sharpUsed=gSharpUsed;                // 1: the one L pivot of the bridge already done (whole stage)
  unsigned long approachUntil=0;             // 7: slow for the L until this time
  float arcYaw0=0,arcCm0=0;int arcDir=0;     // 5: curve arc on a loss
  int sharpDir=0,lastDir=0;                  // dir +1 = line on the A0 side (turn clockwise)
  float posF=0,lastPos=0,dFilt=0,base=LINE_CURVE_PWM,corr=0,turnYaw0=0;
  float &axisAvg=gAxisAvg;int &lineAxis=gLineAxis;   // kept across a false-board return
  uint8_t blackSamples=0,frontClose=0,sharpVotes=0,centredVotes=0,foundVotes=0,recoveries=0;
  float goodCm=0,goodYaw=yawDeg;             // F1: last good line sample
  float refYaw=yawDeg,refCm=0;               // F3: slow travel direction
  float lostCm=-1,offCm=-1,backGoal=0;
  int searchDir=0;bool searchBack=false;
  uint32_t revL0=0,revR0=0;
  unsigned long modeStart=0,lastPing=0,lostMs=0,tLoop=micros();
  const unsigned long tStart=millis();
  // fix 1: distance ALONG the line. The encoders count every edge whatever the direction, so raw
  // ticks also grew while reversing and pivoting (one recovery could add 10-40 cm and push the count
  // past B_MIN_LINE_CM early). Now: NORMAL adds, BACK subtracts, SHARP / PIVOT / rotations add nothing.
  float &lineCm=gLineCm;                       // continues after a false-board return
  uint32_t pl,pr;takeTicks(pl,pr);
  auto accum=[&](){
    uint32_t l,r;takeTicks(l,r);
    const float d=((l-pl)/LEFT_TICKS_PER_CM+(r-pr)/RIGHT_TICKS_PER_CM)*0.5f;
    pl=l;pr=r;
    if(mode==NORMAL||mode==ARC)lineCm+=d;      // ARC drives forward along the curve
    else if(mode==BACK)lineCm=max(0.0f,lineCm-d);
  };
  auto skipTicks=[&](){takeTicks(pl,pr);};     // movement that is not along the line (rotateTo)
  // Smooth ramp-down to a stop (no reverse pulse: it pitched the IR array onto the floor).
  lineL=ENTRY_PWM;lineR=ENTRY_PWM;               // the acquire drive hands over still moving at ENTRY_PWM
  // brake() is always called BEFORE the mode changes, so the coasting is booked to the old mode.
  auto brake=[&](){
    const unsigned long tb=millis();
    while((lineL||lineR) && millis()-tb<SHARP_BRAKE_MS){lineDrive(0,0);updateGyro();evPump();delay(6);}
    lineDrive(0,0);
    accum();
  };
  auto stopLine=[&](uint8_t code,const __FlashStringHelper *why)->bool{
    haltMotors();lineL=0;lineR=0;
    Serial.print(F("LINE STOP: "));Serial.println(why);
    evLog(E_LINESTOP,code,(int16_t)recoveries,0);printIR();
    return false;
  };
  // F1: brake, then reverse to the last good line sample (+ a little), holding its heading.
  auto startRecovery=[&](uint8_t why,float lineCm)->bool{
    brake();
    ++recoveries;++diag.lost;
    evLog(E_RECOVER,why,(int16_t)lineCm,(int16_t)((yawDeg-goodYaw)*10));evIrSnap();
    Serial.print(F("LINE RECOVERY "));Serial.print(why==1?F("(line lost)"):why==2?F("(off the bridge)"):F("(spun round)"));
    Serial.print(F(" at cm="));Serial.print(lineCm,1);Serial.print(F(" back cm="));Serial.println(lineCm-goodCm,1);
    if(recoveries>LINE_MAX_RECOVER)return false;
    backGoal=constrain(lineCm-goodCm+LINE_BACK_EXTRA_CM,LINE_BACK_MIN_CM,LINE_BACK_MAX_CM);
    takeTicks(revL0,revR0);mode=BACK;modeStart=millis();foundVotes=0;searchDir=0;searchBack=false;
    lostCm=-1;offCm=-1;sharpVotes=0;sharpDir=0;
    return true;
  };
  // Line accepted again: back to PD steering from a clean state.
  auto resume=[&](int err,float lineCm,uint8_t how,bool newHeading){
    mode=NORMAL;posF=err;lastPos=posF;dFilt=0;corr=0;lostCm=-1;offCm=-1;sharpVotes=0;sharpDir=0;foundVotes=0;
    refCm=lineCm;goodCm=lineCm;
    if(newHeading){refYaw=yawDeg;goodYaw=yawDeg;}
    evLog(E_FOUND,how,(int16_t)lineCm,0);
    Serial.println(F("LINE FOUND again"));
  };
  Serial.println(F("LINE FOLLOW: start"));
  while(!serialAbort()){
    while(micros()-tLoop<LINE_PERIOD_US){}
    tLoop=micros();
    evPump();
    updateGyro();if(!gyroGood)return stopLine(1,F("gyro"));
    const unsigned long now=millis();
    if(now-lastPing>=30UL){
      lastPing=now;
      const float f=ping(FRONT_TRIG,FRONT_ECHO,3000UL);
      frontClose=(f>0 && f<LINE_FRONT_STOP_CM)?frontClose+1:0;
      if(frontClose>=LINE_FRONT_CLOSE)return stopLine(2,F("front close"));
    }
    if(now-tStart>LINE_MAX_MS)return stopLine(7,F("line stage too long (time)"));            // F5
    const LineRead lr=readLine();
    const int err=lr.pos;
    uint32_t l,r;takeTicks(l,r);
    accum();                                     // fix 1 (lineCm = along the line only)
    diagSample(lineCm);
    if(lineCm>LINE_MAX_CM)return stopLine(6,F("line too long (distance)"));                  // F5
    // ---- 9x9 board: nearly the whole array black while driving straight along a grid axis
    const float axisErr=yawDeg-90.0f*roundf(yawDeg/90.0f);
    if(mode==NORMAL && lineCm>=B_MIN_LINE_CM && lr.dark>=B_BLACK_SENSORS &&
       fabs(axisErr)<=B_MAX_AXIS_DEG && fabs(gyroRate)<=B_MAX_RATE_DPS){
      if(blackSamples==0){edgeL=l;edgeR=r;}
      if(blackSamples<255)++blackSamples;
      const float blackCm=((l-edgeL)/LEFT_TICKS_PER_CM+(r-edgeR)/RIGHT_TICKS_PER_CM)*0.5f;
      if(blackSamples>=B_BLACK_SAMPLES && blackCm>=B_BLACK_CM){
        // No hard stop (user: smooth deceleration): the wheels keep turning, enterB() eases
        // from the line speed (lineL/lineR) down to ENTRY_PWM while it watches the marker.
        // North of the 9x9 = the averaged direction of the straight line just followed.
        const float north=(lineAxis!=1000)?lineAxis*90.0f+axisAvg:90.0f*roundf(yawDeg/90.0f);
        yawDeg-=north;bNorth=north;              // enterB() adds it back if this was a false board
        evLog(E_BOARD,0,(int16_t)lineCm,0);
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
    if(mode==NORMAL){
      // F1: last good line sample = line near the centre, not on a black area
      if(lr.found && abs(err)<LINE_GOOD_ERR && lr.dark<=SHARP_MAX_DARK){goodCm=lineCm;goodYaw=yawDeg;}
      // F3: travel direction follows the line slowly (over ~LINE_REF_CM of driving)
      if(lr.found)refYaw+=min(1.0f,max(0.0f,lineCm-refCm)/LINE_REF_CM)*(yawDeg-refYaw);
      refCm=lineCm;
      if(fabs(yawDeg-refYaw)>LINE_SPIN_DEG){
        brake();
        Serial.print(F("LINE: spun round, heading off by deg="));Serial.println(yawDeg-refYaw,1);
        rotateTo(refYaw);haltMotors();lineL=0;lineR=0;skipTicks();   // fix 1: the turn back is not line
        goodYaw=refYaw;goodCm=lineCm;
        if(!startRecovery(3,lineCm))return stopLine(5,F("too many recoveries"));
        continue;
      }
      // F4: (nearly) all black before the 9x9 can be there = off the bridge onto the floor
      if(lineCm<B_MIN_LINE_CM && lr.dark>=B_BLACK_SENSORS){
        if(offCm<0)offCm=lineCm;
        if(lineCm-offCm>=LINE_OFF_CM){
          if(!startRecovery(2,lineCm))return stopLine(5,F("too many recoveries"));
          continue;
        }
      }else offCm=-1;
      // S4: short loss -> keep going slowly with the last steering; longer -> F1 recovery
      if(!lr.found){
        if(lostCm<0){lostCm=lineCm;lostMs=now;}
        // 5: line was off to one side (a curve) -> arc toward it at once; else short straight coast first
        const bool curve=fabsf(posF)>=LINE_ARC_POS && lastDir!=0;
        if(!curve && lineCm-lostCm<LINE_COAST_CM && now-lostMs<LINE_COAST_MS){
          lineWheels(LINE_COAST_PWM,corr);
          continue;
        }
        if(lastDir!=0){
          mode=ARC;modeStart=now;arcYaw0=yawDeg;arcCm0=lineCm;arcDir=lastDir;foundVotes=0;
          evLog(E_LOST,8,(int16_t)lineCm,(int16_t)(yawDeg*10));
          Serial.println(arcDir>0?F("LINE ARC (A0 side)"):F("LINE ARC (A7 side)"));
          continue;
        }
        if(!startRecovery(1,lineCm))return stopLine(5,F("too many recoveries"));
        continue;
      }
      lostCm=-1;
      // The bridge has only ONE sharp L corner, the rest are curves: pivot only for a real L =
      // 4 dark sensors in a row from one edge with the other edge pair white,
      // 1: only once per line stage, 2: only on a calm approach (a curve turns the robot fast).
      const bool calm=fabsf(gyroRate)<LINE_L_CALM_DPS;
      if(!sharpUsed && calm && lr.dark<=SHARP_MAX_DARK && lineCm>=SHARP_MIN_LINE_CM){
        // 7: first sign of the L (3 dark from one edge, other edge pair white) -> slow down early
        const bool pA0=SHARP_ONLY_SIDE>=0&&lr.d[0]&&lr.d[1]&&lr.d[2]&&!lr.d[6]&&!lr.d[7];
        const bool pA7=SHARP_ONLY_SIDE<=0&&lr.d[5]&&lr.d[6]&&lr.d[7]&&!lr.d[0]&&!lr.d[1];
        if(pA0||pA7)approachUntil=now+LINE_L_APPROACH_MS;
        const bool lA0=pA0&&lr.d[3];
        const bool lA7=pA7&&lr.d[4];
        const int s=lA0?1:(lA7?-1:0);
        if(s!=0 && s==sharpDir){if(++sharpVotes>=2){
          brake();
          sharpUsed=true;
          evLog(E_SHARP,s>0?0:7,(int16_t)lineCm,(int16_t)(yawDeg*10));evIrSnap();
          mode=SHARP;modeStart=millis();turnYaw0=yawDeg;centredVotes=0;
          Serial.println(s>0?F("SHARP CORNER (A0 side)"):F("SHARP CORNER (A7 side)"));++diag.sharp;
          continue;}}
        else {sharpDir=s;sharpVotes=s?1:0;}
      }else{sharpDir=0;sharpVotes=0;}
    }
    if(mode==ARC){                             // 5: keep rolling slowly round the curve, no stop
      foundVotes=(lr.found && lr.dark<=SHARP_MAX_DARK)?foundVotes+1:0;
      if(foundVotes>=LINE_ARC_VOTES){
        resume(err,lineCm,3,false);
        base=(lineL+lineR)*0.5f;               // PD continues from the arc speed
      }else if(fabsf(yawDeg-arcYaw0)>LINE_ARC_MAX_DEG || lineCm-arcCm0>LINE_ARC_MAX_CM){
        Serial.println(F("LINE ARC: not found, recovery"));
        if(!startRecovery(1,lineCm))return stopLine(5,F("too many recoveries"));
        continue;
      }else{
        if(arcDir>0)lineDrive(LINE_ARC_OUTER,LINE_ARC_INNER); else lineDrive(LINE_ARC_INNER,LINE_ARC_OUTER);
        continue;
      }
    }
    if(mode==SHARP){
      const bool centred=lr.found && (lr.d[3]||lr.d[4]) && !lr.d[0] && !lr.d[7] && abs(err)<SHARP_EXIT;
      centredVotes=centred?centredVotes+1:0;   // one noisy centred sample must not end the pivot
      if(now-modeStart>=SHARP_MIN_MS && centredVotes>=SHARP_CENTRED_VOTES){
        resume(err,lineCm,2,true);             // new heading after the L is the travel direction
      }else if(now-modeStart>SHARP_MAX_MS || fabs(yawDeg-turnYaw0)>SHARP_MAX_DEG){
        // L pivot did not find the line: F2 search around the heading before the corner
        brake();++recoveries;
        if(recoveries>LINE_MAX_RECOVER)return stopLine(5,F("too many recoveries"));
        mode=PIVOT;modeStart=millis();searchDir=sharpDir;searchBack=false;foundVotes=0;
        Serial.println(F("SHARP: line not found, search"));
        continue;
      }else{
        if(sharpDir>0)lineDrive(SHARP_OUTER_PWM,-SHARP_INNER_REV); else lineDrive(-SHARP_INNER_REV,SHARP_OUTER_PWM);
        continue;
      }
    }
    if(mode==BACK){
      foundVotes=lr.found?foundVotes+1:0;
      if(foundVotes>=LINE_FOUND_VOTES)resume(err,lineCm,1,false);
      else{
        if(travelledCm(revL0,revR0)<backGoal && now-modeStart<LINE_BACK_MS){
          const int t=constrain((int)roundf(HEAD_KP*(goodYaw-yawDeg)),-15,15);
          lineDrive(-LINE_REVERSE_PWM+t,-LINE_REVERSE_PWM-t);   // l-r = 2t: same turn sense as forward
          continue;
        }
        brake();
        mode=PIVOT;modeStart=millis();searchDir=lastDir?lastDir:1;searchBack=false;foundVotes=0;
        Serial.println(F("LINE: back at the last good point, pivot search"));
        continue;
      }
    }
    if(mode==PIVOT){
      const bool centred=lr.found && abs(err)<SHARP_EXIT && !lr.d[0] && !lr.d[7];
      foundVotes=centred?foundVotes+1:0;
      if(foundVotes>=LINE_FOUND_VOTES)resume(err,lineCm,0,true);
      else{
        // F2: never more than SEARCH_MAX_DEG either side of the last good heading
        const float off=(yawDeg-goodYaw)*searchDir;           // +dir = clockwise = +yaw
        if(off>SEARCH_MAX_DEG){
          if(searchBack)return stopLine(4,F("line lost (both sides searched)"));
          searchBack=true;searchDir=-searchDir;
          Serial.println(F("LINE SEARCH: other side"));
        }
        if(now-modeStart>LINE_PIVOT_MS)return stopLine(3,F("line lost (search time)"));
        if(searchDir>0)lineDrive(SEARCH_OUTER_PWM,-SEARCH_INNER_REV);
        else lineDrive(-SEARCH_INNER_REV,SEARCH_OUTER_PWM);
        continue;
      }
    }
    // ---- NORMAL: PD steering on the filtered line position
    posF+=LINE_POS_ALPHA*constrain(float(err)-posF,-LINE_POS_STEP,LINE_POS_STEP);   // S1
    const float de=posF-lastPos;lastPos=posF;
    dFilt=0.6f*dFilt+0.4f*de;
    corr=-(LINE_KP*posF+LINE_KD*dFilt)-LINE_GYRO_KD*gyroRate;
    corr=constrain(corr,-LINE_STEER_MAX,LINE_STEER_MAX);                              // S2
    // S3: slow down for line error or a fast turn, gradually
    const float e=max(min(1.0f,fabsf(posF)/1500.0f),min(1.0f,fabsf(gyroRate)/LINE_RATE_SLOW_DPS));
    float want=LINE_BASE_PWM-(LINE_BASE_PWM-LINE_CURVE_PWM)*e;
    // 3: line moving onto the edge sensors -> slow further before it is lost
    const float edge=constrain((fabsf(posF)-LINE_EDGE_POS)/(LINE_EDGE_FULL-LINE_EDGE_POS),0.0f,1.0f);
    want=min(want,LINE_CURVE_PWM-(LINE_CURVE_PWM-LINE_EDGE_PWM)*edge);
    // 7: L corner ahead -> approach slowly, so the brake before the pivot is short
    const bool approach=now<approachUntil;
    if(approach)want=min(want,(float)LINE_L_APPROACH_PWM);
    const float down=(edge>0.0f||approach)?LINE_EDGE_STEP:0.5f;
    base=(want>base)?min(want,base+0.5f):max(want,base-down);
    lineWheels(base,corr);
  }
  haltMotors();return false;
}
// On the 9x9 board, heading 0 = along the line. The start tile has the same marker
// as the 4x4 exit: white 3.5 / black 11.5 / white 3.5 cm. Track the centre sensors
// (Section B thresholds) and stop with the axle at the marker centre.
// Both side walls of the 9x9 start cell present? Logs the readings.
bool bStartWalls(){
  const float l=pingMedian(LEFT_TRIG,LEFT_ECHO),r=pingMedian(RIGHT_TRIG,RIGHT_ECHO);
  const bool ok=l>0 && l<B_START_WALL_CM && r>0 && r<B_START_WALL_CM;
  Serial.print(F("9x9 START: side walls L/R="));Serial.print(l,1);Serial.print('/');Serial.print(r,1);
  Serial.println(ok?F(" -> start cell confirmed"):F(" -> WARNING: not both walls"));
  evLog(E_BWALLS,ok,(int16_t)(l*10),(int16_t)(r*10));
  return ok;
}
EntryResult enterB(uint32_t edgeL,uint32_t edgeR){
  gridYaw=0;heading=0;
  const unsigned long t0=millis();
  uint8_t st=0,deb=0,frontClose=0,bands=0;   // st: 0 black, 1 white band
  float wStart=0,lastBandStart=-100,lastBandEnd=-100;
  unsigned long lastPing=0;
  // Side walls while driving (user: keep moving until both side walls are found).
  uint8_t pingSlot=0,wallVotes=0;
  float lastL=-1,lastR=-1,wallFirstCm=-1,wallCm=-1;   // wallCm = where both walls began (confirmed)
  float boxStart=-100;
  float bb3=-1,bb4=-1;                          // floor level (peak hold), as in the 4x4 marker
  int16_t bmin3=1023,bmin4=1023;                // lowest A3/A4 inside the current band (log)
  // Start from the line speed (no stop at the board edge) and ease to ENTRY_PWM.
  float entryPwm=constrain((lineL+lineR)*0.5f,0.0f,(float)LINE_MAX_PWM);
  lineL=0;lineR=0;
  Serial.println(F("9x9 ENTRY: looking for the start marker"));
  while(!serialAbort()){
    updateGyro();if(!gyroGood){haltMotors();return ENTRY_FAIL;}
    const float cm=travelledCm(edgeL,edgeR);   // IR travel since the board edge
    const bool timeUp=millis()-t0>B_ENTRY_TIMEOUT_MS;
    // No side walls: not the 9x9 start (false board, e.g. the ramp crest) -> keep moving, back to the line.
    if(wallCm<0 && (cm>B_NO_WALL_CM || timeUp)){
      Serial.print(F("9x9 ENTRY: no side walls by cm="));Serial.print(cm,1);
      Serial.print(F(" (L/R="));Serial.print(lastL,1);Serial.print('/');Serial.print(lastR,1);
      Serial.println(F(") -> false board, back to the line"));
      yawDeg+=bNorth;bNorth=0;                   // undo the north reset of the false board
      lineL=lineR=(int)roundf(entryPwm);         // the line follower continues from this speed
      evLog(E_BREJECT,0,(int16_t)(cm*10),0);
      return ENTRY_BACK;
    }
    // Both walls seen but no marker: start from the walls once the axle is at the cell centre.
    if(wallCm>=0 && (timeUp || cm>=max(B_MARKER_MAX_CM,wallCm+B_WALL_TO_CENTRE_CM))){
      haltMotors();Serial.print(F("9x9 ENTRY: start marker not found, cm="));Serial.println(cm,1);printIR();
      evLog(E_BNOTFOUND,0,(int16_t)(cm*10),0);
      float along=travelledCm(edgeL,edgeR)-(wallCm+B_WALL_TO_CENTRE_CM);
      Serial.print(F("9x9 START: by side walls, walls began at cm="));Serial.print(wallCm,1);
      Serial.print(F(" axle past the centre cm="));Serial.println(along,1);
      evLog(E_BWALLS,4,(int16_t)(lastL*10),(int16_t)(lastR*10));
      evLog(E_BMARK,4,(int16_t)(along*10),0);
      if(along>2.0f)along-=driveShort(-along,0.0f);
      startB(along);return ENTRY_OK;
    }
    if(millis()-lastPing>=20UL){                 // F, L, R in turn (one sensor per 20 ms)
      lastPing=millis();
      if(pingSlot==0){
        const float f=ping(FRONT_TRIG,FRONT_ECHO,3000UL);
        frontClose=(f>0 && f<FRONT_CENTRE_CM)?frontClose+1:0;
        if(frontClose>=3){
          haltMotors();Serial.print(F("9x9 ENTRY: wall ahead cm="));Serial.println(f,1);
          evLog(E_BMARK,5,(int16_t)(f*10),0);
          startB(FRONT_CENTRE_CM-f);return ENTRY_OK;
        }
      }else{
        if(pingSlot==1)lastL=ping(LEFT_TRIG,LEFT_ECHO,3000UL); else lastR=ping(RIGHT_TRIG,RIGHT_ECHO,3000UL);
        if(pingSlot==2 && wallCm<0){             // one L+R round done
          const bool both=lastL>0 && lastL<B_START_WALL_CM && lastR>0 && lastR<B_START_WALL_CM;
          if(both){
            if(wallVotes==0)wallFirstCm=cm;      // first round with both walls = where they begin
            if(++wallVotes>=B_WALL_VOTES){
              wallCm=wallFirstCm;
              Serial.print(F("9x9 ENTRY: side walls L/R="));Serial.print(lastL,1);Serial.print('/');Serial.print(lastR,1);
              Serial.print(F(" from cm="));Serial.println(wallCm,1);
              evLog(E_BWALLS,2,(int16_t)(lastL*10),(int16_t)(lastR*10));
            }
          }else wallVotes=0;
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
    if(st==1){if(a3<bmin3)bmin3=a3;if(a4<bmin4)bmin4=a4;}
    if(st==0){
      if(w){if(++deb>=2){st=1;deb=0;wStart=cm;bmin3=a3;bmin4=a4;}}else deb=0;
      // One band seen and then long black: it was the far band (box before it was missed).
      // fix 3: one band only is ambiguous. A band starting before the nominal marker centre
      // (23.5 cm past the edge) is the NEAR band (far band missed): the box starts where it ends.
      // Otherwise it is the far band (box missed): the box ends where it starts.
      if(bands>=1 && cm-lastBandEnd>MARKER_MAX_BLACK_CM){
        const bool nearBand=lastBandStart<B_MARKER_NOMINAL_CM;
        haltMotors();const float centre=nearBand?lastBandEnd+MARKER_BOX_CM*0.5f:lastBandStart-MARKER_BOX_CM*0.5f;
        Serial.println(nearBand?F("9x9 START MARKER: near band only"):F("9x9 START MARKER: far band only"));
        evLog(E_BMARK,nearBand?6:3,0,0);
        bStartWalls();
        startB(travelledCm(edgeL,edgeR)-centre-IR_TO_AXLE_CM);return ENTRY_OK;
      }
    }else{
      // Far band: white held for MARKER_MIN_WHITE_CM after a box of the right length.
      if(w && cm-wStart>=MARKER_MIN_WHITE_CM && boxStart>-50){
        const float boxLen=wStart-boxStart;
        if(boxLen>=MARKER_MIN_BLACK_CM && boxLen<=MARKER_MAX_BLACK_CM){
          haltMotors();waitMs(120);
          const float centre=(boxStart+wStart)*0.5f;
          Serial.print(F("9x9 START MARKER: black box cm="));Serial.println(boxLen,1);
          evLog(E_BMARK,1,(int16_t)(boxLen*10),0);
          bStartWalls();
          startB(travelledCm(edgeL,edgeR)-centre-IR_TO_AXLE_CM);return ENTRY_OK;
        }
      }
      if(b){if(++deb>=2){                       // band ended
        // Second band ended too soon for the far-white test, but the box between the bands has
        // the right length: accept the marker and centre on the box.
        const float boxLen=wStart-boxStart;
        if(boxStart>-50 && boxLen>=MARKER_MIN_BLACK_CM && boxLen<=MARKER_MAX_BLACK_CM){
          haltMotors();waitMs(120);
          const float centre=(boxStart+wStart)*0.5f;
          Serial.print(F("9x9 START MARKER: two bands, box cm="));Serial.println(boxLen,1);
          evLog(E_BMARK,2,(int16_t)(boxLen*10),0);
          bStartWalls();
          startB(travelledCm(edgeL,edgeR)-centre-IR_TO_AXLE_CM);return ENTRY_OK;
        }
        st=0;deb=0;++bands;lastBandStart=wStart;lastBandEnd=cm;boxStart=cm;
        Serial.print(F("9x9 START MARKER: white band at cm="));Serial.println(wStart,1);
        evLog(E_BBAND,0,(int16_t)(wStart*10),(int16_t)(uint16_t)(((uint16_t)(bmin3>>2)<<8)|(uint16_t)(bmin4>>2)));
      }}else deb=0;
    }
    const int t=constrain((int)roundf(HEAD_KP*(0.0f-yawDeg)-HEAD_KD*gyroRate),-8,8);
    evPump();
    entryPwm+=constrain((float)ENTRY_PWM-entryPwm,-(float)LINE_DECEL_PWM,(float)LINE_SLEW_PWM);
    const int ep=(int)roundf(entryPwm);
    drive(ep+t,ep-t);
    delay(4);
  }
  haltMotors();return ENTRY_FAIL;
}
void lineStage(){
  Serial.print(F("LINE STAGE, t s="));Serial.println(secs(),1);evLog(E_LINE,0,0,0);evFlush();
  uint32_t edgeL=0,edgeR=0;
  if(!exitDrive()){stopRun(F("bridge line not found after the 4x4 exit"));return;}
  gLineCm=0;gAxisAvg=0;gLineAxis=1000;bNorth=0;gSharpUsed=false;   // once per line stage (kept across false boards)
  diagBegin();
  // A "board" with no side walls (ramp crest) sends the robot back to the line without stopping.
  for(uint8_t tries=1;;++tries){
    const bool lineOk=followLineToB(edgeL,edgeR);
    if(!lineOk){diagEnd(2);evFlush();stopRun(F("line following stopped"));return;}
    const EntryResult res=enterB(edgeL,edgeR);
    if(res==ENTRY_OK){diagEnd(1);evFlush();return;}
    if(res==ENTRY_FAIL){diagEnd(1);evFlush();stopRun(F("9x9 entry failed"));return;}
    if(tries>=B_ENTRY_TRIES){haltMotors();diagEnd(1);evFlush();stopRun(F("9x9 start not found (no side walls)"));return;}
    Serial.print(F("LINE: back to line following, try "));Serial.println(tries+1);
  }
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
  evLog(E_BSTART,0,(int16_t)(alongCm*10),0);evFlush();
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
  vccBootMv=readVccMv();
  diagPrint();
  runDiagPrint();
  evPrint();
  if(checkDoubleReset()){state=ST_STOPPED;return;}
  runDiagBegin();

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
 