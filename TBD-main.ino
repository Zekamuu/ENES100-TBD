#include "Arduino.h"
#include "Enes100.h"
#include "Tank.h"
#include <Servo.h>
#define PIN_COLOR_SENSOR_LED 3
#define PIN_COLOR_SENSOR_OUT 2
#define PIN_COLOR_SENSOR_S2  A3
#define PIN_COLOR_SENSOR_S3  A2

#define PIN_MOTOR_1_FORWARD 4
#define PIN_MOTOR_1_REVERSE 10
#define PIN_MOTOR_2_FORWARD 9
#define PIN_MOTOR_2_REVERSE 7
#define PIN_MOTOR_3_FORWARD 8
#define PIN_MOTOR_3_REVERSE 6
#define PIN_MOTOR_4_FORWARD 5
#define PIN_MOTOR_4_REVERSE 1

#define PIN_ULTRASONIC_ECHO 13
#define PIN_ULTRASONIC_TRIG 12

#define PIN_VOLTMETER A5

const int PIN_SERVO1 = A0;
const int PIN_SERVO2 = A1;

Servo SERVO1;
Servo SERVO2;


bool complete = false;
int colorData = 0;
long us_duration;
int distance;
double loop_distance;


// ======================= COLOR SENSOR SETTINGS =======================

// Color IDs returned by readColorSensor()
enum LedColor {
  COLOR_WHITE = 0,
  COLOR_RED,
  COLOR_YELLOW,
  COLOR_GREEN,
  COLOR_BLUE,
  COLOR_UNKNOWN          // no light / nothing close enough to a reference
};

const char* COLOR_NAMES[] = { "WHITE", "RED", "YELLOW", "GREEN", "BLUE", "UNKNOWN" };

const int NUM_COLORS  = 5;     // WHITE, RED, YELLOW, GREEN, BLUE
const int NUM_SAMPLES = 5;     // samples per readColorSensor() call

// Set to true to print the raw pulse widths + ratios of every sample.
// Use this output to adjust RED_PULSE_MIN / RED_PULSE_MAX below.
const bool COLOR_DEBUG = true;

// The sensor's own white illumination LEDs would wash out the LED we are
// trying to identify, so they are switched off. Flip to HIGH if your board
// turns its LEDs off with HIGH.
#define COLOR_SENSOR_LED_OFF LOW

// pulseIn() timeout per channel (µs). Keeps the robot from stalling for 1 s
// per read when there is no light.
const unsigned long COLOR_PULSE_TIMEOUT_US = 100000UL;

// Accepted RED-filter pulse ranges (µs) for each LED, inclusive.
// Measured ranges, and how each accepted range was set:
//   YELLOW  23-26   -> 21-28   (split with RED at the 29 µs midpoint)
//   RED     32-38   -> 29-42
//   GREEN  306-320  -> 275-352 (about 10% margin each side)
//   WHITE  450-475  -> 405-482 (split with BLUE at the 482.5 µs midpoint)
//   BLUE   490-520  -> 483-572
// WHITE and BLUE are only ~15 µs apart, so those two are the most likely to
// be confused. A reading outside every range does not vote.
const unsigned long RED_PULSE_MIN[NUM_COLORS] = {
  405,   // WHITE
   29,   // RED
   21,   // YELLOW
  275,   // GREEN
  483,   // BLUE
};
const unsigned long RED_PULSE_MAX[NUM_COLORS] = {
  482,   // WHITE
   42,   // RED
   28,   // YELLOW
  352,   // GREEN
  572,   // BLUE
};

// Function prototypes for the color sensor
unsigned long readColorChannel(uint8_t s2, uint8_t s3);
int takeColorSample(float &matchDistance);
int readColorSensor();


// ========================= VOLTMETER SETTINGS ========================

const int VOLT_MIN          = 1;    // lowest possible answer (V)
const int VOLT_MAX          = 5;    // highest possible answer (V)
const int NUM_VOLT_VALUES   = VOLT_MAX - VOLT_MIN + 1;
const int NUM_VOLT_SAMPLES  = 5;    // votes per readVoltmeter() call
const int READS_PER_SAMPLE  = 4;    // analogRead()s averaged into each vote

// Arduino ADC reference voltage. Uno/Nano running on 5 V -> 5.0.
const float ADC_REF_VOLTS = 5.0;

// If you measure through a voltage divider, set this to the divider ratio
// (e.g. 10k/10k divider -> 2.0). Direct connection -> 1.0.
const float VOLT_SCALE = 1.0;

// A sample only votes if it is this close to a whole number. 3.48 V is
// almost halfway between 3 and 4, so it would be ignored rather than guessed.
// 0.5 = every sample votes.
const float MAX_ROUNDING_ERROR = 0.35;

// Function prototypes for the voltmeter
float readVoltageSample();
int takeVoltageVote(float &roundingError);
int readVoltmeter();

// Function prototypes for driving.
// The default value (reverse = false) must be given here, in the prototype,
// and NOT repeated on the function definition below.
void moveTo(float targetPos, bool facingGoal, bool reverse = false);

// moveTo() settings
const unsigned long MOVE_TIMEOUT_MS = 10000;  // safety limit per move
const int MOVE_CORRECTION_POWER = 45;         // slow power: last stretch + overshoot fix
const float MOVE_SLOWDOWN_M = 0.10;           // slow down this close to the target
void forward(int power);
void backward(int power);
void drive(int power, bool reverse);
void reset();
void strafeBy(float deltaY);
void strafeLeft(int power);
void strafeRight(int power);
double readDistanceSensor();


// ===================== OBSTACLE AVOIDANCE SETTINGS ====================

// Stop and strafe around anything closer than this (meters).
const double OBSTACLE_DIST_M = 0.3;

// How far to strafe sideways to get around an obstacle (meters of Y).
const float STRAFE_DISTANCE_M = 0.5;

// Motor power while strafing. Mecanum wheels usually need more power to
// strafe than to drive straight; raise this if the robot stalls sideways.
const int STRAFE_POWER = 80;

// While facing +X (orient(0)), does strafeLeft() move the robot toward +Y?
// It should if the wheels are wired as the function names suggest. If the
// robot strafes the wrong way, change this to false.
const bool STRAFE_LEFT_IS_PLUS_Y = true;

// Ultrasonic echo timeout (µs). ~30 ms covers about 5 m; anything longer
// counts as "nothing in front" instead of stalling for the default 1 s.
const unsigned long ULTRASONIC_TIMEOUT_US = 30000UL;


// ========================== LOG CROSSING SETTINGS =====================

// Y position of the log (meters). The robot strafes here before crossing.
const float LOG_Y = 0.5;

// Drive over the log until X reaches this (meters).
const float LOG_END_X = 3.6;

// Motor power for climbing the log: 90% of full PWM (255).
const int LOG_POWER = (int)(0.9 * 255);   // = 229

// Safety limit: stop climbing after this long even if X never reaches
// LOG_END_X (e.g. robot is stuck or the vision marker can't be seen).
const unsigned long LOG_TIMEOUT_MS = 8000;

void strafeToY(float targetY);


// ====================== MISSION SITE APPROACH SETTINGS =================

// Total Y distance from the start to the mission site (meters). This is the
// 0.9 the original code drove with moveBy(0.9, false).
const float SITE_TRAVEL_M = 0.9;

// Stop this far before the site to correct heading and X position.
const float STOP_SHORT_M = 0.18;

// X position the robot should line up with at the site (meters).
// -1 = use the robot's starting X (what the old code did by driving
// straight in Y). Set a real value if the site isn't straight ahead.
const float MISSION_SITE_X = -1;

// Skip the sideways correction if the robot is already this close in X (m).
const float POS_DEADBAND_M = 0.02;

// Strafe-correct at most this many times (a second pass fixes overshoot).
const int MAX_CORRECTION_PASSES = 2;

// Vision readings averaged for each position check.
const int VISION_AVG_READINGS = 5;

// Final approach: stop when the ultrasonic sensor reads this distance (m).
// HC-SR04 sensors are unreliable under ~0.03 m.
const double SITE_STANDOFF_M = 0.05;

// Final approach power (slow) and safety limits.
const int APPROACH_POWER = 50;
const float APPROACH_MAX_OVERSHOOT_M = 0.08;   // past the vision Y target
const unsigned long APPROACH_TIMEOUT_MS = 4000;

// Retry settings for the color sensor and voltmeter.
const int MAX_READ_ATTEMPTS = 3;
const int NUDGE_POWER = 50;
const unsigned long NUDGE_MS = 120;     // short burst, roughly 1-2 cm

// Safety limit for any single strafe (ms).
const unsigned long STRAFE_TIMEOUT_MS = 4000;

float averageVision(bool useX);
void strafeAxisTo(bool useX, float target);
void correctAtSite(float heading, float siteX);
void approachSite(int dir, float targetY);
void nudgeForward();

void setup() {
    Enes100.begin("TBD", HYDROGEN, 74, 1120);







    Serial.begin(9600);

    // Color sensor pins must be configured, otherwise digitalWrite() on S2/S3
    // only toggles the internal pull-up and the filter never switches properly.
    pinMode(PIN_COLOR_SENSOR_S2, OUTPUT);
    pinMode(PIN_COLOR_SENSOR_S3, OUTPUT);
    pinMode(PIN_COLOR_SENSOR_OUT, INPUT);
    pinMode(PIN_COLOR_SENSOR_LED, OUTPUT);
    digitalWrite(PIN_COLOR_SENSOR_LED, COLOR_SENSOR_LED_OFF);

    pinMode(PIN_ULTRASONIC_TRIG, OUTPUT);
    pinMode(PIN_ULTRASONIC_ECHO, INPUT);
    pinMode(PIN_VOLTMETER, INPUT);
   // randomSeed(analogRead(A0));
   // int randomAngle = random(0, 360);
   // Tank.setAngle(randomAngle);
    SERVO1.attach(PIN_SERVO1);
    SERVO2.attach(PIN_SERVO2);

   
   // Tank.setLeftMotorPWM(255);
   // Tank.setRightMotorPWM(255);

   

  
}


void loop() {

    if(!complete) {
        // ------------------- GO TO THE MISSION SITE -------------------
        float startX = averageVision(true);
        float startY = averageVision(false);

        // Site is above us (+Y) if we start in the bottom half, else below.
        int dir = (startY < 1) ? 1 : -1;
        float heading = (dir > 0) ? PI / 2 : -PI / 2;
        float siteX = (MISSION_SITE_X < 0) ? startX : MISSION_SITE_X;

        // 1. Drive most of the way, stopping short of the site.
        orient(heading);
        float stopY = startY + dir * (SITE_TRAVEL_M - STOP_SHORT_M);
        moveTo(stopY, false);
        delay(200);

        // 2-4. Fix heading, line up in X by strafing, re-check heading.
        correctAtSite(heading, siteX);

        // 5. Creep forward until the ultrasonic sensor reads the standoff
        //    distance (falls back to the vision Y target if no echo).
        approachSite(dir, startY + dir * SITE_TRAVEL_M);

        // ------------------- READ THE MISSION -------------------------
        moveServos();
        delay(100);

        // 6. Read, nudging closer and retrying if the reading fails.
        int color = readColorSensor();
        for (int attempt = 1;
             color == COLOR_UNKNOWN && attempt < MAX_READ_ATTEMPTS;
             attempt++) {
            nudgeForward();
            color = readColorSensor();
        }
        Enes100.mission(LED_COLOR, color);
        delay(100);

        int voltage = readVoltmeter();
        for (int attempt = 1;
             voltage == 0 && attempt < MAX_READ_ATTEMPTS;
             attempt++) {
            nudgeForward();
            voltage = readVoltmeter();
        }
        Enes100.mission(VOLTAGE_OUTPUT, voltage);
        delay(100);

        // Back straight up to the starting Y.
        moveTo(startY, false, true);

        delay(100);
        orient(0);

        // Drive toward the goal (+X). When an obstacle is closer than
        // OBSTACLE_DIST_M, strafe sideways around it while still facing +X.
        while (Enes100.getX() < 3.0) {
            double loop_distance = readDistanceSensor();   // meters, -1 = no echo

            if (loop_distance != -1 && loop_distance < OBSTACLE_DIST_M) {
                reset();
                delay(200);

                double currY = Enes100.getY();
                if (currY < 1.2) {
                    strafeBy(STRAFE_DISTANCE_M);    // avoid by going up (+Y)
                } else {
                    strafeBy(-STRAFE_DISTANCE_M);   // avoid by going down (-Y)
                }
                delay(200);

                // Strafing can twist the robot slightly; straighten back out.
                orient(0);
                delay(200);
            } else {
                forward(80);
            }

            delay(100);
        }
        reset();   // reached x = 3.0: stop before lining up with the log
        delay(200);

        // Line up with the log: strafe sideways to y = LOG_Y, facing +X.
        orient(0);
        strafeToY(LOG_Y);
        delay(200);
        orient(0);   // straighten out after strafing
        delay(200);

        // Cross the log at 90% power until x = LOG_END_X.
        // LOG_TIMEOUT_MS stops the motors if the robot gets stuck or the
        // marker can't be seen while climbing.
        unsigned long logStart = millis();
        while (Enes100.getX() < LOG_END_X &&
               millis() - logStart < LOG_TIMEOUT_MS) {
            forward(LOG_POWER);
        }
        reset();   // stop at the end of the course
  //Enes100.println(Tank.readDistanceSensor(1));
  


    }
    complete = true;
    delay(100);
  
}




void orient(float goalAngle) {
   Enes100.println("Orienting...");
   float currentAngle = Enes100.getTheta();
  
   // Calculate initial error
   float error = goalAngle - currentAngle;
  
   // Normalize error to be between -PI and PI, so the robot always turns the
   // short way and targets like 3*PI/2 work (getTheta() reports -PI to PI).
   while (error > PI) error -= 2 * PI;
   while (error < -PI) error += 2 * PI;


   // Loop until the robot is within an acceptable tolerance (e.g., 0.05 radians)
   while (abs(error) > 0.10) {

        if (Enes100.isVisible()) {
            if (error > 0) {
                // Error is positive, turn left
                turnLeft(60);
                delay(75);
                reset();
                delay(250);
                Enes100.print("turning left");

            } else {
                // Error is negative, turn right

                turnRight(60);
                delay(75);
                reset();
                delay(250);
                Enes100.print("turning right");
            }
            
            // Update current angle and recalculate error
            currentAngle = Enes100.getTheta();
            error = goalAngle - currentAngle;
            
      
            // Re-normalize error
            while (error > PI) error -= 2 * PI;
            while (error < -PI) error += 2 * PI;
        }
        Enes100.println("Goal angle: " + String(goalAngle) + ", current angle: " + String(currentAngle) + ", error " + String(error));
   }
  
   // Stop motors once target is reached
   reset();
}


void moveAhead(float toPos, bool facingGoal) {
   float currPos;
   float error;
   if(facingGoal) {
       currPos = Enes100.getX();
       error = currPos-toPos;
       while(currPos < toPos) {
           forward(50);
           currPos = Enes100.getX();
       }
   } else {
       currPos = Enes100.getY();
       error = currPos-toPos;
       if (error > 0) {
           while(currPos > toPos) {
               forward(50);
               currPos = Enes100.getY();
           }
       }
       else{
           while(currPos < toPos) {
               forward(50);
               currPos = Enes100.getY();
           }
       }
   }
}


// Drives straight until the X (facingGoal = true) or Y (facingGoal = false)
// coordinate reaches targetPos (an ABSOLUTE position on the field).
// Because the target is a fixed position, small errors from earlier moves
// don't add up the way they do with "move by" distances.
//   reverse = false (default): drives forward.
//   reverse = true: drives BACKWARD, e.g. to back away from the mission site
//                   without turning around.
// The robot must already be facing along the axis it is moving on
// (call orient() first).
// Example: facing +Y at y = 1.4, back up to y = 0.5:
//   moveTo(0.5, false, true);
// It slows to MOVE_CORRECTION_POWER for the last MOVE_SLOWDOWN_M. If it still
// overshoots by more than POS_DEADBAND_M, it makes one slow pass back.
void moveTo(float targetPos, bool facingGoal, bool reverse) {
   int power = facingGoal ? 50 : 60;   // same powers moveBy() used

   // Clear any leftover motor signals before choosing a direction.
   reset();

   float currPos = facingGoal ? Enes100.getX() : Enes100.getY();
   bool increasing = (targetPos > currPos);

   unsigned long start = millis();
   while (Enes100.isVisible() &&
          (increasing ? currPos < targetPos : currPos > targetPos) &&
          millis() - start < MOVE_TIMEOUT_MS) {
       // Slow down for the last stretch so the robot coasts less past
       // the target when the motors stop.
       bool nearTarget = fabs(targetPos - currPos) < MOVE_SLOWDOWN_M;
       drive(nearTarget ? MOVE_CORRECTION_POWER : power, reverse);
       currPos = facingGoal ? Enes100.getX() : Enes100.getY();
   }
   reset();
   delay(150);   // let the robot settle before checking for overshoot

   // Overshoot correction: one slow pass in the opposite direction.
   currPos = averageVision(facingGoal);
   bool overshot = increasing ? (currPos > targetPos) : (currPos < targetPos);
   if (overshot && fabs(currPos - targetPos) > POS_DEADBAND_M) {
       Serial.print("moveTo overshoot: ");
       Serial.print(fabs(currPos - targetPos), 3);
       Serial.println(" m, correcting");

       // Stop as soon as the robot is back inside half the deadband, rather
       // than driving all the way to the target and overshooting again.
       float stopAt = increasing ? targetPos + POS_DEADBAND_M / 2
                                 : targetPos - POS_DEADBAND_M / 2;
       start = millis();
       while (Enes100.isVisible() &&
              (increasing ? currPos > stopAt : currPos < stopAt) &&
              millis() - start < MOVE_TIMEOUT_MS) {
           drive(MOVE_CORRECTION_POWER, !reverse);
           currPos = facingGoal ? Enes100.getX() : Enes100.getY();
       }
       reset();
   }
}

// Strafes sideways (without turning) until the Y coordinate has changed by
// deltaY. Positive deltaY = toward +Y, negative = toward -Y.
// Assumes the robot is facing +X; see STRAFE_LEFT_IS_PLUS_Y.
void strafeBy(float deltaY) {
   // Clear any leftover motor signals (e.g. from forward()) first, so no
   // motor gets forward and reverse signals at the same time.
   reset();

   bool goPlusY = (deltaY > 0);
   float targetY = Enes100.getY() + deltaY;
   float currY = Enes100.getY();

   while (Enes100.isVisible() &&
          (goPlusY ? currY < targetY : currY > targetY)) {
       if (goPlusY == STRAFE_LEFT_IS_PLUS_Y) {
           strafeLeft(STRAFE_POWER);
       } else {
           strafeRight(STRAFE_POWER);
       }
       currY = Enes100.getY();
   }

   reset();
}

// ======================= MISSION SITE APPROACH =======================

// Averages VISION_AVG_READINGS vision readings of X (useX = true) or Y.
// Readings taken while the marker isn't visible are skipped.
float averageVision(bool useX) {
   float sum = 0;
   int count = 0;
   for (int attempt = 0; attempt < VISION_AVG_READINGS * 3 &&
                         count < VISION_AVG_READINGS; attempt++) {
       if (Enes100.isVisible()) {
           sum += useX ? Enes100.getX() : Enes100.getY();
           count++;
       }
       delay(20);
   }
   if (count == 0) {
       // Never saw the marker: fall back to a single reading.
       return useX ? Enes100.getX() : Enes100.getY();
   }
   return sum / count;
}

// Strafes (without turning) until X (useX = true) or Y reaches target.
// Works for any heading: it uses the current angle to work out whether
// strafeLeft() or strafeRight() moves the robot the right way.
void strafeAxisTo(bool useX, float target) {
   reset();

   // Direction strafeLeft() moves the robot: 90 degrees left of the heading.
   float th = Enes100.getTheta();
   float leftAlongAxis = useX ? -sin(th) : cos(th);
   if (!STRAFE_LEFT_IS_PLUS_Y) leftAlongAxis = -leftAlongAxis;

   float curr = useX ? Enes100.getX() : Enes100.getY();
   bool increase = (target > curr);
   bool useLeft = ((leftAlongAxis > 0) == increase);

   unsigned long start = millis();
   while (Enes100.isVisible() &&
          (increase ? curr < target : curr > target) &&
          millis() - start < STRAFE_TIMEOUT_MS) {
       if (useLeft) {
           strafeLeft(STRAFE_POWER);
       } else {
           strafeRight(STRAFE_POWER);
       }
       curr = useX ? Enes100.getX() : Enes100.getY();
   }

   reset();
}

// Steps 2-4 at the stopping point: fix the heading, strafe to line up with
// the site in X, then re-check the heading (orient() returns immediately if
// it is already within tolerance).
void correctAtSite(float heading, float siteX) {
   orient(heading);
   delay(200);

   for (int pass = 0; pass < MAX_CORRECTION_PASSES; pass++) {
       float xError = siteX - averageVision(true);
       Serial.print("Site X error: ");
       Serial.print(xError, 3);
       Serial.println(" m");
       if (fabs(xError) <= POS_DEADBAND_M) break;   // close enough

       strafeAxisTo(true, siteX);
       delay(200);
   }

   orient(heading);
   delay(200);
}

// Step 5: creep toward the site at low power. Stops when the ultrasonic
// sensor reads SITE_STANDOFF_M. If the sensor gets no echo, it stops at the
// vision target Y instead. Also stops if it goes APPROACH_MAX_OVERSHOOT_M
// past the target or runs out of time.
void approachSite(int dir, float targetY) {
   reset();
   float limitY = targetY + dir * APPROACH_MAX_OVERSHOOT_M;
   unsigned long start = millis();

   while (millis() - start < APPROACH_TIMEOUT_MS) {
       double d = readDistanceSensor();       // meters, -1 = no echo
       float y = Enes100.getY();

       bool atStandoff  = (d != -1 && d <= SITE_STANDOFF_M);
       bool pastTarget  = (dir > 0) ? (y >= targetY) : (y <= targetY);
       bool pastLimit   = (dir > 0) ? (y >= limitY)  : (y <= limitY);

       if (atStandoff) break;                 // ultrasonic says we're there
       if (pastTarget && d == -1) break;      // no echo: trust vision
       if (pastLimit) break;                  // safety limit

       forward(APPROACH_POWER);
   }

   reset();
}

// Step 6 retry: short, slow push forward to get the sensors closer.
void nudgeForward() {
   reset();
   forward(NUDGE_POWER);
   delay(NUDGE_MS);
   reset();
   delay(200);
}

// =====================================================================

// Strafes (without turning) until the robot is at Y = targetY.
// Assumes the robot is facing +X.
void strafeToY(float targetY) {
   strafeBy(targetY - Enes100.getY());
}

// Drives straight forward, or backward if reverse is true.
void drive(int power, bool reverse) {
  if (reverse) {
    backward(power);
  } else {
    forward(power);
  }
}


void forward(int power) {
  analogWrite(PIN_MOTOR_1_FORWARD, power);
  analogWrite(PIN_MOTOR_2_FORWARD, power);
  analogWrite(PIN_MOTOR_3_FORWARD, power);
  analogWrite(PIN_MOTOR_4_FORWARD, power);
}

// Drives all four wheels in reverse. The forward pins are set to 0 first so
// a motor is never driven both ways at once.
void backward(int power) {
  analogWrite(PIN_MOTOR_1_FORWARD, 0);
  analogWrite(PIN_MOTOR_2_FORWARD, 0);
  analogWrite(PIN_MOTOR_3_FORWARD, 0);
  analogWrite(PIN_MOTOR_4_FORWARD, 0);
  analogWrite(PIN_MOTOR_1_REVERSE, power);
  analogWrite(PIN_MOTOR_2_REVERSE, power);
  analogWrite(PIN_MOTOR_3_REVERSE, power);
  analogWrite(PIN_MOTOR_4_REVERSE, power);
}

void strafeRight(int power) {
  analogWrite(PIN_MOTOR_1_FORWARD, power);
  analogWrite(PIN_MOTOR_2_REVERSE, power);
  analogWrite(PIN_MOTOR_3_FORWARD, power);
  analogWrite(PIN_MOTOR_4_REVERSE, power);
}

void strafeLeft(int power) {
  analogWrite(PIN_MOTOR_1_REVERSE, power);
  analogWrite(PIN_MOTOR_2_FORWARD, power);
  analogWrite(PIN_MOTOR_3_REVERSE, power);
  analogWrite(PIN_MOTOR_4_FORWARD, power);
}

void reset() {
  analogWrite(PIN_MOTOR_1_FORWARD, 0);
  analogWrite(PIN_MOTOR_2_FORWARD, 0);
  analogWrite(PIN_MOTOR_3_FORWARD, 0);
  analogWrite(PIN_MOTOR_4_FORWARD, 0);
  analogWrite(PIN_MOTOR_1_REVERSE, 0);
  analogWrite(PIN_MOTOR_2_REVERSE, 0);
  analogWrite(PIN_MOTOR_3_REVERSE, 0);
  analogWrite(PIN_MOTOR_4_REVERSE, 0);
}

void turnLeft(int power) {
  analogWrite(PIN_MOTOR_1_REVERSE, power);
  analogWrite(PIN_MOTOR_2_FORWARD, power);
  analogWrite(PIN_MOTOR_3_FORWARD, power);
  analogWrite(PIN_MOTOR_4_REVERSE, power);
}

void turnRight(int power) {
  analogWrite(PIN_MOTOR_1_FORWARD, power);
  analogWrite(PIN_MOTOR_2_REVERSE, power);
  analogWrite(PIN_MOTOR_3_REVERSE, power);
  analogWrite(PIN_MOTOR_4_FORWARD, power);
}


// ============================ COLOR SENSOR ============================

// Selects a photodiode filter and measures the LOW half-period of OUT (µs).
// S2/S3: LOW/LOW = RED, LOW/HIGH = BLUE, HIGH/HIGH = GREEN, HIGH/LOW = CLEAR.
// Returns 0 if no pulse arrived before the timeout (i.e. essentially dark).
unsigned long readColorChannel(uint8_t s2, uint8_t s3) {
  digitalWrite(PIN_COLOR_SENSOR_S2, s2);
  digitalWrite(PIN_COLOR_SENSOR_S3, s3);
  delay(5);  // let the output settle after switching filters
  return pulseIn(PIN_COLOR_SENSOR_OUT, LOW, COLOR_PULSE_TIMEOUT_US);
}

// Takes ONE reading through the RED filter only and returns the LED whose
// pulse range it falls in, or COLOR_UNKNOWN if it fits none.
// matchDistance receives how far the reading is from the middle of that range
// (0 = dead center, 1 = right at the edge). It is used to break vote ties.
int takeColorSample(float &matchDistance) {
  unsigned long redPulse = readColorChannel(LOW, LOW);

  matchDistance = 999.0;

  if (COLOR_DEBUG) {
    Serial.print("  red pulse= ");
    Serial.print(redPulse);
  }

  // A timeout (0) means no light -> can't classify
  if (redPulse == 0) {
    if (COLOR_DEBUG) Serial.println("  -> no signal");
    return COLOR_UNKNOWN;
  }

  int bestColor = COLOR_UNKNOWN;
  for (int c = 0; c < NUM_COLORS; c++) {
    if (redPulse >= RED_PULSE_MIN[c] && redPulse <= RED_PULSE_MAX[c]) {
      bestColor = c;
      break;   // ranges don't overlap, so the first match is the only one
    }
  }

  if (bestColor == COLOR_UNKNOWN) {
    if (COLOR_DEBUG) Serial.println("  -> outside all ranges, ignored");
    return COLOR_UNKNOWN;
  }

  float center = (RED_PULSE_MIN[bestColor] + RED_PULSE_MAX[bestColor]) / 2.0;
  float halfWidth = (RED_PULSE_MAX[bestColor] - RED_PULSE_MIN[bestColor]) / 2.0;
  float bestDist = fabs((float)redPulse - center) / halfWidth;

  if (COLOR_DEBUG) {
    Serial.print("  -> ");
    Serial.println(COLOR_NAMES[bestColor]);
  }

  matchDistance = bestDist;
  return bestColor;
}

// Takes NUM_SAMPLES readings, lets each one vote, and returns the color with
// the most votes (COLOR_WHITE, COLOR_RED, COLOR_YELLOW, COLOR_GREEN,
// COLOR_BLUE), or COLOR_UNKNOWN if no sample matched anything.
// Ties are broken by whichever color sat closest to the middle of its range on average.
int readColorSensor() {
  int votes[NUM_COLORS] = { 0 };
  float distSum[NUM_COLORS] = { 0 };

  if (COLOR_DEBUG) Serial.println("Reading color sensor...");

  for (int i = 0; i < NUM_SAMPLES; i++) {
    float d;
    int c = takeColorSample(d);
    if (c != COLOR_UNKNOWN) {
      votes[c]++;
      distSum[c] += d;
    }
    delay(20);
  }

  int best = COLOR_UNKNOWN;
  for (int c = 0; c < NUM_COLORS; c++) {
    if (votes[c] == 0) continue;
    if (best == COLOR_UNKNOWN ||
        votes[c] > votes[best] ||
        (votes[c] == votes[best] &&
         distSum[c] / votes[c] < distSum[best] / votes[best])) {
      best = c;
    }
  }

  Serial.print("Detected color: ");
  Serial.print(COLOR_NAMES[best]);
  if (best != COLOR_UNKNOWN) {
    Serial.print(" (");
    Serial.print(votes[best]);
    Serial.print("/");
    Serial.print(NUM_SAMPLES);
    Serial.print(" samples)");
  }
  Serial.println();

  return best;
}

// =====================================================================


// Returns the distance to the nearest object in METERS, or -1 if no echo
// came back (nothing within range).
double readDistanceSensor() {
  // Clears the trigPin
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
  delayMicroseconds(2);
  // Sets the trigPin on HIGH state for 10 micro seconds
  digitalWrite(PIN_ULTRASONIC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
  // Reads the echoPin, returns the sound wave travel time in microseconds
  us_duration = pulseIn(PIN_ULTRASONIC_ECHO, HIGH, ULTRASONIC_TIMEOUT_US);

  // pulseIn() returns 0 on timeout: no echo, so nothing in front.
  if (us_duration == 0) {
    Serial.println("Distance: no echo");
    return -1;
  }

  // Sound travels 0.034 cm/µs; halve for the round trip, then cm -> m.
  double meters = us_duration * 0.034 / 2.0 / 100.0;
  Serial.print("Distance: ");
  Serial.print(meters, 2);
  Serial.println(" m");
  return meters;
}

// ============================= VOLTMETER =============================

// Averages READS_PER_SAMPLE analogRead()s and converts to volts.
float readVoltageSample() {
  long sum = 0;
  for (int i = 0; i < READS_PER_SAMPLE; i++) {
    sum += analogRead(PIN_VOLTMETER);
    delay(2);
  }
  float raw = (float)sum / READS_PER_SAMPLE;          // 0 - 1023
  return raw * (ADC_REF_VOLTS / 1023.0) * VOLT_SCALE;  // volts
}

// Takes ONE voltage sample and rounds it to the nearest whole volt.
// Returns 1-5, or 0 if the sample is out of range or too close to halfway
// between two values. roundingError receives |voltage - rounded value|.
int takeVoltageVote(float &roundingError) {
  float volts = readVoltageSample();
  int rounded = (int)(volts + 0.5);    // round to nearest integer
  roundingError = fabs(volts - rounded);

  Serial.print("  voltage= ");
  Serial.print(volts, 2);
  Serial.print(" V");

  if (rounded < VOLT_MIN || rounded > VOLT_MAX) {
    Serial.println("  -> out of range, ignored");
    return 0;
  }
  if (roundingError > MAX_ROUNDING_ERROR) {
    Serial.println("  -> too close to halfway, ignored");
    return 0;
  }

  Serial.print("  -> ");
  Serial.print(rounded);
  Serial.println(" V");
  return rounded;
}

// Takes NUM_VOLT_SAMPLES samples, lets each one vote, and returns the whole
// voltage (1-5) with the most votes, or 0 if no sample voted.
// Ties are broken by whichever value the samples sat closest to on average.
int readVoltmeter() {
  int votes[NUM_VOLT_VALUES] = { 0 };
  float errSum[NUM_VOLT_VALUES] = { 0 };

  Serial.println("Reading voltmeter...");

  for (int i = 0; i < NUM_VOLT_SAMPLES; i++) {
    float err;
    int v = takeVoltageVote(err);
    if (v != 0) {
      int idx = v - VOLT_MIN;
      votes[idx]++;
      errSum[idx] += err;
    }
    delay(20);
  }

  int best = -1;
  for (int i = 0; i < NUM_VOLT_VALUES; i++) {
    if (votes[i] == 0) continue;
    if (best == -1 ||
        votes[i] > votes[best] ||
        (votes[i] == votes[best] &&
         errSum[i] / votes[i] < errSum[best] / votes[best])) {
      best = i;
    }
  }

  Serial.print("Detected voltage: ");
  if (best == -1) {
    Serial.println("UNKNOWN");
    return 0;
  }
  Serial.print(best + VOLT_MIN);
  Serial.print(" V (");
  Serial.print(votes[best]);
  Serial.print("/");
  Serial.print(NUM_VOLT_SAMPLES);
  Serial.println(" samples)");

  return best + VOLT_MIN;
}

void moveServos() {

  // Starting position: servo 1 at 170, servo 2 stopped.
  SERVO1.write(170);
  SERVO2.writeMicroseconds(1500);
  delay(2000);


  // Move both.
  SERVO1.write(10);
  SERVO2.writeMicroseconds(1600);
  delay(1500);


  // Stop servo 2 and pause.
  SERVO2.writeMicroseconds(1500);
  delay(2000);


  // Return both.
  SERVO1.write(170);
  SERVO2.writeMicroseconds(1400);
  delay(1500);


  // Stop servo 2 and allow servo 1 to finish.
  SERVO2.writeMicroseconds(1500);
  delay(2000);


  // Stop sending control signals to both servos.
  SERVO1.detach();
  SERVO2.detach();

}

// =====================================================================
