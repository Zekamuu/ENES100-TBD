#include "Arduino.h"
#include "Enes100.h"
#include "Tank.h"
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
  
   
   // Tank.setLeftMotorPWM(255);
   // Tank.setRightMotorPWM(255);

   

  
}


void loop() {

    if(!complete) {
        double currY = Enes100.getY();
        if(currY < 1) {
            orient(PI/2);
            moveBy(0.9, false);
        } else {
            orient(3*PI/2);
            moveBy(-0.9, false);
        } 
        int color = readColorSensor();
        Enes100.mission(LED_COLOR, color);

    }
    complete = true;
    delay(100);
  
}




void orient(float goalAngle) {
   Enes100.println("Orienting...");
   float currentAngle = Enes100.getTheta();
  
   // Calculate initial error
   float error = goalAngle - currentAngle;
  
   // Normalize error to be between -PI and PI
//    while (error > 3.14159) error -= 2 * 3.14159;
//    while (error < -3.14159) error += 2 * 3.14159;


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
    //    while (error > 3.14159) error -= 2 * 3.14159;
    //    while (error < -3.14159) error += 2 * 3.14159;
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


void moveBy(float deltaPos, bool facingGoal) {
   float startPos;
   float targetPos;
   float currPos;
   float error;


   if (facingGoal) {
       startPos = Enes100.getX();
       targetPos = startPos + deltaPos;
       currPos = startPos;
       
       if (deltaPos > 0) {
           while (Enes100.isVisible() && currPos < targetPos) {
               forward(50);
               currPos = Enes100.getX();
           }
       } else {
           while (Enes100.isVisible() && currPos > targetPos) {
               forward(50);
               currPos = Enes100.getX();
           }
       }
   } else {
       startPos = Enes100.getY();
       targetPos = startPos + deltaPos;
       currPos = startPos;
      
       if (deltaPos > 0) {
           while (Enes100.isVisible() && currPos < targetPos) {
               forward(60);
               currPos = Enes100.getY();
           }
       } else {
           while (Enes100.isVisible() && currPos > targetPos) {
               forward(60);
               currPos = Enes100.getY();
           }
       }
   }
  
   // Stop motors once target is reached
   reset();
}


void forward(int power) {
  analogWrite(PIN_MOTOR_1_FORWARD, power);
  analogWrite(PIN_MOTOR_2_FORWARD, power);
  analogWrite(PIN_MOTOR_3_FORWARD, power);
  analogWrite(PIN_MOTOR_4_FORWARD, power);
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


double readDistanceSensor() {
  // Clears the trigPin
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
  delayMicroseconds(2);
  // Sets the trigPin on HIGH state for 10 micro seconds
  digitalWrite(PIN_ULTRASONIC_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_ULTRASONIC_TRIG, LOW);
  // Reads the echoPin, returns the sound wave travel time in microseconds
  us_duration = pulseIn(PIN_ULTRASONIC_ECHO, HIGH);
  // Calculating the distance
  distance = us_duration * 0.034 / 2;
  // Prints the distance on the Serial Monitor
  Serial.print("Distance: ");
  Serial.println(distance);
  return distance;
}

double readVoltage() {
    double sum = 0;
    for(int i = 0; i < 4; i++) {
        sum += analogRead(PIN_VOLTMETER);
    }
    return sum / 5.0;
}



