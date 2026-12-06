#include <Enes100.h>
#include <Servo.h>


#define PIN_MOTOR_1_FORWARD 4
#define PIN_MOTOR_1_REVERSE 10
#define PIN_MOTOR_2_FORWARD 9
#define PIN_MOTOR_2_REVERSE 7
#define PIN_MOTOR_3_FORWARD 8
#define PIN_MOTOR_3_REVERSE 6
#define PIN_MOTOR_4_FORWARD 5
#define PIN_MOTOR_4_REVERSE 11

#define PIN_ULTRASONIC_ECHO 13
#define PIN_ULTRASONIC_TRIG 12

#define PIN_COLOR_SENSOR_LED 3
#define PIN_COLOR_SENSOR_OUT 2
#define PIN_COLOR_SENSOR_S2 1
#define PIN_COLOR_SENSOR_S3 0

const int PIN_SERVO_1 = A2;
const int PIN_SERVO_2 = A3;
int colorData = 0;
long us_duration;
int distance;
double loop_distance

Servo SERVO1;
Servo SERVO2;
#include "Arduino.h"
#include "Enes100.h"
#include "Tank.h"


void setup() {

  SERVO1.attach(PIN_SERVO_1);
  SERVO2.attach(PIN_SERVO_2);






  
   // randomSeed(analogRead(A0));
   // int randomAngle = random(0, 360);
   // Tank.setAngle(randomAngle);

   // Tank.setLeftMotorPWM(255);
   // Tank.setRightMotorPWM(255);

  
  
  
}


void loop() {

  delay(500);

  loop_distance = readDistanceSensor();
   while(loop_distance == -1 || loop_distance > 0.3) {
       forward(60);
       loop_distance = readDistanceSensor()
   }
   //Enes100.println(Tank.readDistanceSensor(1));
   if(loop_distance < 0.3) {
       double currY = Enes100.getY();
       if (currY < 1.2) { //avoid by going up
           orient(PI/2);
           delay(500);
           moveBy(0.5, false);
           delay(500);
           orient(0);
           delay(500);
       } else {
           orient(3*PI/2);
           delay(500);
           moveBy(-0.5, false);
           delay(500);
           orient(0);
           delay(500);
       }
   }
  
}




void orient(float goalAngle) {
   Enes100.println("Orienting...");
   float currentAngle = Enes100.getTheta();
  
   // Calculate initial error
   float error = goalAngle - currentAngle;
  
   // Normalize error to be between -PI and PI
   while (error > 3.14159) error -= 2 * 3.14159;
   while (error < -3.14159) error += 2 * 3.14159;


   // Loop until the robot is within an acceptable tolerance (e.g., 0.05 radians)
   while (abs(error) > 0.04) {
       if (error > 0) {
           // Error is positive, turn left
           Tank.setLeftMotorPWM(-60);
           Tank.setRightMotorPWM(60);
       } else {
           // Error is negative, turn right
           Tank.setLeftMotorPWM(60);
           Tank.setRightMotorPWM(-60);
       }
      
       // Update current angle and recalculate error
       currentAngle = Enes100.getTheta();
       error = goalAngle - currentAngle;
      
       // Re-normalize error
       while (error > 3.14159) error -= 2 * 3.14159;
       while (error < -3.14159) error += 2 * 3.14159;
   }
  
   // Stop motors once target is reached
   Tank.setLeftMotorPWM(0);
   Tank.setRightMotorPWM(0);
}


void moveAhead(float toPos, bool facingGoal) {
   float currPos;
   float error;
   if(facingGoal) {
       currPos = Enes100.getX();
       error = currPos-toPos;
       while(currPos < toPos) {
           Tank.setLeftMotorPWM(60);
           Tank.setRightMotorPWM(60);
           currPos = Enes100.getX();
       }
   } else {
       currPos = Enes100.getY();
       error = currPos-toPos;
       if (error > 0) {
           while(currPos > toPos) {
               Tank.setLeftMotorPWM(60);
               Tank.setRightMotorPWM(60);
               currPos = Enes100.getY();
           }
       }
       else{
           while(currPos < toPos) {
               Tank.setLeftMotorPWM(60);
               Tank.setRightMotorPWM(60);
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
           while (currPos < targetPos) {
               Tank.setLeftMotorPWM(60);
               Tank.setRightMotorPWM(60);
               currPos = Enes100.getX();
           }
       } else {
           while (currPos > targetPos) {
               Tank.setLeftMotorPWM(60);
               Tank.setRightMotorPWM(60);
               currPos = Enes100.getX();
           }
       }
   } else {
       startPos = Enes100.getY();
       targetPos = startPos + deltaPos;
       currPos = startPos;
      
       if (deltaPos > 0) {
           while (currPos < targetPos) {
               Tank.setLeftMotorPWM(60);
               Tank.setRightMotorPWM(60);
               currPos = Enes100.getY();
           }
       } else {
           while (currPos > targetPos) {
               Tank.setLeftMotorPWM(60);
               Tank.setRightMotorPWM(60);
               currPos = Enes100.getY();
           }
       }
   }
  
   // Stop motors once target is reached
   Tank.setLeftMotorPWM(0);
   Tank.setRightMotorPWM(0);
}


// void moveAhead(float moveBy, bool facingGoal) {
//     float currPos;
//     float error;
//     if(facingGoal) {
//         currPos = Enes100.getX();
//         error = currPos-toPos;
//         while(currPos < toPos) {
//             Tank.setLeftMotorPWM(60);
//             Tank.setRightMotorPWM(60);
//             currPos = Enes100.getX();
//         }
//     } else {
//         currPos = Enes100.getY();
//         error = currPos-toPos;
//         if (error > 0) {
//             while(currPos > toPos) {
//                 Tank.setLeftMotorPWM(60);
//                 Tank.setRightMotorPWM(60);
//                 currPos = Enes100.getY();
//             }
//         }
//         else{
//             while(currPos < toPos) {
//                 Tank.setLeftMotorPWM(60);
//                 Tank.setRightMotorPWM(60);
//                 currPos = Enes100.getY();
//             }
//         }
//     }
// }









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

void readColorSensor() {
  digitalWrite(PIN_COLOR_SENSOR_S2, LOW);  //S2/S3 levels define which set of photodiodes we are using LOW/LOW is for RED LOW/HIGH is for Blue and HIGH/HIGH is for green
  digitalWrite(PIN_COLOR_SENSOR_S3, LOW);
  Serial.print("Red value= ");
  colorData = pulseIn(PIN_COLOR_SENSOR_OUT, LOW);  //here we wait until "out" go LOW, we start measuring the duration      and stops when "out" is HIGH again
  Serial.print(map(colorData, 60, 15, 0, 100));
  Serial.print("\t");
  delay(20);

  digitalWrite(PIN_COLOR_SENSOR_S2, LOW);
  digitalWrite(PIN_COLOR_SENSOR_S3, HIGH);
  Serial.print("Blue value= ");
  colorData = pulseIn(PIN_COLOR_SENSOR_OUT, LOW);  //here we wait until "out" go LOW, we start measuring the duration and stops when "out" is HIGH again
  Serial.print(map(colorData, 80, 11, 0, 100));
  Serial.print("\t");
  delay(20);


  digitalWrite(PIN_COLOR_SENSOR_S2, HIGH);
  digitalWrite(PIN_COLOR_SENSOR_S3, HIGH);
  Serial.print("Green value= ");
  colorData = pulseIn(PIN_COLOR_SENSOR_OUT, LOW);  //here we wait until "out" go LOW, we start measuring the duration and stops when "out" is HIGH again
  Serial.print(map(colorData, 80, 20, 0, 100));
  Serial.print("\t");
  delay(20);


  Serial.println();


  delay(200);
}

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
