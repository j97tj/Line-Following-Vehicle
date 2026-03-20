
#include <Wire.h>
#include <Pixy2.h>
#include <PIDLoop.h>

#define max 255 // max speed 
#define base 150 // base speed
#define GREEN_SIG 1
#define YELLOW_SIG 2
#define ENA 8  // Left Motor Speed
#define ENB 9  // Right Motor Speed
#define IN1 23   // Left Motor Forward
#define IN2 25   // Left Motor Backward
#define IN3 27   // Right Motor Forward
#define IN4 29   // Right Motor Backward
#define SW  2   // Switch 
#define RF  52   // Red LED Front
#define GF  36   // Green LED Front
#define RB  38   // Red LED Back
#define TRIG_PINF 44  //TRIG Pin Front US
#define TRIG_PINS 45  //TRIG Pin Side US
#define ECHO_PINF 46  //ECHO Pin Front US
#define ECHO_PINS 47  //ECHO Pin Side US
#define knckSens A0   //KNOCK sensors pin
#define threshold 6000 //KNOCK threshold
#define RX1 19   //just for Bluetooth Module, used for easier debugging
#define TX1 18
//Serial. if debugging from USB to PC
//Serial. if debugging with HC-05 Bluetooth Module
int sensRead = 0; // Global Var for KNOCK sensor
int turn;
int greenX = -1;
int yellowX = -1;
volatile bool emergencyStopFlag = false;
Pixy2 pixy;
PIDLoop pidLoop(5500.0, 200.0, 200.0, false);  // PID with tuned parameters 1st: 5500, 200, 200
int getLineError() {
 //Serial.println("Made it to line");
  pixy.line.getMainFeatures();
  if (pixy.line.numVectors) {
    return pixy.line.vectors[0].m_x1 - (pixy.frameWidth / 2);
  }
  return 0;  // Default to center if no line detected
}

void driveMotors(int leftSpeed, int rightSpeed) {
    leftSpeed = constrain(leftSpeed, -max, max);
    rightSpeed = constrain(rightSpeed, -max, max);
   //Serial.println("Left Speed: ");
   //Serial.print(leftSpeed);
   //Serial.print(" Right Speed: ");
   //Serial.print(rightSpeed);
    if (leftSpeed > 0) {
        analogWrite(ENA, leftSpeed);
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);
    } else {
        analogWrite(ENA, -leftSpeed);
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);
    }

    if (rightSpeed > 0) {
        analogWrite(ENB, rightSpeed);
        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);
    } else {
        analogWrite(ENB, -rightSpeed);
        digitalWrite(IN3, LOW);
        digitalWrite(IN4, HIGH);
    }
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

void trafficLight() {
  greenX = -1;
  yellowX = -1;
  pixy.changeProg("ccc");
  pixy.ccc.getBlocks();
  for (int i = 0; i < pixy.ccc.numBlocks; i++) {
    if (pixy.ccc.blocks[i].m_signature == GREEN_SIG) {
      greenX = pixy.ccc.blocks[i].m_x;
    }
    else if (pixy.ccc.blocks[i].m_signature == YELLOW_SIG) {
      yellowX = pixy.ccc.blocks[i].m_x;
    }
  }
  pixy.changeProg("line");
  if (greenX != -1 && yellowX != -1) {
    if (greenX < yellowX) {
      pixy.line.setNextTurn(-90);  // Example: Make a turn
    }
    else if (greenX > yellowX) {
      pixy.line.setNextTurn(90);  // Example: Make a turn
    }
  }
  else if (yellowX == -1) {
    return;
  }
}

bool detectObstacleF() {
  digitalWrite(TRIG_PINF, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PINF, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PINF, LOW);

  long duration = pulseIn(ECHO_PINF, HIGH);
  float distance = duration * 0.034 / 2;  // Convert to mm
  return distance < 30;  // Stop if object detected within 300mm
}

bool detectObstacleS() {
  digitalWrite(TRIG_PINS, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PINS, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PINS, LOW);

  long duration = pulseIn(ECHO_PINS, HIGH);
  float distance = duration * 0.034 / 2;  // Convert to mm
  return distance < 32;  // Stop if object detected within 320mm
}
void readSW() {
  
}
void readSWISR() {
  emergencyStopFlag = true;
  digitalWrite(RF, HIGH);
  digitalWrite(GF, LOW);      
}
void collision() {
  sensRead = analogRead(knckSens);
  while (sensRead >= threshold) {
   //Serial.println("I am reading something...");
   //Serial.println(sensRead);
    // toggle the status of the ledPin:
    stopMotors();
    digitalWrite(RF, HIGH);
    digitalWrite(GF, LOW);
    delay(5000);
  }
}

void setup() {
  //Serial.begin(115200);
  Serial.begin(115200);
  pixy.init();
  pixy.setLamp(1, 1);
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(TRIG_PINF, OUTPUT);
  pinMode(ECHO_PINF, INPUT);
  pinMode(RF, OUTPUT);
  pinMode(RB, OUTPUT);
  pinMode(GF, OUTPUT);
  digitalWrite(RB, HIGH);
  digitalWrite(RF, HIGH);
  pinMode(SW, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SW), readSWISR, CHANGE);
}

void loop() {
  if (emergencyStopFlag) {
    stopMotors();
    while (digitalRead(SW) == HIGH) {
      digitalWrite(RF, HIGH);
      digitalWrite(GF, LOW);
      delay(100);
    }
    emergencyStopFlag = false;
  }
  else {
    collision();
    digitalWrite(RF, LOW);
    digitalWrite(GF, HIGH);
   //Serial.println("Correct Line Color Detected! Following the line...");
    pixy.changeProg("line_tracking");
    if (detectObstacleF()) {
      stopMotors();
      return;
    }
    int error = getLineError();
    /*Serial.print("Error: ");
    Serial.println(error);
    Serial.print("NumVectors normal loop: ");
    Serial.println(pixy.line.numVectors);*/
    pidLoop.update(error);

    int correction = pidLoop.m_command;
    int leftSpeed = constrain(base + correction, 0, max);
    int rightSpeed = constrain(base - correction, 0, max);
    
    driveMotors(leftSpeed, rightSpeed);
    
    static bool hardTurnFlag = false;
    static unsigned long hardTurnTime = 0;
    const int hardTurnThreshold = 24;  // Threshold for detecting sharp turns 1st 23
    const int turnDelay = 300;  // Delay before executing sharp turn
    if (error > hardTurnThreshold) {
      turn = 0;
    }
    if (error < -hardTurnThreshold) {
      turn = 1;
    }
    if (!hardTurnFlag && (error > hardTurnThreshold || error < -hardTurnThreshold)) {
      Serial.println("Hard turn detected! Delaying...");
      stopMotors();
      delay(800);  // Brief pause before correcting
      driveMotors(max, max);  // Move forward slightly
      delay(turnDelay);  // Allow the car to move forward more before committing to the turn
      stopMotors();
      delay(400);
      if (error > hardTurnThreshold) {  // Turning Left
          Serial.println("Hard Left Turn Initiated");
          unsigned long turnStartTime = millis();  // Timeout failsafe
          while (true) {
              pixy.line.getMainFeatures();  // Refresh line data
              if (pixy.line.numVectors > 0) break;  // Exit loop when a line is found
              driveMotors(max, -max);  // Rotate left
              if (millis() - turnStartTime > 3000) break;  // Timeout after 3 sec
          }
      } 
      else {  // Turning Right
          Serial.println("Hard Right Turn Initiated");
          unsigned long turnStartTime = millis();  // Timeout failsafe
          while (true) {
              pixy.line.getMainFeatures();  // Refresh line data
              if (pixy.line.numVectors > 0) break;  // Exit loop when a line is found
              driveMotors(-max, max);  // Rotate right
              if (millis() - turnStartTime > 3000) break;  // Timeout after 3 sec
          }
      }
      stopMotors();  // Stop after re-aligning
      hardTurnFlag = true;
      hardTurnTime = millis();
    }
    if (hardTurnFlag && millis() - hardTurnTime > 2500) { //time before another turn 1st: 2000
      hardTurnFlag = false;
    }
    if (pixy.line.intersections->m_n == 3) { 
          //Serial.println("3-way, stop here"); 
          driveMotors(0, 0); // Stop at intersections
          delay(1000);
          if ((pixy.line.intersections->m_intLines->m_angle == 0 && pixy.line.intersections->m_intLines->m_angle == 90) ||
              (pixy.line.intersections->m_intLines->m_angle == 0 && pixy.line.intersections->m_intLines->m_angle == -90)) {
            pixy.line.setNextTurn(0);
            while(!detectObstacleS()) {
            //Serial.println("Yielding at 3-way. Vehicle within 32cm on leftside");
              delay(1000);
            }
          }
          else if (pixy.line.intersections->m_intLines->m_angle == -90 && pixy.line.intersections->m_intLines->m_angle == 90) {
            trafficLight();
            if (yellowX == -1) {
              if (detectObstacleS() == true) {
                pixy.line.setNextTurn(-90);
                while(!detectObstacleS()) {
                //Serial.println("Yielding at 3-way. Vehicle within 32cm on leftside");
                delay(1000);
                }
              }
              else {
                pixy.line.setNextTurn(90);
                delay(1000);
              }
            }
            else {
              trafficLight();
            }
          }  
      }
    if (pixy.line.intersections->m_n == 4) {  
          //Serial.println("4-way, stop here");
          driveMotors(0, 0); // Stop at intersections
          pixy.line.setNextTurn(0);
          delay(1000);
          while(!detectObstacleS()) {
           //Serial.println("Yielding at 4-way. Vehicle within 32cm on leftside");
            delay(1000);
          }
          // Decision logic for turns (Modify this based on your desired behavior)
      }
    if (pixy.line.numVectors == 0) {
      driveMotors(0,0);
    }
  }
}

