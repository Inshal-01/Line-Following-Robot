#include <AFMotor_R4.h>
#include <MPU6050.h>
#include <math.h>

//Motors
AF_DCMotor leftMotor(1);
AF_DCMotor rightMotor(2);

// IR pins
#define IR1 A0
#define IR2 A1
#define IR3 A2
#define IR4 A3

//Ultrasonic
#define TRIG 12
#define ECHO 10



MPU6050 mpu; 
// PID
float Kp = 25;
float Ki = 0.0;
float Kd = 15;

int baseSpeed = 80;
int maxSpeed = 100;
int boost = 0;

float error = 0;
float previousError = 0;
float integral = 0;
float derivative = 0;
float PIDvalue = 0;

//TURN MEMORY (for alternating turns)
bool lastTurnLeft = false;

// SETUP


void setup()
{
  pinMode(IR1, INPUT);
  pinMode(IR2, INPUT);
  pinMode(IR3, INPUT);
  pinMode(IR4, INPUT);

  pinMode(TRIG, OUTPUT);
  pinMode(ECHO, INPUT);

  leftMotor.setSpeed(baseSpeed);
  rightMotor.setSpeed(baseSpeed);

  Wire.begin();
  mpu.initialize(); 
  
  Serial.begin(9600);
}

// DISTANCE

int getDistance()
{
  digitalWrite(TRIG, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG, LOW);

  long duration = pulseIn(ECHO, HIGH, 15000);
  if(duration == 0) return 999;

  return duration * 0.034 / 2;
}


// MOTOR CONTROL

void stopMotors()
{
  leftMotor.run(RELEASE);
  rightMotor.run(RELEASE);
}

void moveBackward()
{
  leftMotor.setSpeed(120);
  rightMotor.setSpeed(120);

  leftMotor.run(BACKWARD);
  rightMotor.run(BACKWARD);
}

void pivotLeft()
{
  leftMotor.run(RELEASE);
  rightMotor.setSpeed(120);
  rightMotor.run(FORWARD);
}

void pivotRight()
{
  rightMotor.run(RELEASE);
  leftMotor.setSpeed(120);
  leftMotor.run(FORWARD);
}


// LINE POSITION

int readLine()
{
  int s1 = digitalRead(IR1);
  int s2 = digitalRead(IR2);
  int s3 = digitalRead(IR3);
  int s4 = digitalRead(IR4);

  int position = 0;
  int count = 0;

  if(s1 == LOW){ position += -3; count++; }
  if(s2 == LOW){ position += -1; count++; }
  if(s3 == LOW){ position += 1;  count++; }
  if(s4 == LOW){ position += 3;  count++; }

  if(count == 0)
    return previousError;

  return position / count;
}


// OBSTACLE HANDLER

void handleObstacle()
{
  stopMotors();
  delay(200);

 
  // Alternate turn
  if(lastTurnLeft)
  {
    pivotRight();
    lastTurnLeft = false;
  }
  else
  {
    pivotLeft();
    lastTurnLeft = true;
  }

  delay(300);
  stopMotors();

  // Reset PID
  integral = 0;
  previousError = 0;
}



void loop()
{
    int16_t ax, ay, az;
    mpu.getAcceleration(&ax, &ay, &az);

    float denom = sqrt((float)ay * ay + (float)az * az);

    if (denom < 1) denom = 1; 

    float pitch = atan((float)ax / denom) * 180 / PI;
    static float prevPitch = 0;
    pitch = 0.7 * prevPitch + 0.3 * pitch;
    prevPitch = pitch;


    if (pitch > 6) {
      baseSpeed = 120;
      maxSpeed = 170;
    boost = 100;
    } 
    else {
      baseSpeed = 80;
      maxSpeed = 100;
       boost = 0;
    }
  int distance = getDistance();

  // OBSTACLE
  if(distance > 0 && distance < 8)
  {
    handleObstacle();
    return;
  }

  // PID LINE FOLLOW
  error = readLine();

  integral += error;
  integral = constrain(integral, -50, 50);
  derivative = error - previousError;

  PIDvalue = 1.2*(Kp * error) + (Ki * integral) + (Kd * derivative);
  PIDvalue = constrain(PIDvalue, -80, 80);

  int leftSpeed = baseSpeed + PIDvalue + boost;
  int rightSpeed = baseSpeed - PIDvalue + boost;

  // FORCE SHARP TURN when error is high
if (abs(error) >= 2)
{
  leftSpeed = baseSpeed + 2 * PIDvalue;
  rightSpeed = baseSpeed - 2 * PIDvalue;
}


 // allow reverse
leftSpeed = constrain(leftSpeed, -maxSpeed, maxSpeed);
rightSpeed = constrain(rightSpeed, -maxSpeed, maxSpeed);

// LEFT MOTOR
if (leftSpeed >= 0)
{
  leftMotor.run(FORWARD);
  leftMotor.setSpeed(leftSpeed);
}
else
{
  leftMotor.run(BACKWARD);
  leftMotor.setSpeed(-leftSpeed);
}

// RIGHT MOTOR
if (rightSpeed >= 0)
{
  rightMotor.run(FORWARD);
  rightMotor.setSpeed(rightSpeed);
}
else
{
  rightMotor.run(BACKWARD);
  rightMotor.setSpeed(-rightSpeed);
}

  previousError = error;
  Serial.print("Pitch: ");
Serial.print(pitch);
Serial.print(" | Boost: ");
Serial.print(boost);
Serial.print(" | L: ");
Serial.print(leftSpeed);
Serial.print(" | R: ");
Serial.println(rightSpeed);
}