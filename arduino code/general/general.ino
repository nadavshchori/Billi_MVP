#include <Encoder.h>
const int MAX_SPEED = 30;
volatile int posi = 0;

const int M1DIR = A0;
const int M1SPEED = 11;
// const int M1ENC_A = A1;
// const int M1ENC_B = A2;
#define M1ENC_A A1
#define M1ENC_B A2
Encoder ENC1(M1ENC_A, M1ENC_B);


const int M2DIR = A3;
const int M2SPEED = 10;
// const int M2ENC_A = A4;
// const int M2ENC_B = A5;
#define M2ENC_A A4
#define M2ENC_B A5
Encoder ENC2(M2ENC_A, M2ENC_B);

const int M3DIR = 12;
const int M3SPEED = 9;
// const int M3ENC_A = 8;
// const int M3ENC_B = 7;
#define M3ENC_A 7
#define M3ENC_B 8
Encoder ENC3(M3ENC_A, M3ENC_B);

const int M4DIR = 5;
const int M4SPEED = 6;
// const int M4ENC_A = 4;
// const int M4ENC_B = 2;
#define M4ENC_A 4
#define M4ENC_B 2
Encoder ENC4(M4ENC_A, M4ENC_B);



long prevT = 0;
float eprev1 = 0;
float eprev2 = 0;
float eprev3 = 0;
float eprev4 = 0;
float eintegral1 = 0;
float eintegral2 = 0;
float eintegral3 = 0;
float eintegral4 = 0;

void setMotor(int dir, int pwmVal, int pwm, int in1){
  analogWrite(pwm,pwmVal);
  if(dir == 1){
    digitalWrite(in1,HIGH);
  }
  else if(dir == -1){
    digitalWrite(in1,LOW);
  }
  else{
    digitalWrite(in1,LOW);
    analogWrite(pwm,0);
  }  
}

float limitPower(float pwr){
  if(pwr > MAX_SPEED){
    pwr = MAX_SPEED;
  }
  if (pwr < 18){
    pwr = 0;
  }
  return pwr;
}

int motorDirection(float u){
  int dir = 1;
  if(u>0){
    dir = -1;
  }
  return dir;
}

void setup(){
  Serial.begin(2000000);
  // while (!Serial) {  ;  }

  pinMode (M1DIR, OUTPUT);
  pinMode (M1SPEED, OUTPUT);
  pinMode (M1ENC_A, INPUT);
  pinMode (M1ENC_B, INPUT);
  
  pinMode (M2DIR, OUTPUT);
  pinMode (M2SPEED, OUTPUT);
  pinMode (M2ENC_A, INPUT);
  pinMode (M2ENC_B, INPUT);

  pinMode (M3DIR, OUTPUT);
  pinMode (M3SPEED, OUTPUT);
  pinMode (M3ENC_A, INPUT);
  pinMode (M3ENC_B, INPUT);


  pinMode (M4DIR, OUTPUT);
  pinMode (M4SPEED, OUTPUT);
  pinMode (M4ENC_A, INPUT);
  pinMode (M4ENC_B, INPUT);

  delay(1500);
}

void loop() {
  
  // targets
  int target1 = 1500;
  int target2 = 1500;
  int target3 = 1500;
  int target4 = 1500;
  
  float kp = 1.5;
  float kd = 0.08;
  float ki = 0.02;

  long currT = micros();
  float deltaT = ((float) (currT - prevT))/( 1.0e6 );
  prevT = currT;

  // positions
  int pos1 = ENC1.read();
  int pos2 = ENC2.read();
  int pos3 = ENC3.read();
  int pos4 = ENC4.read();

  // errors
  int e1 = pos1 - target1;
  int e2 = pos2 - target2;
  int e3 = pos3 - target3;
  int e4 = pos4 - target4;

  // derivatives
  float dedt1 = (e1-eprev1)/(deltaT);
  float dedt2 = (e2-eprev2)/(deltaT);
  float dedt3 = (e3-eprev3)/(deltaT);
  float dedt4 = (e4-eprev4)/(deltaT);

  // integral
  eintegral1 = eintegral1 + e1*deltaT;
  eintegral2 = eintegral2 + e2*deltaT;
  eintegral3 = eintegral3 + e3*deltaT;
  eintegral4 = eintegral4 + e4*deltaT;

  // control signalS
  float u1 = kp*e1 + kd*dedt1 + ki*eintegral1;
  float u2 = kp*e2 + kd*dedt2 + ki*eintegral2;
  float u3 = kp*e3 + kd*dedt3 + ki*eintegral3;
  float u4 = kp*e4 + kd*dedt4 + ki*eintegral4;

  // motors power
  float pwr1 = fabs(u1);
  float pwr2 = fabs(u2);
  float pwr3 = fabs(u3);
  float pwr4 = fabs(u4);

  pwr1 = limitPower(pwr1);
  pwr2 = limitPower(pwr2);
  pwr3 = limitPower(pwr3);
  pwr4 = limitPower(pwr4);

  // motors direction
  int dir1 = motorDirection(u1);
  int dir2 = motorDirection(u2);
  int dir3 = motorDirection(u3);
  int dir4 = motorDirection(u4);

  // signal the motor
  setMotor(dir1,pwr1,M1SPEED,M1DIR);
  setMotor(dir2,pwr2,M2SPEED,M2DIR);
  setMotor(dir3,pwr3,M3SPEED,M3DIR);
  setMotor(dir4,pwr4,M4SPEED,M4DIR);


  eprev1 = e1;
  eprev2 = e2;
  eprev3 = e3;
  eprev4 = e4;

  Serial.print(pos1);
  Serial.print(" ");
  Serial.print(pos2);
  Serial.print(" ");
  Serial.print(pos3);
  Serial.print(" ");
  Serial.print(pos4);
  Serial.println();


  // TESTS
  
  // analogWrite(M1SPEED,255);
  // digitalWrite(M1DIR, HIGH);
  // delay(1000);
  // analogWrite(M1SPEED,255);
  // digitalWrite(M1DIR, LOW);
  // delay(1000);
  // analogWrite(M1SPEED,0);
  // digitalWrite(M1DIR, LOW);
  // delay(1000);

  // analogWrite(M2SPEED,255);
  // digitalWrite(M2DIR, HIGH);
  // delay(1000);
  // analogWrite(M2SPEED,255);
  // digitalWrite(M2DIR, LOW);
  // delay(1000);
  // analogWrite(M2SPEED,0);
  // digitalWrite(M2DIR, LOW);
  // delay(1000);

  // analogWrite(M3SPEED,255);
  // digitalWrite(M3DIR, HIGH);
  // delay(1000);
  // analogWrite(M3SPEED,255);
  // digitalWrite(M3DIR, LOW);
  // delay(1000);
  // analogWrite(M3SPEED,0);
  // digitalWrite(M3DIR, LOW);
  // delay(1000);

  // analogWrite(M4SPEED,255);
  // digitalWrite(M4DIR, HIGH);
  // delay(1000);
  // analogWrite(M4SPEED,255);
  // digitalWrite(M4DIR, LOW);
  // delay(1000);
  // analogWrite(M4SPEED,0);
  // digitalWrite(M4DIR, LOW);
  // delay(1000);
}