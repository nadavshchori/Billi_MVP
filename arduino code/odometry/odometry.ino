#include <Encoder.h>
const int MAX_SPEED = 255;
volatile int posi = 0;

const int M1DIR = 30;
const int M1SPEED = 4;
#define M1ENC_A 2
#define M1ENC_B 22
Encoder ENC1(M1ENC_A, M1ENC_B);


const int M2DIR = 24;
const int M2SPEED = 5;
#define M2ENC_A 3
#define M2ENC_B 32
Encoder ENC2(M2ENC_A, M2ENC_B);

const int M3DIR = 26;
const int M3SPEED = 6;
#define M3ENC_A 18
#define M3ENC_B 34
Encoder ENC3(M3ENC_A, M3ENC_B);

const int M4DIR = 28;
const int M4SPEED = 7;
#define M4ENC_A 19
#define M4ENC_B 36
Encoder ENC4(M4ENC_A, M4ENC_B);

// IMU PINS


long prevT = 0;
float prevpos1 = 0;
float prevpos2 = 0;
float prevpos3 = 0;
float prevpos4 = 0;

float eprev1 = 0;
float eprev2 = 0;
float eprev3 = 0;
float eprev4 = 0;

float eintegral1 = 0;
float eintegral2 = 0;
float eintegral3 = 0;
float eintegral4 = 0;


float prevv1 = 0;
float prevv2 = 0;
float prevv3 = 0;
float prevv4 = 0;

float prev2v1 = 0;
float prev2v2 = 0;
float prev2v3 = 0;
float prev2v4 = 0;

float pwr1 = 0;
float pwr2 = 0;
float pwr3 = 0;
float pwr4 = 0;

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
  if (pwr < 10){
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




int R = 15; //wheel dist from center
int WHEEL_R = 6;
float robot_x;
float robot_y;
float robot_theta;

float prev_robot_x = 0;
float prev_robot_y = 0;
float prev_robot_theta = 0;

float prev_error_robot_coor = 0;
float prev_error_robot_theta = 0;

float integral_error_robot_coor = 0;
float integral_error_robot_theta = 0;

void center_to_omni_calc(float *returned_w_, float Vx, float Vy, float Wz){
  //fill later
  //ask for AI
}


void omni_to_center_calc(float *returned_v_, float w1, float w2, float w3, float w4){
  //fill later
  //ask for AI
}

void odometry_PID(float *returned_w_, int target_x, int target_y, int target_theta, long dt){
  float kp_co = 1;
  float ki_co = 0;
  float kd_co = 0;

  float kp_th = 1;
  float ki_th = 0;
  float kd_th = 0;


  float delta_x = target_x - robot_x;
  float delta_y = target_y - robot_y;
  float delta_theta = target_theta - robot_theta;
  
  
  // x and y -------------------------------------
  
  double dist = sqrt(pow(delta_x, 2) + pow(delta_y, 2));

  float dir[] = {delta_x/dist, delta_y/dist};

  double error = dist;

  //derivative
  float dedt = (error - prev_error_robot_coor)/dt;

  //integral
  integral_error_robot_coor = integral_error_robot_coor + error*dt;

  
  float u = kp_co*error + ki_co*integral_error + kd_co*dedt;


  // theta ---------------------------------------


  float error_theta = delta_theta;
  
  //derivative
  float dedt_theta = (error_theta - prev_error_robot_theta)/dt;

  //integral
  integral_error_robot_theta = integral_error_robot_theta + error*dt;

  float w = kp_th*error_theta + ki_th*integral_error_robot_theta + kd_th*dedt_theta

  //updating prevs --------------------------------
  prev_error_robot_coor = error;
  prev_error_robot_theta = error_theta;


  returned_w_ = {dir[0]*u, dir[1]*u, w}

}






























void setup(){
  Serial.begin(19200);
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
  
  // targets in tics per sec

  int target1 = 3000;
  int target2 = -3000;
  int target3 = 3000;
  int target4 = -3000;
  
  float kp = 0.06;
  float kd = 0.00001;
  float ki = 0.009;

  long currT = micros();
  float deltaT = ((float) (currT - prevT))/( 1.0e6 );
  prevT = currT;


  // positions
  int pos1 = ENC1.read();
  int pos2 = ENC2.read();
  int pos3 = ENC3.read();
  int pos4 = ENC4.read();

  
  int v1 = (pos1 - prevpos1)/deltaT;
  int v2 = (pos2 - prevpos2)/deltaT;
  int v3 = (pos3 - prevpos3)/deltaT;
  int v4 = (pos4 - prevpos4)/deltaT;
  
  // mean v
  int vavg1 = (v1+prevv1+prev2v1)/3;
  int vavg2 = (v2+prevv2+prev2v2)/3;
  int vavg3 = (v3+prevv3+prev2v3)/3;
  int vavg4 = (v4+prevv4+prev2v4)/3;
  
  // errors
  int e1 = vavg1 - target1;
  int e2 = vavg2 - target2;
  int e3 = vavg3 - target3;
  int e4 = vavg4 - target4;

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

  // adding direction
  int dir1 = motorDirection(u1);
  int dir2 = motorDirection(u2);
  int dir3 = motorDirection(u3);
  int dir4 = motorDirection(u4);
  
  // motors power
  //pwr1 = pwr1 + fabs(u1);
  //pwr2 = pwr2 + fabs(u2);
  //pwr3 = pwr3 + fabs(u3);
  //pwr4 = pwr4 + fabs(u4);

  pwr1 = fabs(u1);
  pwr2 = fabs(u2);
  pwr3 = fabs(u3);
  pwr4 = fabs(u4);
  
  pwr1 = limitPower(pwr1);
  pwr2 = limitPower(pwr2);
  pwr3 = limitPower(pwr3);
  pwr4 = limitPower(pwr4);

  // signal the motor
  setMotor(dir3,pwr3,M3SPEED,M3DIR);
  setMotor(dir4,pwr4,M4SPEED,M4DIR);
  setMotor(dir1,pwr1,M1SPEED,M1DIR);
  setMotor(dir2,pwr2,M2SPEED,M2DIR);
  


  prevpos1 = pos1;
  prevpos2 = pos2;
  prevpos3 = pos3;
  prevpos4 = pos4;

  prev2v1 = prevv1;
  prev2v2 = prevv2;
  prev2v3 = prevv3;
  prev2v4 = prevv4;

  prevv1 = v1;
  prevv2 = v2;
  prevv3 = v3;
  prevv4 = v4;

  eprev1 = e1;
  eprev2 = e2;
  eprev3 = e3;
  eprev4 = e4;

  Serial.print(v1);
  Serial.print(" ");
  Serial.print(v2);
  Serial.print(" ");
  Serial.print(v3);
  Serial.print(" ");
  Serial.print(v4);
  Serial.print(" ");
  Serial.print(target1);
  Serial.println();
}