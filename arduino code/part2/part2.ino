#include <Encoder.h>


#define ENCA 8 // YELLOW
#define ENCB 7 // WHITE
#define PWM 9
#define IN1 12

Encoder myENC(ENCA, ENCB);

long prevT = 0;
float eprev = 0;
float eintegral = 0;

void setup() {
  Serial.begin(2000000);
  pinMode(ENCA,INPUT);
  pinMode(ENCB,INPUT);
  myENC.write(0);
  delay(1500);
  //attachInterrupt(digitalPinToInterrupt(ENCA),readEncoder,RISING);
}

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


void loop() {
  int target = 500;
  float kp = 1;
  float kd = 0.025;
  float ki = 0.02;
  
  long currT = micros();
  float deltaT = ((float) (currT - prevT))/( 1.0e6 );
  prevT = currT;
  
  int pos = myENC.read();

  // error
  int e = pos - target;

  // derivative
  float dedt = (e-eprev)/(deltaT);

  // integral
  eintegral = eintegral + e*deltaT;

  // control signal
  float u = kp*e + kd*dedt + ki*eintegral;

  // motor power
  float pwr = fabs(u);
  if( pwr > 125){
    pwr = 125;
  }
  if (pwr < 15){
    pwr = 0;
  }
  if (pwr < 20 && pwr != 0){
    pwr = 20;
  }
  

  

  // motor direction
  int dir = 1;
  if(u<0){
    dir = -1;
  }


  // signal the motor
  setMotor(dir,pwr,PWM,IN1);


  eprev = e;

  Serial.print(target);
  Serial.print(" ");
  Serial.print(pos);
  Serial.println();

}

