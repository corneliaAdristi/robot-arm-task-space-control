#define MLENCA 34
#define MLENCB 15
#define MRENCA 39
#define MRENCB 4

#define MLEN 13
#define MLIN1 12
#define MLIN2 14
#define MREN 27
#define MRIN1 26
#define MRIN2 25

#define DTR PI/180.0
#define RTD 180.0/PI

#define PPR 620

int counterLEFT = 0;
int counterRIGHT = 0;

bool state_BLEFT;
bool state_BRIGHT;

int linemode = 0;
float L1 = 0.4;
float L2 = 0.3;
float time_old = 0.0;
float dt = 0.02;
float waktutraj = 2.0;
float t = 0.0;
float x = 0.0;
float x_cmd = 0.0;
float x_init = 0.0;
float x_d = 0.0;
float y = 0.0;
float y_cmd = 0.0;
float y_init = 0.0;
float y_d = 0.0;
float q1 = 0.0;
float q2 = 50.0*DTR;
float q1_now = 0.0;
float q2_now = 0.0;
float ddx = 0.0;
float ddy = 0.0;
float ex = 0.0;
float ey = 0.0;
float ex_old = 0.0;
float ey_old = 0.0;
float int_ex = 0.0; 
float int_ey = 0.0;
float der_ex = 0.0;
float der_ey = 0.0;  
float ddq1_ref = 0.0;
float ddq2_ref = 0.0; 
float Kp = 40.0;
float Ki = 1.0;
float Kd = 20.0;
float v1 = 0.0;
float v2 = 0.0;
float dq1 = 0.0;
float dq2 = 0.0;
float dc1 = 0.0;
float dc2 = 0.0;
float k = 5000;

void IRAM_ATTR encoderLEFT()
{
  state_BLEFT = digitalRead(MLENCB);
  if(state_BLEFT)
  {
    counterLEFT--;
  }
  else
  {
    counterLEFT++;
  }
}

void IRAM_ATTR encoderRIGHT()
{
  state_BRIGHT = digitalRead(MRENCB);
  if(state_BRIGHT)
  {
    counterRIGHT++;
  }
  else
  {
    counterRIGHT--;
  }
}

void forward_kinematic(float *x, float *y, float q1, float q2)
{
  q1_now = q1 + ((float)counterLEFT/(float)PPR)*360*DTR;
  q2_now = q2 + ((float)counterRIGHT/(float)PPR)*360*DTR;
  
  *x = L1*cos(q1_now) + L2*cos(q1_now+q2_now);
  *y = L1*sin(q1_now) + L2*sin(q1_now+q2_now);
}

void trajectory_line(float t)
{
  if(t < 0.02)
  {
    x_init = x;
    y_init = y;
    
    if(linemode == 1){
      linemode = 0;
    }else{
      linemode = 1;
    }
     
    if(linemode==0){
      x_cmd = x - 0.2;
      y_cmd = y - 0.2;
    }else{
      x_cmd = x + 0.2;
      y_cmd = y + 0.2;
    }
  }

  x_d = (x_cmd-x_init)*t/waktutraj + x_init;
  y_d = (y_cmd-y_init)*t/waktutraj + y_init;
}

void hitung_PIDController(float *ddx, float *ddy, float ex, float ey)
{
  der_ex = (ex - ex_old)/dt;
  der_ey = (ey - ey_old)/dt;
  
  int_ex += ex*dt;
  int_ey += ey*dt;
  
  *ddx = Kp*ex + Ki*int_ex + Kd*der_ex;
  *ddy = Kp*ey + Ki*int_ey + Kd*der_ey;
}

void inverse_jacobian(float *ddq1_ref, float *ddq2_ref, float ddx, float ddy, float q1, float q2)
{
  double jacobian[2][2] = {{-(L1*sin(q1)+L2*sin(q1+q2)), -L2*sin(q1+q2)},{L1*cos(q1)+L2*cos(q1+q2), L2*cos(q1+q2)}};
  double jacobian_adjoin[2][2] = {{jacobian[1][1], (-1)*jacobian[0][1]}, {(-1)*jacobian[1][0], jacobian[0][0]}};
  double jacobian_determinan = jacobian[0][0]*jacobian[1][1] - jacobian[0][1]*jacobian[1][0];
  
  double jacobian_inverse[2][2] = {{jacobian_adjoin[0][0]/jacobian_determinan, jacobian_adjoin[0][1]/jacobian_determinan}, {jacobian_adjoin[1][0]/jacobian_determinan, jacobian_adjoin[1][1]/jacobian_determinan}};
  
  *ddq1_ref = jacobian_inverse[0][0]*ddx*dt + jacobian_inverse[0][1]*ddy*dt;
  *ddq2_ref = jacobian_inverse[1][0]*ddx*dt + jacobian_inverse[1][1]*ddy*dt;
}
void setup() 
{
  Serial.begin(115200);
  pinMode(MLENCA, INPUT);
  pinMode(MLENCB, INPUT);
  pinMode(MRENCA, INPUT);
  pinMode(MRENCB, INPUT);

  pinMode(MLEN, OUTPUT);
  pinMode(MLIN1, OUTPUT);
  pinMode(MLIN2, OUTPUT);

  pinMode(MREN, OUTPUT);
  pinMode(MRIN1, OUTPUT);
  pinMode(MRIN2, OUTPUT);

  attachInterrupt(MLENCA, encoderLEFT, RISING);
  attachInterrupt(MRENCA, encoderRIGHT, RISING);

  ledcAttachPin(MLEN, 0);
  ledcAttachPin(MREN, 1);
 
  ledcSetup(0, 50, 8);
  ledcSetup(1, 50, 8);

  time_old = millis();
}

void loop() 
{
  forward_kinematic(&x, &y, q1, q2);
  trajectory_line(waktutraj*(t/waktutraj - trunc(t/waktutraj)));

  ex = x_d - x;
  ey = y_d - y;
  hitung_PIDController(&ddx, &ddy, ex, ey);
  ex_old = ex;
  ey_old = ey;

  inverse_jacobian(&ddq1_ref, &ddq2_ref, ddx, ddy, q1_now, q2_now);

  v1 = k*ddq1_ref;
  v2 = k*ddq2_ref;

  dc1 = v1;
  dc2 = v2;
  if(abs(dc1) > 100)
  {
    dc1 = dc1/(abs(dc1))*100;
  }
  if(dc1 > 0)
  {
    digitalWrite(MLIN1,HIGH);
    digitalWrite(MLIN2,LOW);
    ledcWrite(0, (dc1/100)*255);
  }
  else
  {
    digitalWrite(MLIN1,LOW);
    digitalWrite(MLIN2,HIGH);
    ledcWrite(0, (-1)*(dc1/100)*255);
  }

  if(abs(dc2) > 100)
  {
    dc2 = dc2/(abs(dc2))*100;
  }
  if(dc2 > 0)
  {
    digitalWrite(MRIN1,HIGH);
    digitalWrite(MRIN2,LOW);
    ledcWrite(1, (dc2/100)*255);
  }
  else
  {
    digitalWrite(MRIN1,LOW);
    digitalWrite(MRIN2,HIGH);
    ledcWrite(1, (-1)*(dc2/100)*255);
  }
  
  //Serial.println("t:"+String(t) + ", x_cmd:"+String(x_cmd) + ", y_cmd:"+String(y_cmd) + ", x_res:"+String(x) + ", y_res:"+String(y) + ", ddx:"+String(ddx) + ", ddy:"+String(ddy) + ", ddq1_ref:"+String(ddq1_ref) + ", ddq2_ref:"+String(ddq2_ref) + ", q1:"+String(q1) + ", q2:"+String(q2));
  Serial.println(String(t) + "," + String(x_cmd) + "," + String(y_cmd) + "," + String(x) + "," + String(y) + "," + String(ddx) + "," + String(ddy) + "," + String(ddq1_ref) + "," + String(ddq2_ref) + "," + String(q1_now) + "," + String(q2_now) + "," + String(linemode));
  t = t + dt;
}
