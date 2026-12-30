#include<ESP32_Servo.h>

#define joint_1 5
#define joint_2 18
#define joint_3 19
#define joint_4 23
#define joint_5 33
#define joint_6 32
#define joint_7 2

#define DTR   PI/180.0
#define RTD   180.0/PI

int linemode = 0;

float L0 = 0.1;
float L1 = 0.02;
float L2 = 0.13;
float L3 = 0.02;
float L4 = 0.15;
float L5 = 0.0;
float L6 = 0.125;
float L7 = 0.0;

//float time_old = 0.0;

float dt = 0.02;
float waktutraj = 4.0;
float t = 0.0;
float k = 10;

float x = 0.0;
float y = 0.0;
float z = 0.0;

float x_cmd = 0.0;
float y_cmd = 0.0;
float z_cmd = 0.0;

float x_init = 0.0;
float y_init = 0.0;
float z_init = 0.0;

float x_d = 0.0;
float y_d = 0.0;
float z_d = 0.0;

float q1 = 20.0*DTR;
float q2 = 100.0*DTR;
float q3 = 0.0*DTR;
float q4 = 45.0*DTR;
float q5 = -90.0*DTR;
float q6 = 0.0*DTR;

float ddx = 0.0;
float ddy = 0.0;
float ddz = 0.0;

float ex = 0.0;
float ey = 0.0;
float ez = 0.0;

float ex_old = 0.0;
float ey_old = 0.0;
float ez_old = 0.0;

float int_ex = 0.0; 
float int_ey = 0.0;
float int_ez = 0.0;

float der_ex = 0.0;
float der_ey = 0.0;  
float der_ez = 0.0;

float ddq1_ref = 0.0;
float ddq2_ref = 0.0;
float ddq3_ref = 0.0;
float ddq4_ref = 0.0;
float ddq5_ref = 0.0;
float ddq6_ref = 0.0;

float Kp = 30.0;
float Ki = 1.0;
float Kd = 10.0;

float v1 = 0.0;
float v2 = 0.0;
float v3 = 0.0;
float v4 = 0.0;
float v5 = 0.0;
float v6 = 0.0;

float dq1 = 0.0;
float dq2 = 0.0;
float dq3 = 0.0;
float dq4 = 0.0;
float dq5 = 0.0;
float dq6 = 0.0;

float dc1 = 0.0;
float dc2 = 0.0;
float dc3 = 0.0;
float dc4 = 0.0;
float dc5 = 0.0;
float dc6 = 0.0;

void forward_kinematic(float *x, float *y, float *z, float q1, float q2, float q3, float q4, float q5, float q6);
void trajectory_line(float t);
void hitung_PIDController(float *ddx, float *ddy, float *ddz, float ex, float ey, float ez);
void inverse_jacobian(float *ddq1_ref, float *ddq2_ref, float *ddq3_ref, float *ddq4_ref, float *ddq5_ref, float *ddq6_ref, float ddx, float ddy, float ddz, float q1, float q2, float q3, float q4, float q5, float q6);

Servo servo_joint_1;
Servo servo_joint_2;
Servo servo_joint_3;
Servo servo_joint_4;
Servo servo_joint_5;
Servo servo_joint_6;

void setup() 
{
  Serial.begin(115200);
  pinMode(joint_1, OUTPUT);
  pinMode(joint_2, OUTPUT);
  pinMode(joint_3, OUTPUT);
  pinMode(joint_4, OUTPUT);
  pinMode(joint_5, OUTPUT);
  pinMode(joint_6, OUTPUT);

  ledcAttachPin(joint_1, 0);
  ledcAttachPin(joint_2, 1);
  ledcAttachPin(joint_3, 2);
  ledcAttachPin(joint_4, 3);
  ledcAttachPin(joint_5, 4);
  ledcAttachPin(joint_6, 5);
  
  ledcSetup(0, 50, 8);
  ledcSetup(1, 50, 8);
  ledcSetup(2, 50, 8);
  ledcSetup(3, 50, 8);
  ledcSetup(4, 50, 8);
  ledcSetup(5, 50, 8);

  servo_joint_1.attach(joint_1);
  servo_joint_2.attach(joint_2);
  servo_joint_3.attach(joint_3);
  servo_joint_4.attach(joint_4);
  servo_joint_5.attach(joint_5);
  servo_joint_6.attach(joint_6);
}

void loop() 
{
  forward_kinematic(&x, &y, &z, q1, q2, q3, q4, q5, q6);
  trajectory_line(waktutraj*(t/waktutraj - trunc(t/waktutraj)));

  ex = x_d - x;
  ey = y_d - y;
  ez = z_d - z;
  
  hitung_PIDController(&ddx, &ddy, &ddz, ex, ey, ez);
  
  ex_old = ex;
  ey_old = ey;
  ez_old = ez;

  inverse_jacobian(&ddq1_ref, &ddq2_ref, &ddq3_ref, &ddq4_ref, &ddq5_ref, &ddq6_ref, ddx, ddy, ddz, q1, q2, q3, q4, q5, q6);

  v1 = k*ddq1_ref;
  v2 = k*ddq2_ref;
  v3 = k*ddq3_ref;
  v4 = k*ddq4_ref;
  v5 = k*ddq5_ref;
  v6 = k*ddq6_ref;

  dq1 = dq1 + (2.083*v1 - 2.71*dq1)*dt;
  dq2 = dq2 + (2.083*v2 - 2.71*dq2)*dt;
  dq3 = dq3 + (2.083*v3 - 2.71*dq3)*dt;
  dq4 = dq4 + (2.083*v4 - 2.71*dq4)*dt;
  dq5 = dq5 + (2.083*v5 - 2.71*dq5)*dt;
  dq6 = dq6 + (2.083*v6 - 2.71*dq6)*dt;

  q1 = q1 + dq1*dt; 
  q2 = q2 + dq2*dt;
  q3 = q3 + dq3*dt;
  q4 = q4 + dq4*dt; 
  q5 = q5 + dq5*dt;
  q6 = q6 + dq6*dt;

  servo_joint_1.write(q1*RTD);
  servo_joint_2.write(q2*RTD);
  servo_joint_3.write(q3*RTD);
  servo_joint_4.write(q4*RTD);
  servo_joint_5.write(q5*RTD);
  servo_joint_6.write(q6*RTD);
  
  Serial.println("t:"+String(t) + ", x_cmd:"+String(x_cmd) + ", y_cmd:"+String(y_cmd) + ", z_cmd:"+String(z_cmd) + ", x_res:"+String(x) + ", y_res:"+String(y) + ", z_res:"+String(z) + ", q1:"+String(q1) + ", q2:"+String(q2) + ", q3:"+String(q3) + ", q4:"+String(q4) + ", q5:"+String(q5) + ", q6:"+String(q6));
  //Serial.println(String(t) + "," + String(x_cmd) + "," + String(y_cmd) + "," + String(x) + "," + String(y) + "," + String(ddx) + "," + String(ddy) + "," + String(ddq1_ref) + "," + String(ddq2_ref) + "," + String(q1_now) + "," + String(q2_now) + "," + String(linemode));
  t = t + dt;
}

void forward_kinematic(float *x, float *y, float *z, float q1, float q2, float q3, float q4, float q5, float q6)
{
  *x = L1*cos(q1) + L5*(cos(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) - sin(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + L6*(sin(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) + cos(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + L7*(sin(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) + cos(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + L3*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) + L4*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2)) + L2*cos(q1)*cos(q2);
  *y = L4*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2)) - L3*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) + L1*sin(q1) - L5*(cos(q5)*(cos(q1)*sin(q4) + cos(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) + sin(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L6*(sin(q5)*(cos(q1)*sin(q4) + cos(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) - cos(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L7*(sin(q5)*(cos(q1)*sin(q4) + cos(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) - cos(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) + L2*cos(q2)*sin(q1);
  *z = L0 + L3*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) - L4*(cos(q2)*cos(q3) - sin(q2)*sin(q3)) + L5*(sin(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3)) + cos(q4)*cos(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2))) - L6*(cos(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3)) - cos(q4)*sin(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2))) - L7*(cos(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3)) - cos(q4)*sin(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2))) + L2*sin(q2);
}

void hitung_PIDController(float *ddx, float *ddy, float *ddz, float ex, float ey, float ez)
{
  der_ex = (ex - ex_old)/dt;
  der_ey = (ey - ey_old)/dt;
  der_ez = (ez - ez_old)/dt;
  
  int_ex += ex*dt;
  int_ey += ey*dt;
  int_ez += ez*dt;
  
  *ddx = Kp*ex + Ki*int_ex + Kd*der_ex;
  *ddy = Kp*ey + Ki*int_ey + Kd*der_ey;
  *ddz = Kp*ez + Ki*int_ez + Kd*der_ez;
}

void inverse_jacobian(float *ddq1_ref, float *ddq2_ref, float *ddq3_ref, float *ddq4_ref, float *ddq5_ref, float *ddq6_ref, float ddx, float ddy, float ddz, float q1, float q2, float q3, float q4, float q5, float q6)
{
  // the pseudo-inverse is computed with the equation below
  // pseudo_inverse_jacobian = transpose(jacobian) * inverse(jacobian * transpose(jacobian))
  
  
  // Jacobian matrix elements
  double J11 = L3*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) - L4*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2)) - L1*sin(q1) + L5*(cos(q5)*(cos(q1)*sin(q4) + cos(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) + sin(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) + L6*(sin(q5)*(cos(q1)*sin(q4) + cos(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) - cos(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) + L7*(sin(q5)*(cos(q1)*sin(q4) + cos(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) - cos(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L2*cos(q2)*sin(q1);
  double J12 = L6*(cos(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) - cos(q4)*sin(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - L5*(sin(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) + cos(q4)*cos(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + L7*(cos(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) - cos(q4)*sin(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - L3*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2)) + L4*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) - L2*cos(q1)*sin(q2);
  double J13 = L6*(cos(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) - cos(q4)*sin(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - L5*(sin(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) + cos(q4)*cos(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + L7*(cos(q5)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) - cos(q4)*sin(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - L3*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2)) + L4*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3));
  double J14 = L5*cos(q5)*(cos(q4)*sin(q1) - sin(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) + L6*sin(q5)*(cos(q4)*sin(q1) - sin(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) + L7*sin(q5)*(cos(q4)*sin(q1) - sin(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)));
  double J15 = L6*(cos(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) - sin(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) - L5*(sin(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) + cos(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + L7*(cos(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) - sin(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2)));
  double J16 = 0;
  
  double J21 = L1*cos(q1) + L5*(cos(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) - sin(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + L6*(sin(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) + cos(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + L7*(sin(q5)*(sin(q1)*sin(q4) + cos(q4)*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3))) + cos(q5)*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2))) + L3*(cos(q1)*cos(q2)*cos(q3) - cos(q1)*sin(q2)*sin(q3)) + L4*(cos(q1)*cos(q2)*sin(q3) + cos(q1)*cos(q3)*sin(q2)) + L2*cos(q1)*cos(q2);
  double J22 = L5*(sin(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) - cos(q4)*cos(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L4*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) - L3*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2)) - L6*(cos(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) + cos(q4)*sin(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L7*(cos(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) + cos(q4)*sin(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L2*sin(q1)*sin(q2);
  double J23 = L5*(sin(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) - cos(q4)*cos(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L4*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) - L3*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2)) - L6*(cos(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) + cos(q4)*sin(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L7*(cos(q5)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)) + cos(q4)*sin(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2)));
  double J24 = - L5*cos(q5)*(cos(q1)*cos(q4) - sin(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) - L6*sin(q5)*(cos(q1)*cos(q4) - sin(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) - L7*sin(q5)*(cos(q1)*cos(q4) - sin(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1)));
  double J25 = L5*(sin(q5)*(cos(q1)*sin(q4) + cos(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) - cos(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L6*(cos(q5)*(cos(q1)*sin(q4) + cos(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) + sin(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2))) - L7*(cos(q5)*(cos(q1)*sin(q4) + cos(q4)*(sin(q1)*sin(q2)*sin(q3) - cos(q2)*cos(q3)*sin(q1))) + sin(q5)*(cos(q2)*sin(q1)*sin(q3) + cos(q3)*sin(q1)*sin(q2)));
  double J26 = 0;
  
  double J31 = 0;
  double J32 = L3*(cos(q2)*cos(q3) - sin(q2)*sin(q3)) + L4*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) - L5*(sin(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) - cos(q4)*cos(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3))) + L6*(cos(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) + cos(q4)*sin(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3))) + L7*(cos(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) + cos(q4)*sin(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3))) + L2*cos(q2);
  double J33 = L3*(cos(q2)*cos(q3) - sin(q2)*sin(q3)) + L4*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) - L5*(sin(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) - cos(q4)*cos(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3))) + L6*(cos(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) + cos(q4)*sin(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3))) + L7*(cos(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) + cos(q4)*sin(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3)));
  double J34 = - L6*sin(q4)*sin(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) - L7*sin(q4)*sin(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2)) - L5*cos(q5)*sin(q4)*(cos(q2)*sin(q3) + cos(q3)*sin(q2));
  double J35 = L5*(cos(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3)) - cos(q4)*sin(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2))) + L6*(sin(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3)) + cos(q4)*cos(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2))) + L7*(sin(q5)*(cos(q2)*cos(q3) - sin(q2)*sin(q3)) + cos(q4)*cos(q5)*(cos(q2)*sin(q3) + cos(q3)*sin(q2)));
  double J36 = 0;
  
  
  // transpose of the Jacobian
  double trans_J11 = J11;
  double trans_J12 = J21;
  double trans_J13 = J31;
  
  double trans_J21 = J12;
  double trans_J22 = J22;
  double trans_J23 = J32;
  
  double trans_J31 = J13;
  double trans_J32 = J23;
  double trans_J33 = J33;
  
  double trans_J41 = J14;
  double trans_J42 = J24;
  double trans_J43 = J34;
  
  double trans_J51 = J15;
  double trans_J52 = J25;
  double trans_J53 = J35;
  
  double trans_J61 = J16;
  double trans_J62 = J26;
  double trans_J63 = J36;
  
  
  // product jacobian * transpose(jacobian)
  double comp_11 = J11*trans_J11 + J12*trans_J21 + J13*trans_J31 + J14*trans_J41 + J15*trans_J51 + J16*trans_J61;
  double comp_12 = J11*trans_J12 + J12*trans_J22 + J13*trans_J32 + J14*trans_J42 + J15*trans_J52 + J16*trans_J62;
  double comp_13 = J11*trans_J13 + J12*trans_J23 + J13*trans_J33 + J14*trans_J43 + J15*trans_J53 + J16*trans_J63;
  
  double comp_21 = J21*trans_J11 + J22*trans_J21 + J23*trans_J31 + J24*trans_J41 + J25*trans_J51 + J26*trans_J61;
  double comp_22 = J21*trans_J12 + J22*trans_J22 + J23*trans_J32 + J24*trans_J42 + J25*trans_J52 + J26*trans_J62;
  double comp_23 = J21*trans_J13 + J22*trans_J23 + J23*trans_J33 + J24*trans_J43 + J25*trans_J53 + J26*trans_J63;
  
  double comp_31 = J31*trans_J11 + J32*trans_J21 + J33*trans_J31 + J34*trans_J41 + J35*trans_J51 + J36*trans_J61;
  double comp_32 = J31*trans_J12 + J32*trans_J22 + J33*trans_J32 + J34*trans_J42 + J35*trans_J52 + J36*trans_J62;
  double comp_33 = J31*trans_J13 + J32*trans_J23 + J33*trans_J33 + J34*trans_J43 + J35*trans_J53 + J36*trans_J63;
  
  
  // determinant of comp
  double determinan = comp_11*comp_22*comp_33 - comp_11*comp_23*comp_32 - comp_12*comp_21*comp_33 + comp_12*comp_23*comp_31 + comp_13*comp_21*comp_32 - comp_13*comp_22*comp_31;
  
  
  // inverse of comp
  double inv_comp_11 =  (comp_22*comp_33 - comp_23*comp_32) / determinan;
  double inv_comp_12 = -(comp_12*comp_33 - comp_13*comp_32) / determinan;
  double inv_comp_13 =  (comp_12*comp_23 - comp_13*comp_22) / determinan;
  
  double inv_comp_21 = -(comp_21*comp_33 - comp_23*comp_31) / determinan;
  double inv_comp_22 =  (comp_11*comp_33 - comp_13*comp_31) / determinan;
  double inv_comp_23 = -(comp_11*comp_23 - comp_13*comp_21) / determinan;
  
  double inv_comp_31 =  (comp_21*comp_32 - comp_22*comp_31) / determinan;
  double inv_comp_32 = -(comp_11*comp_32 - comp_12*comp_31) / determinan;
  double inv_comp_33 =  (comp_11*comp_22 - comp_12*comp_21) / determinan;
  
  
  // pseudo-inverse of the Jacobian
  double inv_J11 = trans_J11*inv_comp_11 + trans_J12*inv_comp_21 + trans_J13*inv_comp_31;
  double inv_J12 = trans_J11*inv_comp_12 + trans_J12*inv_comp_22 + trans_J13*inv_comp_32;
  double inv_J13 = trans_J11*inv_comp_13 + trans_J12*inv_comp_23 + trans_J13*inv_comp_33;
  
  double inv_J21 = trans_J21*inv_comp_11 + trans_J22*inv_comp_21 + trans_J23*inv_comp_31;
  double inv_J22 = trans_J21*inv_comp_12 + trans_J22*inv_comp_22 + trans_J23*inv_comp_32;
  double inv_J23 = trans_J21*inv_comp_13 + trans_J22*inv_comp_23 + trans_J23*inv_comp_33;
  
  double inv_J31 = trans_J31*inv_comp_11 + trans_J32*inv_comp_21 + trans_J33*inv_comp_31;
  double inv_J32 = trans_J31*inv_comp_12 + trans_J32*inv_comp_22 + trans_J33*inv_comp_32;
  double inv_J33 = trans_J31*inv_comp_13 + trans_J32*inv_comp_23 + trans_J33*inv_comp_33;
  
  double inv_J41 = trans_J41*inv_comp_11 + trans_J42*inv_comp_21 + trans_J43*inv_comp_31;
  double inv_J42 = trans_J41*inv_comp_12 + trans_J42*inv_comp_22 + trans_J43*inv_comp_32;
  double inv_J43 = trans_J41*inv_comp_13 + trans_J42*inv_comp_23 + trans_J43*inv_comp_33;
  
  double inv_J51 = trans_J51*inv_comp_11 + trans_J52*inv_comp_21 + trans_J53*inv_comp_31;
  double inv_J52 = trans_J51*inv_comp_12 + trans_J52*inv_comp_22 + trans_J53*inv_comp_32;
  double inv_J53 = trans_J51*inv_comp_13 + trans_J52*inv_comp_23 + trans_J53*inv_comp_33;
  
  double inv_J61 = trans_J61*inv_comp_11 + trans_J62*inv_comp_21 + trans_J63*inv_comp_31;
  double inv_J62 = trans_J61*inv_comp_12 + trans_J62*inv_comp_22 + trans_J63*inv_comp_32;
  double inv_J63 = trans_J61*inv_comp_13 + trans_J62*inv_comp_23 + trans_J63*inv_comp_33;
  
  
  // reference joint accelerations
  *ddq1_ref = inv_J11*ddx*dt + inv_J12*ddy*dt + inv_J13*ddz*dt;
  *ddq2_ref = inv_J21*ddx*dt + inv_J22*ddy*dt + inv_J23*ddz*dt;
  *ddq3_ref = inv_J31*ddx*dt + inv_J32*ddy*dt + inv_J33*ddz*dt;
  *ddq4_ref = inv_J41*ddx*dt + inv_J42*ddy*dt + inv_J43*ddz*dt;
  *ddq5_ref = inv_J51*ddx*dt + inv_J52*ddy*dt + inv_J53*ddz*dt;
  *ddq6_ref = inv_J61*ddx*dt + inv_J62*ddy*dt + inv_J63*ddz*dt;
}

void trajectory_line(float t)
{
  if(t < 0.02)
  { 
    x_init = x;
    y_init = y;
    z_init = z;
    
    if(linemode == 1)
    {
      linemode = 0;
    }
    else
    {
      linemode = 1;
    }
     
    if(linemode==0)
    {
      x_cmd = x + 0.1;
      y_cmd = y + 0.1; 
      z_cmd = z + 0.1;
    }
    else
    {
      x_cmd = x - 0.1;
      y_cmd = y - 0.1;
      z_cmd = z - 0.1;
    }
  }
  
  x_d = (x_cmd-x_init)*t/waktutraj + x_init;
  y_d = (y_cmd-y_init)*t/waktutraj + y_init;
  z_d = (z_cmd-z_init)*t/waktutraj + z_init;
}
