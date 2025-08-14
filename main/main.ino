int S_A = 10; //speed motor a
int M_A1 = 2; //motor a = +
int M_A2 = 3; //motor a = -
int M_B1 = 4; //motor b = -
int M_B2 = 5; //motor b = +
int S_B = 9;  //speed motor b

int R_S = A0; //sensor R
int S_S = A1; //sensor S
int L_S = A2; //sensor L

// motor output settings
void set_motors(int LPWM, int RPWM) {
  if (LPWM == 0) { // left motor stop
    analogWrite(S_B, LPWM);
    digitalWrite(M_B1, LOW);
    digitalWrite(M_B2, LOW);
  }
  if (LPWM > 0) { // left motor forward with pwm
    analogWrite(S_B, LPWM);
    digitalWrite(M_B1, HIGH);
    digitalWrite(M_B2, LOW);
  }
  if (LPWM < 0) { // left motor backward with pwm
    analogWrite(S_B, -LPWM);
    digitalWrite(M_B1, LOW);
    digitalWrite(M_B2, HIGH);
  }

  if (RPWM == 0) { // right motor stop
    analogWrite(S_A, RPWM);
    digitalWrite(M_A1, LOW);
    digitalWrite(M_A2, LOW);
  }
  if (RPWM > 0) { // right motor backward with pwm
    analogWrite(S_A, RPWM);
    digitalWrite(M_A1, LOW);
    digitalWrite(M_A2, HIGH);
  }
  if (RPWM < 0) { // right motor forward with pwm
    analogWrite(S_A, -RPWM);
    digitalWrite(M_A1, HIGH);
    digitalWrite(M_A2, LOW);
  }
}

byte sensor;
// PID VARIABLE
int out_p, out_i, out_d;
int integral, error, last_error, pv;
const unsigned char ti = 100;
int sp = 0, pid_outl, pid_outr;

void input_pv() {
  if ((digitalRead(L_S) == 0) && (digitalRead(S_S) == 1) && (digitalRead(R_S) == 0)) {
    pv = 0;
  } // straight

  if ((digitalRead(L_S) == 1) && (digitalRead(S_S) == 1) && (digitalRead(R_S) == 0)) {
    pv = -7;
  } // correct left
  if ((digitalRead(L_S) == 1) && (digitalRead(S_S) == 0) && (digitalRead(R_S) == 0)) {
    pv = -15;
  } // correct left

  if ((digitalRead(L_S) == 0) && (digitalRead(S_S) == 1) && (digitalRead(R_S) == 1)) {
    pv = 7;
  } // correct right
  if ((digitalRead(L_S) == 0) && (digitalRead(S_S) == 0) && (digitalRead(R_S) == 1)) {
    pv = 15;
  } // correct right
}

// lf pid normal
void runrobot(int set_speed, float kp, float ki, float kd) {
  // kp parameter for (P) proportional (robot's response when turning)
  // ki parameter for (I) integral (robot's acceleration to the center of the line)
  // kd parameter for (D) derivative (dampens oscillation/bouncing when the robot turns)
  // PID formula

  input_pv();

  error = sp - pv; // get the error value

  out_p = (int)error * kp; // calculate P
  out_i = (int)(integral * ki) / ti; // calculate I
  if (error != 0) integral = integral + error; // increase the value of I
  out_d = (int)(error - last_error) * kd; // calculate D with the current error and the previous error
  last_error = error; // get the current error value and use it to calculate D

  pid_outl = (int)set_speed - out_p - out_i - out_d; // sum P I D
  pid_outr = (int)set_speed + out_p + out_i + out_d; // sum P I D

  if (pid_outl > 255) pid_outl = 255; // highest value of PID output
  if (pid_outl < -255) pid_outl = -255; // lowest value of PID output
  if (pid_outr > 255) pid_outr = 255; // highest value of PID output
  if (pid_outr < -255) pid_outr = -255; // lowest value of PID output

  set_motors(pid_outl, pid_outr);
  Serial.print(" PV: ");
  Serial.print(pv);
  Serial.print(" L: ");
  Serial.print(pid_outl);
  Serial.print(" R: ");
  Serial.print(pid_outr);

  Serial.println();
  delay(1);
}

void setup() {
  Serial.begin(9600);
  pinMode(M_B1, OUTPUT);
  pinMode(M_B2, OUTPUT);
  pinMode(M_A1, OUTPUT);
  pinMode(M_A2, OUTPUT);
  pinMode(S_B, OUTPUT);
  pinMode(S_A, OUTPUT);

  pinMode(L_S, INPUT);
  pinMode(S_S, INPUT);
  pinMode(R_S, INPUT);

  Serial.println("READY");
}

void loop() {
  // set speed, kp, ki, kd
  runrobot(150, 10, 0, 30);
}
