// [Arduino Uno: Motor Control + Encoder Feedback]
// 핀 번호는 실제 배선에 맞게 반드시 확인하고 수정하세요!

const int ENC_L_A = 2;  // 왼쪽 엔코더 A (인터럽트 0)
const int ENC_L_B = 4;  // 왼쪽 엔코더 B 방향판별
const int ENC_R_A = 3;  // 오른쪽 엔코더 A (인터럽트 1)
const int ENC_R_B = 11; // 오른쪽 엔코더 B 방향판별

// L298N 모터 드라이버 핀
const int ENA = 5;  // 왼쪽 모터 PWM
const int IN1 = 6;
const int IN2 = 7;
const int IN3 = 8;
const int IN4 = 9;
const int ENB = 10; // 오른쪽 모터 PWM

// 속도 설정 (0~255)
int moveSpeed = 150; 
int turnSpeed = 130; 

volatile long left_ticks = 0;
volatile long right_ticks = 0;
unsigned long last_time = 0;

void setup() {
  Serial.begin(115200); 

  pinMode(ENC_L_A, INPUT_PULLUP); pinMode(ENC_L_B, INPUT_PULLUP);
  pinMode(ENC_R_A, INPUT_PULLUP); pinMode(ENC_R_B, INPUT_PULLUP);
  
  // 인터럽트 설정
  attachInterrupt(digitalPinToInterrupt(ENC_L_A), doEncoderL, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_R_A), doEncoderR, RISING);

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT); pinMode(ENB, OUTPUT);
  
  stopMotor();
}

void loop() {
  // 1. PC(ROS 2) 명령 수신
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    switch (cmd) {
      case 'w': forward(); break;
      case 's': backward(); break;
      case 'a': turnLeft(); break;
      case 'd': turnRight(); break;
      case 'x': stopMotor(); break;
    }
  }

  // 2. 엔코더 데이터 PC로 전송 (20Hz 주기)
  if (millis() - last_time > 50) {
    Serial.print(left_ticks);
    Serial.print(",");
    Serial.println(right_ticks);
    last_time = millis();
  }
}

// --- 인터럽트 및 모터 제어 함수 ---
void doEncoderL() { if (digitalRead(ENC_L_B) == LOW) left_ticks++; else left_ticks--; }
void doEncoderR() { if (digitalRead(ENC_R_B) == LOW) right_ticks++; else right_ticks--; }

void forward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); analogWrite(ENA, moveSpeed);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); analogWrite(ENB, moveSpeed);
}
void backward() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); analogWrite(ENA, moveSpeed);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); analogWrite(ENB, moveSpeed);
}
void turnLeft() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); analogWrite(ENA, turnSpeed);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); analogWrite(ENB, turnSpeed);
}
void turnRight() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); analogWrite(ENA, turnSpeed);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); analogWrite(ENB, turnSpeed);
}
void stopMotor() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW); analogWrite(ENA, 0);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); analogWrite(ENB, 0);
}
