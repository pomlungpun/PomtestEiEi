#include <POP32.h>
#include <Wire.h>
#include <Adafruit_ICM20X.h>
#include <Adafruit_ICM20948.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_MotorShield.h> 

#define HOMEL 106
#define HOMER 57

#define KEEPL 6
#define KEEPR 145
// ==========================================
// ออบเจกต์เซนเซอร์และไดรเวอร์มอเตอร์   
// ==========================================
Adafruit_ICM20948 icm;
Adafruit_MotorShield AFMS = Adafruit_MotorShield(); 

Adafruit_DCMotor *motorExt1 = AFMS.getMotor(1);
Adafruit_DCMotor *motorExt2 = AFMS.getMotor(2);
Adafruit_DCMotor *motorExt3 = AFMS.getMotor(3);
Adafruit_DCMotor *motorExt4 = AFMS.getMotor(4);

// ==========================================
// ⭐️ ตัวแปรจำตำแหน่งเป้าหมายของ Motor Ext (Memory)
// ==========================================
long target_ext1 = 0;
long target_ext2 = 0;
long target_ext3 = 0;
long target_ext4 = 0;

// ==========================================
// 1. ตัวแปร Encoder (ชุดเก่าสำหรับล้อวิ่ง - ใช้แค่ Motor 1)
// ==========================================
volatile long enc1_count = 0;
const int enc1_pinA = PA5;
const int enc1_pinB = PA4;

// ==========================================
// 2. ตัวแปร Encoder ชุด Motor Ext (1-4)
// ==========================================
volatile long EXen1_count = 0; 
volatile long EXen2_count = 0; 
volatile long EXen3_count = 0; 
volatile long EXen4_count = 0; 

const int EXen3_pinA = PA6;
const int EXen3_pinB = PA7;

const int EXen2_pinA = NULL;
const int EXen2_pinB = NULL;

const int EXen4_pinA = PB10;
const int EXen4_pinB = PB3;

const int EXen1_pinA = NULL;
const int EXen1_pinB = NULL;

// const int EXen4_pinA = PC14;
// const int EXen4_pinB = PC15;

// ==========================================
// 3. ตัวแปร IMU & PID
// ==========================================
float current_yaw = 0.0;      
float gyro_z_offset = 0.0;    
unsigned long last_time = 0;

float acc_x = 0;
float acc_y = 0;
float gyro_z_deg = 0;

float Kp_imu = 2.0; 
float Kd_imu = 1.0; 
float Kp_turn = 2.2; 
float Kd_turn = 5.0; 

bool senFL;
bool senFR;
bool senBL;
bool senBR;

// ==========================================
// 4. ฟังก์ชันนับค่า Encoder
// ==========================================
void countEncoder1() {
  if (digitalRead(enc1_pinA) == digitalRead(enc1_pinB)) enc1_count++; else enc1_count--;
}
void countEXen1() {
  if (digitalRead(EXen1_pinA) == digitalRead(EXen1_pinB)) EXen1_count++; else EXen1_count--;
}
void countEXen2() {
  if (digitalRead(EXen2_pinA) == digitalRead(EXen2_pinB)) EXen2_count++; else EXen2_count--;
}
void countEXen3() {
  if (digitalRead(EXen3_pinA) == digitalRead(EXen3_pinB)) EXen3_count++; else EXen3_count--;
}
void countEXen4() {
  if (digitalRead(EXen4_pinA) == digitalRead(EXen4_pinB)) EXen4_count++; else EXen4_count--;
}

// ==========================================
// 5. ฟังก์ชันควบคุมมอเตอร์ตัวใหม่ (I2C)
// ==========================================
void motorExt(int ch, int speed) {
  if (speed > 100) speed = 100;
  if (speed < -100) speed = -100;
  
  int mapped_speed = map(abs(speed), 0, 100, 0, 255);
  uint8_t dir = (speed > 0) ? FORWARD : (speed < 0) ? BACKWARD : RELEASE;
  
  Adafruit_DCMotor *m;
  if (ch == 1) m = motorExt1;
  else if (ch == 2) m = motorExt2;
  else if (ch == 3) m = motorExt3;
  else if (ch == 4) m = motorExt4;
  else return;

  m->setSpeed(mapped_speed);
  m->run(dir);
}

void aoExt() {
  motorExt(1, 0); motorExt(2, 0); motorExt(3, 0); motorExt(4, 0);
}

// ==========================================
// ⭐️ ฟังก์ชันหน่วงเวลาแบบใหม่ (รอไป เลี้ยงมอเตอร์ไป)
// ==========================================
void delayHold(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    holdExtMotors(); 
  }
}

// ==========================================
// การตั้งค่าเริ่มต้น (Setup)
// ==========================================
void setup() {
  oled.clear();
  oled.mode(2);
  oled.textSize(1);
  
  // ตั้งค่า Encoder ชุดล้อวิ่ง
  pinMode(enc1_pinA, INPUT_PULLUP); pinMode(enc1_pinB, INPUT_PULLUP);
  
  // ตั้งค่า Encoder ชุด Motor Ext (1-4)
  pinMode(EXen1_pinA, INPUT_PULLUP); pinMode(EXen1_pinB, INPUT_PULLUP);
  pinMode(EXen2_pinA, INPUT_PULLUP); pinMode(EXen2_pinB, INPUT_PULLUP);
  pinMode(EXen3_pinA, INPUT_PULLUP); pinMode(EXen3_pinB, INPUT_PULLUP);
  pinMode(EXen4_pinA, INPUT_PULLUP); pinMode(EXen4_pinB, INPUT_PULLUP);
  
  attachInterrupt(digitalPinToInterrupt(enc1_pinA), countEncoder1, RISING);
  attachInterrupt(digitalPinToInterrupt(EXen1_pinA), countEXen1, RISING);
  attachInterrupt(digitalPinToInterrupt(EXen2_pinA), countEXen2, RISING);
  attachInterrupt(digitalPinToInterrupt(EXen3_pinA), countEXen3, RISING);
  attachInterrupt(digitalPinToInterrupt(EXen4_pinA), countEXen4, RISING);
  
  // เริ่มต้น I2C Motor Shield
   oled.text(0, 0, "Init Motor Shield..."); oled.show();
  if (!AFMS.begin()) {
    oled.text(2, 0, "Motor Shield Not Found!");
    oled.show();
    while (1) { delayHold(500); }
  }
  
   servo(5,126);
    servo(6,20);

    delay(1000);
    servo(5,HOMEL);
    servo(6,HOMER);
   oled.textSize(2);

   //maX Z = 0 - 193 
  //maX y = 0 - 165*2 
    waitSW_OK();
      setupIMU();
   waitSW_OK();
     SlideL();
    //  runMotorExt1234_Pos(0, 0, 164, 50);
//    while(true){
//     int angle = map (knob(),0,4000,0,146);
//      servo(5,HOMEL - angle);
//     servo(6,HOMER + angle);

// oled.text(0,0,"Knob value");
//   oled.textSize(3);
//   oled.text(1,2,"%d    ",angle);
//   oled.show();
//    }


  
   

  
  
// // //   // ======== ตัวอย่างการวิ่งและสั่งงานกลไก ========
  // driveStraightIMU(70, 300); delayHold(50);
  // TurnRight(90, 500); delayHold(100);
  // driveStraightIMU(70, 280); delayHold(50);
    
  // TurnLeft(90, 500); delayHold(100);
  // driveStraightIMU(70, 270); delayHold(50);
  // TurnRight(90, 500); delayHold(100);

//   driveStraightIMU(70, 375); delayHold(100);
//   TurnLeft(90, 500); delayHold(100);
//   setBack(300, 25); delayHold(100);
// //////////////////////////////////////////////222
//   driveStraightIMU(70, 320); delayHold(100);
//   TurnLeft(110, 500); delayHold(100);
//   setBack(700, 30);delayHold(100);

//   driveStraightIMU(50, 150); delayHold(100);
//   setBack(700, 30);delayHold(100);
//   driveStraightIMU(40, 50); delayHold(100);
//   runMotorExt1234_Pos(110, 0, 0, 0);
  
//   // เปลี่ยนความจำแล้วให้วิ่งไปพร้อมกัน
//   target_ext3 = 110;
//   driveStraightIMU(50, 55); delayHold(100);
  
//   runMotorExt1234_Pos(110, 0, 110, 0);
//    driveStraightIMU(-50, 25);delayHold(100);
//   runMotorExt1234_Pos(110, 90, 110, 90);
//   runMotorExt13_Pos(10, 10);
//   runMotorExt24_Pos(65, 65);
// target_ext1 = 10; target_ext2 = 65; target_ext3 = 10; target_ext4 = 65;
// driveStraightIMU(-50, 10);delayHold(100);
//   TurnLeft(100, 1000); delayHold(100);
//   setBack(400, 50);delayHold(100);
//   driveStraightIMU(40, 50); delayHold(100);
//   setBack(400, 50);delayHold(100);
//   // ปรับกลไกพร้อมวิ่ง
//   target_ext1 = 10; target_ext2 = 65; target_ext3 = 10; target_ext4 = 65;
//   driveStraightIMU(70, 430); delayHold(100);
//   TurnRight(90, 800); delayHold(100);
//   driveStraightIMU(70, 340); delayHold(100);

  
// setFront(400, 50);delayHold(100);
//   driveStraightIMU(-40, 100); delayHold(100);

//   TurnLeft(90, 500); delayHold(100);


//   driveStraightIMU(70, 340); delayHold(50);
//   TurnRight(90, 600); delayHold(100);
//   driveStraightIMU(70, 300); delayHold(50);
//   TurnRight(90, 600); delayHold(100);

// ////////////////////////////////ตรงยาวววววว
//    driveStraightIMU(70, 320); 
//     setFront(1000, 45);delayHold(100);

//      driveStraightIMU(-50, 100);delayHold(100);
// TurnLeft(90, 800); delayHold(100);

// setFront(600, 50);delayHold(100);
//  driveStraightIMU(-35, 50);delayHold(100);
// setFront(600, 50);delayHold(100);
//      driveStraightIMU(-50, 295);delayHold(100);
//      TurnRight(67, 600); delayHold(100);

//      setBack(400, 50);delayHold(100);
//   driveStraightIMU(40, 80); delayHold(100);
//   setBack(400, 30);delayHold(100);
//   driveStraightIMU(40, 70); delayHold(100);
//   runMotorExt24_Pos(90, 90);
//  runMotorExt13_Pos(110, 10);
//  runMotorExt24_Pos(50, 90);
//  runMotorExt13_Pos(7, 7);
//  target_ext1 = 5; target_ext2 = 50; target_ext3 = 5; target_ext4 = 90;

// driveStraightIMU(40, 50); delayHold(100);
//  runMotorExt13_Pos(5, 110);
//   runMotorExt24_Pos(50, 25);
//    runMotorExt13_Pos(5, 5);


  //  motorExt(3, 50);
  //  motorExt(4, 50);
  //  delay(1000);
  
// AO();
 aoExt(); // สั่งหยุดเมื่อจบการทำงานทั้งหมด



}

void loop() {
 if(SW_OK()){
  
 }

//     //  servo(5,146);
//     // servo(6,0);
// }
//   if(SW_A()){
//   DownALL();
//     //  servo(5,146);
//     // servo(6,0);
// }

  // runMotorExt1234_Pos(180,50,180,50);
// testEncoder();
}


void KeepALL(){
  int i = 0;
int stbL = HOMEL ; 
int stbR = HOMER ; 
bool StateL = 0;
bool StateR = 0;
while(true){
  if(StateL == 1 && StateR  == 1)break ; 
  
  if(stbL != KEEPL){ 
    servo(5,HOMEL - i);
    stbL = HOMEL - i;
    }
  else {
    servo(5,KEEPL);
    StateL = 1;
  }

//////////////////////////////////////////////////////
   if(stbR != KEEPR){ 
      servo(6,HOMER + i);
      stbR = HOMER + i;
    }
  else {
    servo(6,KEEPR);
    StateR = 1;
    }
   
    i += 1 ;
    delayHold(5);
}
}
void KeepL(){
  int i = 0;
int stbL = HOMEL ;  
bool StateL = 0;
while(true){
  if(StateL == 1 )break ; 
  
  if(stbL != KEEPL){ 
    servo(5,HOMEL - i);
    stbL = HOMEL - i;
    }
  else {
    servo(5,KEEPL);
    StateL = 1;
  }
   
    i += 1 ;
    delayHold(5);
}
}
void KeepR(){
  int i = 0;
int stbR = HOMER ; 
bool StateR = 0;
while(true){
  if( StateR  == 1)break ; 
 
   if(stbR != KEEPR){ 
      servo(6,HOMER + i);
      stbR = HOMER + i;
    }
  else {
    servo(6,KEEPR);
    StateR = 1;
    }
   
    i += 1 ;
    delayHold(5);
}
}


void DownALL(){
  int i = 0;
int stbL = KEEPL ; 
int stbR = KEEPR ; 
bool StateL = 0;
bool StateR = 0;
while(true){
   if(StateL == 1 && StateR  == 1)break ; 


  if(stbL != HOMEL){ 
    servo(5,KEEPL + i);
    stbL = KEEPL + i;
    
    }
  else {
    servo(5,HOMEL);
    StateL = 1;
    }
/////////////////////////////////
   if(stbR != HOMER){ 
      servo(6,KEEPR - i);
      stbR = KEEPR - i;
    }
  else {
    servo(6,HOMER);
     StateR = 1;
    }
   
    i += 1 ;
   delayHold(5);
}


}


