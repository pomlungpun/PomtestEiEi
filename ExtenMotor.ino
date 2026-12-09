// ==========================================
// ⭐️ ฟังก์ชันหัวใจหลัก: คอยดึงมอเตอร์ให้กลับมาจุดที่จำไว้ตลอดเวลา
// ==========================================
void holdExtMotors() {
  float Kp_pos = 6.0;
  
  // Motor 1
  long error1 = target_ext1 - (EXen1_count / 10);
  int speed1 = 0;
  if (abs(error1) > 2) { 
    speed1 = error1 * Kp_pos;
    if (speed1 > 100) speed1 = 100; if (speed1 < -100) speed1 = -100;
    if (speed1 > 0 && speed1 < 80) speed1 = 80; if (speed1 < 0 && speed1 > -80) speed1 = -80;
  }
  motorExt(1, speed1);
  
  // Motor 2
  long error2 = target_ext2 - (EXen2_count / 10);
  int speed2 = 0;
  if (abs(error2) > 2) { 
    speed2 = error2 * Kp_pos;
    if (speed2 > 100) speed2 = 100; if (speed2 < -100) speed2 = -100;
    if (speed2 > 0 && speed2 < 80) speed2 = 80; if (speed2 < 0 && speed2 > -80) speed2 = -80;
  }
  motorExt(2, speed2);
  
  // Motor 3
  long error3 = target_ext3 - (EXen3_count / 10);
  int speed3 = 0;
  if (abs(error3) > 2) { 
    speed3 = error3 * Kp_pos;
    if (speed3 > 100) speed3 = 100; if (speed3 < -100) speed3 = -100;
    if (speed3 > 0 && speed3 < 80) speed3 = 80; if (speed3 < 0 && speed3 > -80) speed3 = -80;
  }
  motorExt(3, speed3);
  
  // Motor 4
  long error4 = target_ext4 - (EXen4_count / 10);
  int speed4 = 0;
  if (abs(error4) > 2) { 
    speed4 = error4 * Kp_pos;
    if (speed4 > 100) speed4 = 100; if (speed4 < -100) speed4 = -100;
    if (speed4 > 0 && speed4 < 80) speed4 = 80; if (speed4 < 0 && speed4 > -80) speed4 = -80;
  }
  motorExt(4, speed4);
}

// ==========================================
// ฟังก์ชันสั่งมอเตอร์ (ปรับใหม่: เปลี่ยนความจำ แล้วรอให้ไปถึง)
// ==========================================
void runMotorExt1_Pos(long target_pos) {
  target_ext1 = target_pos; 
  while (true) {
    holdExtMotors(); 
    if (abs(target_ext1 - (EXen1_count/10)) <= 8) break; 
  }
}

void runMotorExt2_Pos(long target_pos) {
  target_ext2 = target_pos; 
  while (true) {
    holdExtMotors(); 
    if (abs(target_ext2 - (EXen2_count/10)) <= 8) break; 
  }
}

void runMotorExt3_Pos(long target_pos) {
  target_ext3 = target_pos; 
  while (true) {
    holdExtMotors(); 
    if (abs(target_ext3 - (EXen3_count/10)) <= 8) break; 
  }
}

void runMotorExt4_Pos(long target_pos) {
  target_ext4 = target_pos; 
  while (true) {
    holdExtMotors(); 
    if (abs(target_ext4 - (EXen4_count/10)) <= 8) break; 
  }
}

void runMotorExt1234_Pos(long p1, long p2, long p3, long p4) {
  target_ext1 = p1; target_ext2 = p2; target_ext3 = p3; target_ext4 = p4;
  while (true) {
    holdExtMotors();
    bool m1 = abs(target_ext1 - (EXen1_count/10)) <= 5;
    bool m2 = abs(target_ext2 - (EXen2_count/10)) <= 5;
    bool m3 = abs(target_ext3 - (EXen3_count/10)) <= 5;
    bool m4 = abs(target_ext4 - (EXen4_count/10)) <= 5;
    if (m1 && m2 && m3 && m4) break;
  }
}

void runMotorExt13_Pos(long p1, long p3) {
  target_ext1 = p1; target_ext3 = p3;
  while (true) {
    holdExtMotors();
    bool m1 = abs(target_ext1 - (EXen1_count/10)) <= 5;
    bool m3 = abs(target_ext3 - (EXen3_count/10)) <= 5;
    if (m1 && m3) break;
  }
}

void runMotorExt24_Pos(long p2, long p4) {
  target_ext2 = p2; target_ext4 = p4;
  while (true) {
    holdExtMotors();
    bool m2 = abs(target_ext2 - (EXen2_count/10)) <= 5;
    bool m4 = abs(target_ext4 - (EXen4_count/10)) <= 5;
    if (m2 && m4) break;
  }
}