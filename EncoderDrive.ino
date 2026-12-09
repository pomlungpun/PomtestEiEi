// ==========================================
// 7. ฟังก์ชัน IMU
// ==========================================
void setupIMU() {
  oled.text(0, 0, "Initializing IMU..."); oled.show();
  Wire.begin();
  if (!icm.begin_I2C(41)) {
    oled.text(2, 0, "IMU Not Found!    "); oled.show();
    while (1) { delayHold(500); } 
  }
  
  oled.text(2, 0, "IMU OK! Calibrating"); oled.show();
  
  float sum_z = 0;
  for (int i = 0; i < 100; i++) {
    sensors_event_t accel, gyro, mag, temp;
    icm.getEvent(&accel, &gyro, &temp, &mag);
    sum_z += gyro.gyro.z;
    delay(10); 
  }
  gyro_z_offset = sum_z / 100.0;
  last_time = millis();
  oled.clear();
  beep();
}

void updateIMU() {
  sensors_event_t accel, gyro, mag, temp;
  icm.getEvent(&accel, &gyro, &temp, &mag);
  
  unsigned long current_time = millis();
  float dt = (current_time - last_time) / 1000.0;
  last_time = current_time;

  acc_x = accel.acceleration.x;
  acc_y = accel.acceleration.y;
  gyro_z_deg = (gyro.gyro.z - gyro_z_offset) * 57.2958; 
  
  if (abs(gyro_z_deg) > 0.5) {
    current_yaw += gyro_z_deg * dt; 
  }
}

// ==========================================
// 8. โหมดทดสอบ Encoder
// ==========================================
void testEncoder() {
  oled.clear();
  oled.textSize(1); 
  AO();    
  aoExt(); 
  
  while (true) { 
    oled.text(0, 0, "--- ENCODER TEST ---");
    oled.text(2, 0, "M1(PA5): %ld   ", enc1_count); 
    oled.text(3, 0, "EX1(PB11): %ld  ", EXen1_count); 
    oled.text(4, 0, "EX2(PB3): %ld  ", EXen2_count);
    oled.text(5, 0, "EX3(PA6): %ld ", EXen3_count/10);
    oled.text(6, 0, "EX4(PC15): %ld ", EXen4_count/10);
    oled.show();
    
    delay(50); 
    
    if (SW_OK()) {
      enc1_count = 0; 
      EXen1_count = 0; EXen2_count = 0;
      EXen3_count = 0; EXen4_count = 0;
      beep();
      delay(300); 
    }
  }
}

// ==========================================
// วิ่งตรงพร้อมเลี้ยงมอเตอร์
// ==========================================
void driveStraightIMU(int target_speed, long target_distance) {
  enc1_count = 0;
  current_yaw = 0.0;  
  
  float last_error = 0;
  int dir = (target_speed >= 0) ? 1 : -1; 
  int max_speed = abs(target_speed);
  long target_dist_abs = abs(target_distance); 
  
  float Kp_dist = 0.8; 

  while (true) {
    long current_dist = abs(enc1_count);
    long error_dist = target_dist_abs - current_dist;
    
    if (error_dist <= 0) break; 

    int current_base_speed = max_speed;
    
    if (error_dist < 100) {
       current_base_speed = error_dist * Kp_dist;
       if (current_base_speed < 30) current_base_speed = 30; 
    }
    
    if (current_base_speed > max_speed) current_base_speed = max_speed;

    updateIMU(); 
    float error = 0.0 - current_yaw; 
    float derivative = error - last_error;
    
    int adjustment = (error * Kp_imu) + (derivative * Kd_imu);
    last_error = error;
    
    adjustment = adjustment * dir; 
    
    int left_speed = current_base_speed - adjustment;
    int right_speed = current_base_speed + adjustment;
    
    if (left_speed > 100) left_speed = 100;
    if (left_speed < 0) left_speed = 0;
    if (right_speed > 100) right_speed = 100;
    if (right_speed < 0) right_speed = 0;
    
    motor(1, left_speed * dir);
    motor(2, left_speed * dir);
    motor(3, right_speed * dir);
    motor(4, right_speed * dir);

    // ⭐️ เลี้ยงมอเตอร์ระหว่างวิ่ง
    holdExtMotors();
  }
  
  AO();
}