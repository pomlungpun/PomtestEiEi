// ==========================================
// 1. ฟังก์ชันแสดงค่าเซนเซอร์แสงออกจอ
// ==========================================
void LightSensors() {
  oled.clear();
  oled.textSize(1);
  
  while (!SW_OK()) { 
    oled.text(0, 0, "--- SENSOR TEST ---");
    oled.text(2, 0, "(PA0): %d   ", analogRead(PA0));
    oled.text(3, 0, "(PA1): %d   ", analogRead(PA1));
    oled.text(5, 0, "(PA2): %d   ", analogRead(PA2));
    oled.text(6, 0, "(PA3): %d   ", analogRead(PA3));
    oled.show();
    
    delayHold(50); 
  }
}

int ReadSensor(){
 int REF = 700;
 if(analog(0)< REF) senFL = 1; else senFL = 0;
 if(analog(1)< REF) senFR = 1; else senFR = 0;
 if(analog(2)< REF) senBL = 1; else senBL = 0;
 if(analog(3)< REF) senBR = 1; else senBR = 0;
 return 0;
}

// ==========================================
// 2. ฟังก์ชันเช็คหน้า
// ==========================================
void setFront(int ref_value, int speed) {
  while (true) {
    ReadSensor();
    if (senFL || senFR) {
      break; 
    } else {
      motor(1, speed); motor(2, speed); motor(3, speed); motor(4, speed);
    }
    holdExtMotors(); // ⭐️
  }
  
  while(true){
    ReadSensor();
    if (senFL && senFR) {
      break; 
    } else if(senFL && !senFR){
      ReadSensor();
      while(true){
        ReadSensor();
        if (senFR) break;
        else { motor(1, 0); motor(2, 0); motor(3, 75); motor(4, 75); } 
        holdExtMotors(); // ⭐️
      }
      break; 
    } else if(!senFL && senFR){
      ReadSensor();
      while(true){
        ReadSensor();
        if (senFL) break;
        else { motor(1, 75); motor(2, 75); motor(3, 0); motor(4, 0); } 
        holdExtMotors(); // ⭐️
      }
      break; 
    }
    holdExtMotors(); // ⭐️
  }
  AO(); 
  delayHold(100); 
}

// ==========================================
// 3. ฟังก์ชันเช็คหลัง
// ==========================================
void setBack(int ref_value, int speed) {
  while (true) {
    ReadSensor();
    if (senBL || senBR) {
      break; 
    } else {
      motor(1, -speed); motor(2, -speed); motor(3, -speed); motor(4, -speed);
    }
    holdExtMotors(); // ⭐️
  }
  
  while(true){
    ReadSensor();
    if (senBL && senBR) {
      break; 
    } else if(senBL && !senBR){
      ReadSensor();
      while(true){
        ReadSensor();
        if (senBR) break;
        else { motor(1, 0); motor(2, 0); motor(3, -75); motor(4, -75); } 
        holdExtMotors(); // ⭐️
      }
      break; 
    } else if(!senBL && senBR){
      ReadSensor();
      while(true){
        ReadSensor();
        if (senBL) break;
        else { motor(1, -75); motor(2, -75); motor(3, 0); motor(4, 0); } 
        holdExtMotors(); // ⭐️
      }
      break; 
    }
    holdExtMotors(); // ⭐️
  }
  AO(); 
  delayHold(100); 
}