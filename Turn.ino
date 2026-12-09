void TurnRight(float target_degree, unsigned long settle_time_ms) {
  current_yaw = 0.0; 
  float last_error = target_degree; 
  unsigned long start_time = millis();
  
  while ((millis() - start_time) < settle_time_ms) {
    updateIMU(); 
    float error = target_degree - abs(current_yaw);
    float derivative = error - last_error;
    
    float output = (error * Kp_turn) + (derivative * Kd_turn);
    last_error = error;
    
    if (output > 100) output = 100;
    if (output < -100) output = -100;
    
    if (output > 0 && output < 40) output = 40;
    if (output < 0 && output > -40) output = -40;
    
    if (abs(error) <= 0.5) output = 0;
    
    motor(1, output);
    motor(2, output);
    motor(3, -output);
    motor(4, -output);
    
    holdExtMotors(); // ⭐️
  }
  AO(); 
  delayHold(100); 
}

void spinRight(float target_degree, unsigned long settle_time_ms) {
  current_yaw = 0.0; 
  float last_error = target_degree; 
  unsigned long start_time = millis();
  
  while ((millis() - start_time) < settle_time_ms) {
    updateIMU(); 
    float error = target_degree - abs(current_yaw);
    float derivative = error - last_error;
    
    float output = (error * Kp_turn) + (derivative * Kd_turn);
    last_error = error;
    
    if (output > 100) output = 100;
    if (output < -100) output = -100;
    
    if (output > 0 && output < 40) output = 40;
    if (output < 0 && output > -40) output = -40;
    
    if (abs(error) <= 0.5) output = 0;
    
    motor(1, 50);
    motor(2, 50);
    motor(3, -output);
    motor(4, -output);
    
    holdExtMotors(); // ⭐️
  }
  AO(); 
  delayHold(100); 
}

void TurnLeft(float target_degree, unsigned long settle_time_ms) {
  current_yaw = 0.0; 
  float last_error = target_degree; 
  unsigned long start_time = millis();
  
  while ((millis() - start_time) < settle_time_ms) {
    updateIMU(); 
    float error = target_degree - abs(current_yaw);
    float derivative = error - last_error;
    
    float output = (error * Kp_turn) + (derivative * Kd_turn);
    last_error = error;
    
    if (output > 100) output = 100;
    if (output < -100) output = -100;
    
    if (output > 0 && output < 40) output = 40;
    if (output < 0 && output > -40) output = -40;
    
    if (abs(error) <= 0.5) output = 0;
    
    motor(1, -output);
    motor(2, -output);
    motor(3, output);
    motor(4, output);
    
    holdExtMotors(); // ⭐️
  }
  AO();
  delayHold(100); 
}

void spinLeft(float target_degree, unsigned long settle_time_ms) {
  current_yaw = 0.0; 
  float last_error = target_degree; 
  unsigned long start_time = millis();
  
  while ((millis() - start_time) < settle_time_ms) {
    updateIMU(); 
    float error = target_degree - abs(current_yaw);
    float derivative = error - last_error;
    
    float output = (error * Kp_turn) + (derivative * Kd_turn);
    last_error = error;
    
    if (output > 60) output = 60;
    if (output < -60) output = -60;
    
    if (output > 0 && output < 40) output = 40;
    if (output < 0 && output > -40) output = -40;
    
    if (abs(error) <= 0.5) output = 0;
    
    motor(1, -output);
    motor(2, -output);
    motor(3, output);
    motor(4, output);
    
    holdExtMotors(); // ⭐️
  }
  AO(); 
  delayHold(100); 
}