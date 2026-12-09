void ALLkeep(){
   KeepALL();
   delayHold(100);
   runMotorExt1234_Pos(0, 0, 0, 100); // 
   delayHold(100);
  runMotorExt1234_Pos(0, 0, 300, 100); // 
    delayHold(100);
 runMotorExt1234_Pos(0, 0, 300, 2); // 
 target_ext1 = 0; target_ext2 = 0; target_ext3 = 300; target_ext4 = 2;
 delayHold(100);
  DownALL();
   runMotorExt1234_Pos(0, 0, 300, 5); // 

}
void SlideL(){
    KeepR();
   driveStraightIMU(25, 400); delayHold(100);

  delayHold(100);
  runMotorExt1234_Pos(0, 0, 300, 0); // 
  delayHold(100);
   driveStraightIMU(-40, 400); delayHold(100);
     DownALL();
       delayHold(100);
      driveStraightIMU(40, 400); delayHold(100);
    KeepALL();

}