# Motion authority held in the driver, independent of the robot mode.
uint8 NONE = 0
uint8 MOVE = 1
uint8 JOG = 2
uint8 SERVO_J = 3

# True when type is not NONE.
bool occupied
uint8 type
