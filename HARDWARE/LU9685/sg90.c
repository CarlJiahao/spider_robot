#include "pca9685.h"
#include "sg90.h"
#include "math.h"
 

void SG90_Init() {
	LU9685_Init();
}
 
void SG90_SetAngle_180(u8 id, u8 angle) {
	// LU9685_setpwm(id,(u32)(4095*((angle/180.0)*2.0+0.5)/20.0));
	LU9685_setpwm(id,angle);
}

void SG90_SetAngle_270(u8 id, u8 angle) {
	LU9685_setpwm(id,(u32)(4095*((angle/270.0)*2.0+0.5)/20.0));
}

