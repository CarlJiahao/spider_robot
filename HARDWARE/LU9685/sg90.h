#ifndef _SG90_H
#define _SG90_H
 
#include "pca9685.h"
 
void SG90_Init(void);
void SG90_SetAngle_180(u8 id,u8 angle);
void SG90_SetAngle_270(u8 id,u8 angle);


#endif
