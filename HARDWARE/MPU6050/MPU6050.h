#ifndef __MPU6050_H
#define __MPU6050_H

#include <math.h>

void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data);
uint8_t MPU6050_ReadReg(uint8_t RegAddress);

void MPU6050_Init(void);
uint8_t MPU6050_GetID(void);
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ, 
						int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);

// 新增：获取转换后的数据（单位：g 和 °/s）
void MPU6050_GetConvertedData(float *AccX_g, float *AccY_g, float *AccZ_g,
                               float *GyroX_dps, float *GyroY_dps, float *GyroZ_dps);

// 新增：获取姿态角（单位：度）
void MPU6050_GetAngles(float *Pitch, float *Roll);

extern float AccX_g, AccY_g, AccZ_g;      // 加速度（单位：g）
extern float GyroX_dps, GyroY_dps, GyroZ_dps;  // 角速度（单位：°/s）
extern float Pitch, Roll;   // 姿态角（单位：度）

#endif
