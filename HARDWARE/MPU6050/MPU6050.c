#include "stm32f10x.h"                  // Device header
#include "MPU6050_Reg.h"
#include <math.h>

#define MPU6050_ADDRESS		0xD0          //设备地址

float AccX_g, AccY_g, AccZ_g;      // 加速度（单位：g）
float GyroX_dps, GyroY_dps, GyroZ_dps;  // 角速度（单位：°/s）
float Pitch = 0.0f, Roll = 0.0f;   // 姿态角（单位：度）

// 灵敏度定义（根据寄存器配置）
// 加速度计：±16g -> 2048 LSB/g
#define ACCEL_SENSITIVITY  2048.0f
// 陀螺仪：±2000°/s -> 16.4 LSB/(°/s)
#define GYRO_SENSITIVITY   16.4f

// 互补滤波参数
#define ALPHA              0.85f        // 滤波系数（0.95~0.98）
#define DT                 0.01f        // 采样时间间隔（秒），根据实际测量调整

// 静态变量用于互补滤波
static float g_Pitch = 0.0f;
static float g_Roll = 0.0f;

void MPU6050_WaitEvent(I2C_TypeDef* I2Cx, uint32_t I2C_EVENT)//等待操作完成函数
{
	uint32_t Timeout;
	Timeout = 10000;
	while (I2C_CheckEvent(I2Cx, I2C_EVENT) != SUCCESS)
	{
		Timeout --;
		if (Timeout == 0)
		{
			break;
		}
	}
}

void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)//指定地址写寄存器
{
	I2C_GenerateSTART(I2C2, ENABLE);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT);//根据事件是否发生来进行死循环等待
	
	I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Transmitter);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);
	
	I2C_SendData(I2C2, RegAddress);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_TRANSMITTING);
	
	I2C_SendData(I2C2, Data);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_TRANSMITTED);
	
	I2C_GenerateSTOP(I2C2, ENABLE);
}

uint8_t MPU6050_ReadReg(uint8_t RegAddress)//指定地址读寄存器
{
	uint8_t Data;
	
	I2C_GenerateSTART(I2C2, ENABLE);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT);
	
	I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Transmitter);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);
	
	I2C_SendData(I2C2, RegAddress);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_TRANSMITTED);
	
	I2C_GenerateSTART(I2C2, ENABLE);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT);
	
	I2C_Send7bitAddress(I2C2, MPU6050_ADDRESS, I2C_Direction_Receiver);
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_RECEIVER_MODE_SELECTED);
	
	I2C_AcknowledgeConfig(I2C2, DISABLE);
	I2C_GenerateSTOP(I2C2, ENABLE);
	
	MPU6050_WaitEvent(I2C2, I2C_EVENT_MASTER_BYTE_RECEIVED);
	Data = I2C_ReceiveData(I2C2);
	
	I2C_AcknowledgeConfig(I2C2, ENABLE);
	
	return Data;
}

void MPU6050_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;//配置GPIO
	I2C_InitTypeDef I2C_InitStructure;
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2, ENABLE);//开启时钟
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;//复用开漏输出
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;//I2C2对应的引脚PB10 PB11
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;//I2C模式
	I2C_InitStructure.I2C_ClockSpeed = 50000;//时钟速度
	I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;//SCL时钟占空比
	I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;//应答位配置
	I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;//响应7位地址
	I2C_InitStructure.I2C_OwnAddress1 = 0x00;//自身地址
	I2C_Init(I2C2, &I2C_InitStructure);
	
	I2C_Cmd(I2C2, ENABLE);//I2C2使能
	
	MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);//寄存器应用
	MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);
	MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x09);
	MPU6050_WriteReg(MPU6050_CONFIG, 0x06);
	MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x18);
	MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x18);
}

uint8_t MPU6050_GetID(void)
{
	return MPU6050_ReadReg(MPU6050_WHO_AM_I);
}

void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ, 
						int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
	uint8_t DataH, DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_XOUT_L);
	*AccX = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_ACCEL_YOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_YOUT_L);
	*AccY = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_ACCEL_ZOUT_L);
	*AccZ = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_GYRO_XOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_GYRO_XOUT_L);
	*GyroX = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_GYRO_YOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_GYRO_YOUT_L);
	*GyroY = (DataH << 8) | DataL;
	
	DataH = MPU6050_ReadReg(MPU6050_GYRO_ZOUT_H);
	DataL = MPU6050_ReadReg(MPU6050_GYRO_ZOUT_L);
	*GyroZ = (DataH << 8) | DataL;
}

/**
  * @brief  获取转换后的数据（单位：g 和 °/s）
  * @param  AccX_g: X轴加速度（单位：g）
  * @param  AccY_g: Y轴加速度（单位：g）
  * @param  AccZ_g: Z轴加速度（单位：g）
  * @param  GyroX_dps: X轴角速度（单位：°/s）
  * @param  GyroY_dps: Y轴角速度（单位：°/s）
  * @param  GyroZ_dps: Z轴角速度（单位：°/s）
  * @retval 无
  */
void MPU6050_GetConvertedData(float *AccX_g, float *AccY_g, float *AccZ_g,
                               float *GyroX_dps, float *GyroY_dps, float *GyroZ_dps)
{
	int16_t AccX, AccY, AccZ, GyroX, GyroY, GyroZ;
	
	// 读取原始数据
	MPU6050_GetData(&AccX, &AccY, &AccZ, &GyroX, &GyroY, &GyroZ);
	
	// 转换为物理单位
	*AccX_g = (float)AccX / ACCEL_SENSITIVITY;
	*AccY_g = (float)AccY / ACCEL_SENSITIVITY;
	*AccZ_g = (float)AccZ / ACCEL_SENSITIVITY;
	
	*GyroX_dps = (float)GyroX / GYRO_SENSITIVITY;
	*GyroY_dps = (float)GyroY / GYRO_SENSITIVITY;
	*GyroZ_dps = (float)GyroZ / GYRO_SENSITIVITY;
}

/**
  * @brief  通过互补滤波计算姿态角（俯仰角Pitch和横滚角Roll）
  * @param  Pitch: 俯仰角（单位：度，范围：-180~+180）
  * @param  Roll: 横滚角（单位：度，范围：-180~+180）
  * @retval 无
  * @note   互补滤波融合加速度计和陀螺仪数据
  *         加速度计：长期稳定但噪声大、动态响应差
  *         陀螺仪：短期精确但有漂移
  */
void MPU6050_GetAngles(float *Pitch, float *Roll)
{
	float AccX_g, AccY_g, AccZ_g;
	float GyroX_dps, GyroY_dps, GyroZ_dps;
	float AccPitch, AccRoll;
	float GyroPitchRate, GyroRollRate;
	
	// 获取转换后的数据
	MPU6050_GetConvertedData(&AccX_g, &AccY_g, &AccZ_g, 
	                         &GyroX_dps, &GyroY_dps, &GyroZ_dps);
	
	// 从加速度计计算姿态角（弧度转角度）
	// Pitch: 绕Y轴旋转，使用X和Z轴加速度
	AccPitch = atan2(AccX_g, AccZ_g) * 180.0f / 3.14159265f;
	// Roll: 绕X轴旋转，使用Y和Z轴加速度
	AccRoll = atan2(AccY_g, AccZ_g) * 180.0f / 3.14159265f;
	
	// 从陀螺仪计算角速度（°/s）
	GyroPitchRate = GyroY_dps;  // Pitch对应Y轴陀螺仪
	GyroRollRate = GyroX_dps;   // Roll对应X轴陀螺仪
	
	// 互补滤波公式：
	// Angle = α * (Angle + Gyro * dt) + (1 - α) * Acc
	g_Pitch = ALPHA * (g_Pitch + GyroPitchRate * DT) + (1.0f - ALPHA) * AccPitch;
	g_Roll = ALPHA * (g_Roll + GyroRollRate * DT) + (1.0f - ALPHA) * AccRoll;
	
	// 通过指针返回结果
	*Pitch = g_Pitch;
	*Roll = g_Roll;
}
