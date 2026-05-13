#ifndef __PCA_H
#define __PCA_H	
#include "stm32f10x.h"

// 如果不存在这些宏定义，添加它们
//#ifndef PBout
//#define PBout(n)    (*((volatile unsigned long *)(((unsigned long)GPIOB + 0x0c) | ((n) << 2))))
//#endif

//#ifndef PBin
//#define PBin(n)     (*((volatile unsigned long *)(((unsigned long)GPIOB + 0x08) | ((n) << 2))))
//#endif

//-------------------------------IIC-------------------------
//IO操作函数	 
#define IIC_SCL_PIN    GPIO_Pin_6
#define IIC_SDA_PIN    GPIO_Pin_7
#define IIC_SCL_PORT   GPIOB
#define IIC_SDA_PORT   GPIOB

#define SDA_IN()  {GPIOB->CRL&=0X0FFFFFFF;GPIOB->CRL|=(u32)8<<28;}
#define SDA_OUT() {GPIOB->CRL&=0X0FFFFFFF;GPIOB->CRL|=(u32)3<<28;}

//IO操作	 
#define IIC_SCL    PBout(6) //SCL
#define IIC_SDA    PBout(7) //SDA	 
#define READ_SDA   PBin(7)  //输入SDA 

// 替换宏定义为函数调用
#define SCL_H GPIO_SetBits(IIC_SCL_PORT, IIC_SCL_PIN)
#define SCL_L GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN)

#define SDA_H GPIO_SetBits(IIC_SDA_PORT, IIC_SDA_PIN)
#define SDA_L GPIO_ResetBits(IIC_SDA_PORT, IIC_SDA_PIN)

#define SDA_READ GPIO_ReadInputDataBit(IIC_SDA_PORT, IIC_SDA_PIN)

//IIC操作函数
void IIC_Init(void);                //初始化IIC的IO口				 
void IIC_Start(void);				//发送IIC开始信号
void IIC_Stop(void);	  			//发送IIC停止信号
void IIC_Send_Byte(u8 txd);			//IIC发送一个字节
u8 IIC_Read_Byte(unsigned char ack); //IIC读取一个字节
u8 IIC_Wait_Ack(void); 				//IIC等待ACK信号
void IIC_Ack(void);					//IIC发送ACK信号
void IIC_NAck(void);				//IIC不发送ACK信号

void IIC_Write_One_Byte(u8 daddr,u8 addr,u8 data);
u8 IIC_Read_One_Byte(u8 daddr,u8 addr);	  

//---------------------------------PCA9685--------------
#define lu_adr1 0x00

void LU9685_Init(void);

void LU9685_write20(void);
extern u8 data_20[20];

void LU9685_reset(void);
void LU9685_setpwm(u8 num, u8 off);


#endif
