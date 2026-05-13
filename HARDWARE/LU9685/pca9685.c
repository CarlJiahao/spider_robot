#include "pca9685.h"
#include "delay.h"
#include "math.h"
#include "sg90.h"

//-------------------------------IIC-------------------------
//初始化IIC
void IIC_Init(void)
{					     
	GPIO_InitTypeDef GPIO_InitStructure;
	RCC_APB2PeriphClockCmd(	RCC_APB2Periph_GPIOB, ENABLE );	//使能GPIOB时钟
	   
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6|GPIO_Pin_7;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP ;   //推挽输出
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	GPIO_SetBits(GPIOB,GPIO_Pin_6|GPIO_Pin_7); 	//PB6,PB7 输出高
}

//IIC延时函数
static void IIC_Delay(void)
{
	delay_us(2);
}

//发送IIC开始信号
void IIC_Start(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	// 配置SDA为输出
	GPIO_InitStructure.GPIO_Pin = IIC_SDA_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(IIC_SDA_PORT, &GPIO_InitStructure);
	
	GPIO_SetBits(IIC_SDA_PORT, IIC_SDA_PIN);	// SDA = 1
	GPIO_SetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 1
	IIC_Delay();
 	
	GPIO_ResetBits(IIC_SDA_PORT, IIC_SDA_PIN);	// SDA = 0  START:when CLK is high,DATA change form high to low 
	IIC_Delay();
	GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 0 钳住I2C总线，准备发送数据 
}	  

//发送IIC停止信号
void IIC_Stop(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	// 配置SDA为输出
	GPIO_InitStructure.GPIO_Pin = IIC_SDA_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(IIC_SDA_PORT, &GPIO_InitStructure);
	
	GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 0
	GPIO_ResetBits(IIC_SDA_PORT, IIC_SDA_PIN);	// SDA = 0 STOP:when CLK is high DATA change form low to high
 	delay_us(2);
	GPIO_SetBits(IIC_SCL_PORT, IIC_SCL_PIN); 	// SCL = 1 
	GPIO_SetBits(IIC_SDA_PORT, IIC_SDA_PIN);	// SDA = 1 发送I2C总线结束信号
	delay_us(20);							   	
}

//等待应答信号
//返回值：1，接收应答失败
//        0，接收应答成功
u8 IIC_Wait_Ack(void)
{
	u8 ucErrTime=0;
	GPIO_InitTypeDef GPIO_InitStructure;
	
	// 配置SDA为输入
	GPIO_InitStructure.GPIO_Pin = IIC_SDA_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;  // 浮空输入
	GPIO_Init(IIC_SDA_PORT, &GPIO_InitStructure);
	
	GPIO_SetBits(IIC_SDA_PORT, IIC_SDA_PIN);	// SDA = 1
	delay_us(2);	   
	
	GPIO_SetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 1
	delay_us(2);	 
	
	while(GPIO_ReadInputDataBit(IIC_SDA_PORT, IIC_SDA_PIN))
	{
		ucErrTime++;
		if(ucErrTime>250)
		{
			IIC_Stop();
			return 1;
		}
	}
	GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 0 时钟输出0 	   
	return 0;  
} 

//产生ACK应答
void IIC_Ack(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 0
	
	// 配置SDA为输出
	GPIO_InitStructure.GPIO_Pin = IIC_SDA_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(IIC_SDA_PORT, &GPIO_InitStructure);
	
	GPIO_ResetBits(IIC_SDA_PORT, IIC_SDA_PIN);	// SDA = 0
	delay_us(2);
	GPIO_SetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 1
	delay_us(2);
	GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 0
}

//无ACK应答		    
void IIC_NAck(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 0
	
	// 配置SDA为输出
	GPIO_InitStructure.GPIO_Pin = IIC_SDA_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(IIC_SDA_PORT, &GPIO_InitStructure);
	
	GPIO_SetBits(IIC_SDA_PORT, IIC_SDA_PIN);	// SDA = 1
	delay_us(2);
	GPIO_SetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 1
	delay_us(2);
	GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 0
}					 				     
//IIC发送一个字节
//返回从机有无应答
//1，有应答
//0，无应答			  
void IIC_Send_Byte(u8 txd)
{                        
    u8 t;   
	GPIO_InitTypeDef GPIO_InitStructure;
	
	// 配置SDA为输出
	GPIO_InitStructure.GPIO_Pin = IIC_SDA_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(IIC_SDA_PORT, &GPIO_InitStructure);
    
	GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 0 开始时钟信号
    for(t=0;t<8;t++)
    {              
        if((txd&0x80)>>7)
			GPIO_SetBits(IIC_SDA_PORT, IIC_SDA_PIN);	// SDA = 1
		else
			GPIO_ResetBits(IIC_SDA_PORT, IIC_SDA_PIN);	// SDA = 0
		
        txd<<=1; 	  
		delay_us(2);   //TEA5767各I2C器件要求的延时都较大
		GPIO_SetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 1
		delay_us(2); 
		GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 0	
		delay_us(2);
    }	 
} 	    

//读取一个字节，ack=1时发送ACK，ack=0时不发送ACK   
u8 IIC_Read_Byte(unsigned char ack)
{
	unsigned char i,receive=0;
	GPIO_InitTypeDef GPIO_InitStructure;
	
	// 配置SDA为输入
	GPIO_InitStructure.GPIO_Pin = IIC_SDA_PIN;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;  // 浮空输入
	GPIO_Init(IIC_SDA_PORT, &GPIO_InitStructure);
	
    for(i=0;i<8;i++ )
	{
        GPIO_ResetBits(IIC_SCL_PORT, IIC_SCL_PIN); 	// SCL = 0
        delay_us(2);
		GPIO_SetBits(IIC_SCL_PORT, IIC_SCL_PIN);	// SCL = 1
        receive<<=1;
        if(GPIO_ReadInputDataBit(IIC_SDA_PORT, IIC_SDA_PIN)) 
			receive++;   
		delay_us(1); 
    }					 
    if (!ack)
        IIC_NAck();//发送nACK
    else
        IIC_Ack(); //发送ACK   
    return receive;
}

//---------------------------------LU9685--------------

//初始化PCA9685，LU9685
void LU9685_Init(void)
{					     
	 IIC_Init();
}

u8 data_20[20];
void LU9685_write20(void)
{ 
	 IIC_Start();
	
	 IIC_Send_Byte(lu_adr1<<1);	// 器件地址加上写标志
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(0XFD);
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(data_20[0]);
	 IIC_Wait_Ack();

	 IIC_Send_Byte(data_20[1]);
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(data_20[2]);
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(data_20[3]);
	 IIC_Wait_Ack();

	 IIC_Send_Byte(data_20[4]);
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(data_20[5]);
	 IIC_Wait_Ack();	
	 
	 IIC_Send_Byte(data_20[6]);
	 IIC_Wait_Ack();

	 IIC_Send_Byte(data_20[7]);
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(data_20[8]);
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(data_20[9]);
	 IIC_Wait_Ack();

	 IIC_Send_Byte(data_20[10]);
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(data_20[11]);
	 IIC_Wait_Ack();

	 IIC_Send_Byte(data_20[12]);
	 IIC_Wait_Ack();

	 IIC_Send_Byte(data_20[13]);
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(data_20[14]);
	 IIC_Wait_Ack();
	
	 IIC_Send_Byte(data_20[15]);
	 IIC_Wait_Ack();
	 
	 IIC_Send_Byte(data_20[16]);
	 IIC_Wait_Ack();
	 
	 IIC_Send_Byte(data_20[17]);
	 IIC_Wait_Ack();
	 
	 IIC_Send_Byte(data_20[18]);
	 IIC_Wait_Ack();
	 
	 IIC_Send_Byte(data_20[19]);
	 IIC_Wait_Ack();
   IIC_Stop();
}

void LU9685_reset(void)
{
	IIC_Start();

	IIC_Send_Byte((lu_adr1<<1));	// 器件地址加上写标志
	IIC_Wait_Ack();

	IIC_Send_Byte(0XFB);
	IIC_Wait_Ack();

	IIC_Send_Byte(0XFB);
	IIC_Wait_Ack();

	IIC_Stop();
}

void LU9685_setpwm(u8 num, u8 off) 
{
	 IIC_Start();
	
	 IIC_Send_Byte((lu_adr1<<1));	// 器件地址加上写标志
	IIC_Wait_Ack();
	
	 IIC_Send_Byte(num);
	IIC_Wait_Ack();
	
	 IIC_Send_Byte(off);
	IIC_Wait_Ack();
	
   IIC_Stop();
}
