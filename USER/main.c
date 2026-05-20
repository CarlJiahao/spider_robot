/*
	author: chenjiahao
	last date: 2026-5-20
*/



#include "stm32f10x.h"                  // Device header
#include "sys.h"

uint8_t key_flag=0;
uint8_t ly_angle=90;
uint8_t sg90_i=90;
uint8_t sg90_id=9;  

	
//测试
float theta1, theta2, theta3;


 int main(void)
 {		
	OLED_Init();
	delay_init();	//延时函数初始化	  
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);		//设置NVIC中断分组2:2位抢占优先级，2位响应优先级
	HC05_Init();		//蓝牙
	KEY_Init();
	FSR_Init();
	SG90_Init();
	AD_Init();
	MPU6050_Init();
	TIM3_Int_Init(499,7199);//10Khz的计数频率，计数到500为50ms 
	TIM2_Init();//MPU6050解算姿态角
	
	OLED_ShowString(1, 1, "VBAT:00.0V");
	    
    // ⭐⭐⭐ 关键：初始化PID控制器
    PID_Init();
	QuadRobot_Init(); // 四足机器人系统初始化AAA
	// step_start();//前进准备AAA  BBB
	
while(1)
 { 
	 	OLED_ShowfloatNum(1, 6, AD_GetValue(ADC_Channel_0)*11*3.3/4095, 1, 1);//电池电压显示
		// 处理机器人动作  
		QuadRobot_Process(); //蓝牙命令执行指令AAA  BBB

		// ⭐ 添加自平衡控制（实时根据MPU6050数据调整）
    	// Smart_Adaptive_Balance(Pitch, Roll);  // ⭐ 新方案：智能自适应平衡控制（单腿独立+FSR检测）
		// Balance_Control_PID(Pitch, Roll);  // 原有对角线调节方式（已注释）
		// Balance_Control(Pitch, Roll);      // 简化版平衡控制（已废弃）


//FSR测试---------------------------------------------------------
		FSR_Get(0);
		FSR_Get(1);
		FSR_Get(2);
		FSR_Get(3);
	 
// //计算姿态角（互补滤波）测试---------------------------------------------------------
// 		MPU6050_GetAngles(&Pitch, &Roll);
// 		OLED_ShowString(4, 1, "P:");
// 		OLED_ShowfloatNum(4,2,Pitch,2,2);
// 		OLED_ShowString(4, 9, "R:");
// 		OLED_ShowfloatNum(4,10,Roll,2,2);
	 
	 
// //按键测试---------------------------------------------------------
// 		key_flag=KEY_Scan(0);
// 		if (key_flag == 1) {
// 			sg90_id+=1;
// 		}else if (key_flag == 2) {
// 			sg90_id-=1;
// 		}
// 		OLED_ShowNum(1,5,sg90_id,2);

// //蓝牙信号接收测试---------------------------------------------------
// 		HC05_GethexData();//更新ly_signal值
		// if (RxSTA == 0)//只有接收到蓝牙信号才会显示在屏幕上
		// {
		// 	OLED_ShowNum(2,1,ly_signal,3);
		// 	if(ly_signal==0x01){
		// 		ly_angle++;
		// 	}else if(ly_signal==0x05){     
		// 		ly_angle--;
		// 	}

		// 	if (ly_signal == 0x07) {
		// 		sg90_id+=1;
		// 	}else if (ly_signal == 0x03) {
		// 		sg90_id-=1;
		// 	}
		// 	OLED_ShowNum(2,5,ly_angle,3);
		// 	OLED_ShowNum(2,10,sg90_id,2);
		// 	SG90_SetAngle_180(sg90_id, ly_angle);
		// 	RxSTA = 1;
		// }

//机器人系统测试------------------------------------------------------------------		
		// step_forward(1);


		OLED_all_show();//显示屏幕值  BBB
		delay_ms(50);//指令执行间隔
	}	 
 }

