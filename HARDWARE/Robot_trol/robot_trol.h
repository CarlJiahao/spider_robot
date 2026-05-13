#ifndef ROBOT_TROL_H
#define ROBOT_TROL_H

#include <stdint.h>
#include <stdbool.h>

/* 舵机端口定义 ----------------------------------------------------------------*/
// 定义12个舵机对应4条腿
// 每条腿3个舵机：肩部、肘部、脚部
extern const int servo_pin[4][3];

/* 机器人尺寸参数 ---------------------------------------------------------*/
extern const float length_a;
extern const float length_b;
extern const float length_c;
extern const float length_side;
extern const float z_absolute;

/* 移动相关常量 -----------------------------------------------------------*/
extern const float z_default;
extern const float z_up;
extern const float z_boot;
extern const float x_default;
extern const float x_offset;
extern const float x_start;
extern const float x_step;
extern const float y_default;
extern const float y_start;
extern const float y_step;


/* 运动相关变量 -----------------------------------------------------------*/
typedef struct {
    float site_now[4][3];     // 每条腿末端的实时坐标
    float site_expect[4][3];  // 每条腿末端的期望坐标
    float temp_speed[4][3];   // 各轴的速度，每次移动前需要重新计算   
    int32_t FRFoot;           // 右前脚
    int32_t FRElbow;          // 右前肘
    int32_t FRShdr;           // 右前肩
    int32_t FLFoot;           // 左前脚
    int32_t FLElbow;          // 左前肘
    int32_t FLShdr;           // 左前肩
    int32_t RRFoot;           // 右后脚
    int32_t RRElbow;          // 右后肘
    int32_t RRShdr;           // 右后肩
    int32_t RLFoot;           // 左后脚
    int32_t RLElbow;          // 左后肘
    int32_t RLShdr;           // 左后肩
    int32_t rest_counter;     // 自动休息计数器 +1/0.02s
} service_status_t;

extern service_status_t sst;

extern float move_speed;             // 移动速度
extern float speed_multiple;         // 移动速度倍数
extern const float spot_turn_speed;
extern const float leg_move_speed;
extern const float body_move_speed;
extern const float stand_seat_speed;

// 函数参数常量
extern const float KEEP;
// 计算用PI值
extern const float pi;

/* 转向相关常量 --------------------------------------------------------------------------------*/
// 临时长度
// 由于这些常量涉及计算，改为函数
float get_temp_a(void);
extern const float temp_b;
float get_temp_c(void);
float get_temp_alpha(void);

// 转向时的位置点
float get_turn_x1(void);
extern const float turn_y1;
float get_turn_x0(void);
float get_turn_y0(void);

/* 函数声明 */
void QuadRobot_Init(void);
void QuadRobot_Process(void);

/*
 * 等待某条腿移动到期望位置
 * 阻塞函数
 */
void wait_reach(int leg);

/*
 * 等待所有腿移动到期望位置
 * 阻塞函数
 */
void wait_all_reach(void);

/*
 * 设置某条腿的期望位置
 * 此函数同时会设置temp_speed[4][3]
 * 非阻塞函数
 */
void set_site(int leg, float x, float y, float z);

/*
 * 判断是否处于站立状态
 */
bool is_stand(void);

/*
 * 坐下
 * 阻塞函数
 */
void sit(void);

/*
 * 站立
 * 阻塞函数
 */
void stand(void);

/*
 * 身体初始化
 * 阻塞函数
 */
void b_init(void);

/*
 * 初始位到前进准备
 * 阻塞函数
 */
void step_start(void);

/*
 * 切换行进方向
 * 阻塞函数
 * 参数: step - 要走的步数
 */
void step_qh_switch_zy(void);
void step_zy_switch_qh(void);


//--------------------------------------------------------------------------------------------------------
//--------------------------------------------------------------------------------------------------------
/*
 * 左转
 * 阻塞函数
 * 参数: step - 要转的步数
 */
void turn_left(unsigned int step);

/*
 * 高度记忆步态（左转改版） 
 * 阻塞函数
 * 参数: step - 要转的步数
 * 
 * 腿编号说明：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
 * FSR_Get返回值：1=悬空，0=触地
 */
void height_memory_left(unsigned int step);

/*
 * 右转
 * 阻塞函数
 * 参数: step - 要转的步数
 */
void turn_right(unsigned int step);

/*
 * 高度记忆步态（右转改版） 
 * 阻塞函数
 * 参数: step - 要转的步数
 * 
 * 腿编号说明：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
 * FSR_Get返回值：1=悬空，0=触地
 */
void height_memory_right(unsigned int step);

/*
 * 前进
 * 阻塞函数
 * 参数: step - 要走的步数
 */
void step_forward(unsigned int step);

/*
 * 高度记忆步态（前进改版）
 * 阻塞函数
 * 参数: step - 要转的步数
 * 
 * 腿编号说明：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
 * 运动顺序：右前(0) → 身体前移 → 左后(3) → 左前(2) → 身体前移 → 右后(1)
 * FSR_Get返回值：非0=悬空，0=触地
 */
void height_memory_forward(unsigned int step);

void PID_Init(void);
// 自平衡控制_PID版
void Balance_Control_PID(float Pitch, float Roll);
// 自平衡控制
void Balance_Control(float Pitch, float Roll);

/*
 * 后退
 * 阻塞函数
 * 参数: step - 要走的步数
 */
void step_back(unsigned int step);

/*
 * 做平移
 * 阻塞函数
 * 参数: step - 要走的步数
 */
void step_left(unsigned int step);

/*
 * 右平移
 * 阻塞函数
 * 参数: step - 要走的步数
 */
void step_right(unsigned int step);



//--------------------------------------------------------------------------------------------------------
//--------------------------------------------------------------------------------------------------------
// 身体重心移动
void body_left(int i);
void body_right(int i);
void body_forward(int i);
void body_back(int i);
void body_up(int i);
void body_down(int i);


// 动作命令处理
void action_cmd(void);

// 伺服电机命令处理
void servos_cmd(int action_mode, int n_step);


/*
 * 将直角坐标系转换为极坐标系
 * 函数功能：使用数学模型将三维直角坐标（x,y,z）转换为极坐标（alpha,beta,gamma）
 * 参数[out] alpha: 输出的alpha角度（从弧度转换为度）
 * 参数[out] beta: 输出的beta角度（从弧度转换为度）
 * 参数[out] gamma: 输出的gamma角度（从弧度转换为度）
 * 参数[in] x: 输入的x坐标值
 * 参数[in] y: 输入的y坐标值
 * 参数[in] z: 输入的z坐标值
 */
void cartesian_to_polar(float *alpha, float *beta, float *gamma, float x, float y, float z);


/*
 * 将极坐标系的角度转换为舵机控制信号
 * 函数功能：将腿部的alpha、beta、gamma角度转换为实际舵机控制信号，并应用校准偏移量
 * 参数 leg: 腿的编号 (0-3)，分别代表右前腿、右后腿、左前腿、左后腿
 * 参数 alpha: 肘部关节角度
 * 参数 beta: 足部关节角度
 * 参数 gamma: 肩部关节角度
 */
void polar_to_servo(int leg, float alpha, float beta, float gamma);

/*
 * 控制舵机运动的服务函数
 * 函数功能：处理4个舵机的位置控制，通过读取当前期望位置与实际位置之间的差异，
 * 逐步调整舵机位置，并将笛卡尔坐标转换为极坐标，最后转换为舵机角度。
 */
void servos_service(void);


// LED相关常量定义
//extern uint32_t ledPulse;
//extern uint32_t ledSpeed;
//extern const uint32_t LED_SPEED;

extern float Z_now[4];

/*
 * 智能自适应平衡控制（融合FSR检测+单腿独立调节）
 * 函数功能：根据MPU6050姿态数据和FSR触地状态，智能调整每条腿的高度
 *          - 已触地的腿：进行PID平衡调整
 *          - 悬空的腿：优先触地，暂不调整平衡
 * 参数 Pitch: 俯仰角（度），向前为负，向后为正
 * 参数 Roll: 横滚角（度），向左为负，向右为正
 * @note   核心特性：
 *         1. 单腿独立调节，避免对角线耦合
 *         2. 结合FSR实时触地检测
 *         3. 智能判断每条腿的调整策略
 */
void Smart_Adaptive_Balance(float Pitch, float Roll);

#endif
