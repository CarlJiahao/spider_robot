#include "robot_trol.h"
#include "math.h"
#include "sys.h"


/* 舵机端口定义 ----------------------------------------------------------------*/
// 定义12个舵机对应4条腿
// 每条腿3个舵机：肩部、肘部、脚部
const int servo_pin[4][3] = {{0, 1, 2}, {3, 4, 5}, {6, 7, 8}, {9, 10, 11}};

/* 机器人尺寸参数 ---------------------------------------------------------*/
// 机器人腿部结构尺寸参数
const float length_a = 37;    // 机器人大腿
const float length_b = 83;    // 机器人小腿
const float length_c = 23;    // 机器人胯长
const float front_side = 70;   // 机器人正面边长
const float broad_side = 49;   // 机器人侧面边长
const float z_absolute = -28;   // 机器人绝对Z轴高度基准值（用于定位和运动计算）

/* 移动相关常量 -----------------------------------------------------------*/
// 定义机器人运动时的Z轴位置参数
const float z_default = -80, z_up = -45, z_boot = -28;
float Z_now[4];
// 定义机器人运动时的X轴位置参数
const float x_default = 55, x_offset = 0;
// Y轴默认值设置为与X轴默认值相同  
const float y_default = 55;
// 定义机器人运动时的X，Y轴起始位置和步进距离
const float x_start = 0, x_step = 40;
const float y_start = 0, y_step = 40;  

/* 触地检测相关常量定义 ----------------------------------------------------*/
const float DETECT_STEP = 0.5f;        // 每次下降探测步长(mm)
const float Z_MIN_LIMIT = -95.0f;      // 最小允许高度限制(mm)，防止过度下降
const uint16_t DETECT_DELAY = 10;      // FSR检测延迟(ms)，给传感器响应时间
const float SOFT_LANDING_OFFSET = 5.0f; // 触地后微调偏移量(mm)，确保稳定支撑


/* 运动相关变量 -----------------------------------------------------------*/
// 服务状态变量
service_status_t sst;

// 机器人移动的基本速度参数
float move_speed = 1.4;            // 移动速度  原始 1.4
float speed_multiple = 0.2;          // 移动速度倍数    修改整体移动速度
// 各种特定动作的速度参数
//const float spot_turn_speed = 1;   // 原地转向速度
//const float leg_move_speed = 2;    // 腿部移动速度
//const float body_move_speed = 1;   // 身体移动速度
//const float stand_seat_speed = 1;  // 站立坐下的速度
 const float spot_turn_speed = 4;   // 原地转向速度
 const float leg_move_speed = 8;    // 腿部移动速度
 const float body_move_speed = 3;   // 身体移动速度
 const float stand_seat_speed = 1;  // 站立坐下的速度

// 函数参数常量
const float KEEP = 255;
// 计算用PI值
const float pi = 3.14159265359;

//前后切换左右时的重心偏移量-------------------------------------------------
float zy_step() {
    return (front_side/2+x_step)/3;
}
float qh_step() {
    return (broad_side/2+y_step)/3;
}

/* 转向相关常量 -----------------------------------------------------------*/
// 临时长度
// 原来的常量定义改为函数返回值
float get_temp_a() {
    return sqrt(pow(2 * x_default + front_side, 2) + pow(y_step, 2));
}
float get_temp_b() {
    return 2 * (y_start + y_step) + front_side;
}
float get_temp_c() {
    return sqrt(pow(2 * x_default + front_side, 2) + pow(2 * y_start + y_step + front_side, 2));
}
float get_temp_alpha() {
    float temp_a = get_temp_a();
    float temp_c = get_temp_c();
    float temp_b = get_temp_b();
    return acos((pow(temp_a, 2) + pow(temp_b, 2) - pow(temp_c, 2)) / 2 / temp_a / temp_b);
}

// 转向时的位置点
float get_turn_x1() {
    return (get_temp_a() - front_side) / 2;
}
float get_turn_y1() {
    return y_start + y_step / 2;
}
float get_turn_x0() {
    float temp_b = get_temp_b();
    return get_turn_x1() - temp_b * cos(get_temp_alpha());
}
float get_turn_y0() {
    float temp_b = get_temp_b();
    return temp_b * sin(get_temp_alpha()) - get_turn_y1() - front_side;
}


/**
 * @brief 将直角坐标系转换为极坐标系
 * 
 * 此函数使用数学模型将三维直角坐标（x,y,z）转换为极坐标（alpha,beta,gamma）
 * 主要用于机器人或机械臂的运动学计算中
 * 
 * @param[out] alpha 输出的alpha角度（从弧度转换为度）
 * @param[out] beta 输出的beta角度（从弧度转换为度）
 * @param[out] gamma 输出的gamma角度（从弧度转换为度）
 * @param[in] x 输入的x坐标值
 * @param[in] y 输入的y坐标值
 * @param[in] z 输入的z坐标值
 */
void cartesian_to_polar(float *alpha, float *beta, float *gamma, float x, float y, float z) {
    // 计算w-z度
    float v, w;
    w = (x >= 0 ? 1 : -1) * (sqrt(pow(x, 2) + pow(y, 2)));
    v = w - length_c;
    *alpha = atan2(z, v) + acos((pow(length_a, 2) - pow(length_b, 2) + pow(v, 2) + pow(z, 2)) / 2 / length_a / sqrt(pow(v, 2) + pow(z, 2)));
    *beta = pi/2 - acos((pow(length_a, 2) + pow(length_b, 2) - pow(v, 2) - pow(z, 2)) / 2 / length_a / length_b);
    // 计算x-y-z度
    *gamma = (w >= 0) ? atan2(y, x) : atan2(-y, -x);
    // 弧度转度
    *alpha = *alpha / pi * 180.0;
    *beta = *beta / pi * 180.0;
    *gamma = *gamma / pi * 180.0;
}


/*
 * 将极坐标系的角度转换为舵机控制信号的函数
 * 函数功能：将腿部的alpha、beta、gamma角度转换为实际舵机控制信号，并应用校准偏移量
 * 参数 leg: 腿的编号 (0-3)，分别代表右前腿、右后腿、左前腿、左后腿
 * 参数 alpha: 肘部关节角度
 * 参数 beta: 足部关节角度
 * 参数 gamma: 肩部关节角度
 */
void polar_to_servo(int leg, float alpha, float beta, float gamma) {
    float alpha_adj, beta_adj, gamma_adj;
		float gamma_angle, beta_angle, alpha_angle;
    
    // 根据不同的腿调整角度并加上或减去相应的校准偏移量
    if (leg == 0) {  // Front Right 右前腿
        alpha_adj = 118 - alpha - sst.FRElbow;  // 肘部 (- is up)
        beta_adj = 84 - beta  - sst.FRFoot;     // 足部 (- is up)
        gamma_adj = gamma + 88 - sst.FRShdr;  // 肩部 (- is left)
    } else if (leg == 1) {                     // Rear Right 右后腿
        alpha_adj = alpha + 48 + sst.RRElbow;  // 肘部 (+ is up)
        beta_adj = beta +88+ sst.RRFoot;    // 足部 (+ is up)
        gamma_adj = 114 - gamma + sst.RRShdr;  // 肩部 (+ is left)
    } else if (leg == 2) {                     // Front Left 左前腿
        alpha_adj = alpha + 55 + sst.FLElbow;  // 肘部 (+ is up)
        beta_adj = beta + 84 + sst.FLFoot;    // 足部 (+ is up)
        gamma_adj = 94 - gamma + sst.FLShdr;  // 肩部 (+ is left)
    } else if (leg == 3) {                     // Rear Left 左后腿
        alpha_adj = 121 - alpha - sst.RLElbow;  // 肘部 (- is up)
        beta_adj = 93 - beta - sst.RLFoot;     // 足部; (- is up)
        gamma_adj = gamma + 65 - sst.RLShdr;  // 肩部 (- is left)
    }

    // 将alpha角度转换为舵机控制角度并限制在安全范围内，然后发送到对应舵机
    alpha_angle = alpha_adj;
    if (alpha_angle > 180) alpha_angle = 180;
    if (alpha_angle < 0) alpha_angle = 0;
    SG90_SetAngle_180(servo_pin[leg][0], alpha_angle);
    
    // 将beta角度转换为舵机控制角度并限制在安全范围内，然后发送到对应舵机
    beta_angle = beta_adj;
    if (beta_angle > 180) beta_angle = 180;
    if (beta_angle < 0) beta_angle = 0;
    SG90_SetAngle_180(servo_pin[leg][1], beta_angle);
    
    // 将gamma角度转换为舵机控制角度并限制在安全范围内，然后发送到对应舵机
    gamma_angle = gamma_adj;
    if (gamma_angle > 180) gamma_angle = 180;
    if (gamma_angle < 0) gamma_angle = 0;
    SG90_SetAngle_180(servo_pin[leg][2], gamma_angle);
}

/**
 * @brief 控制舵机运动的服务函数，该函数运行在一个无限循环中，处理4个腿的位置控制
 * 
 * 该函数通过读取当前期望位置与实际位置之间的差异，逐步调整舵机位置，
 * 并将笛卡尔坐标转换为极坐标，最后转换为舵机角度。
 */
void servos_service(void) {
    float alpha, beta, gamma;
    
    // 遍历4个位置点--------------位置插值算法--------------------------------
    int i, j; // 将循环变量声明移到函数开头
    for (i = 0; i < 4; i++) {
        // 对于每个点，遍历XYZ三个轴
        for (j = 0; j < 3; j++) {
            if (fabs(sst.site_now[i][j] - sst.site_expect[i][j]) >= fabs(sst.temp_speed[i][j]))
                sst.site_now[i][j] += sst.temp_speed[i][j];
            else
                sst.site_now[i][j] = sst.site_expect[i][j];
        }
        //---------------------------位置插值算法--------------------------------
        
        // 将笛卡尔坐标转换为极坐标
        cartesian_to_polar(&alpha, &beta, &gamma, sst.site_now[i][0], sst.site_now[i][1], sst.site_now[i][2]);
        // 将极坐标转换为舵机角度并发送到指定舵机
        polar_to_servo(i, alpha, beta, gamma);
    }
    // 增加休息计数器
    sst.rest_counter++;
    // 延迟10毫秒后继续下一次循环
    // delay_ms(10);
}



/*
 * 初始化四足机器人
 */
void QuadRobot_Init(void) {
    // 初始化所有坐标到默认位置
    int i;
    
    move_speed = 0.5;
    for (i = 0; i < 4; i++) {
        sst.site_now[i][0] = x_default;  // x初始位置
        sst.site_expect[i][0] = x_default;
    }
    for (i = 0; i < 4; i++) {
        sst.site_now[i][1] = y_start + y_step;  // y初始位置
        sst.site_expect[i][1] = y_start + y_step;
    }
    for (i = 0; i < 4; i++) {
        sst.site_now[i][2] = -30;  // z初始位置上方
        sst.site_expect[i][2] = -30;
    }
    wait_all_reach();
    stand();

    for (i = 0; i < 4; i++) {
        Z_now[i] = z_default;  // 初始化为默认高度-55mm
    }
}

/*
 * 主循环处理函数
 */
void QuadRobot_Process(void) {
    // 检查是否有新的蓝牙指令
    if (ly_signal != 255) {  // 假设-1表示无指令
        action_cmd();
        ly_signal = 255;  // 清除指令
    }
}

/*
 * 等待某条腿移动到期望位置
 * 阻塞函数
 */
void wait_reach(int leg) {
    // 定义位置容差
    const float POSITION_TOLERANCE = 0.5; // 0.5单位的容差
    while (1) {
        // 检查是否在目标位置的容差范围内
        if (fabsf(sst.site_now[leg][0] - sst.site_expect[leg][0]) <= POSITION_TOLERANCE &&
            fabsf(sst.site_now[leg][1] - sst.site_expect[leg][1]) <= POSITION_TOLERANCE &&
            fabsf(sst.site_now[leg][2] - sst.site_expect[leg][2]) <= POSITION_TOLERANCE) {
            break;
				}
        // 添加舵机服务调用，更新舵机位置
        servos_service();
    }
}

/*
 * 等待所有腿移动到期望位置
 * 阻塞函数
 */
void wait_all_reach(void) {
		int i;
    for (i = 0; i < 4; i++)
        wait_reach(i);
}

/*
 * 设置某条腿的期望位置
 * 此函数同时会设置temp_speed[4][3]
 * 非阻塞函数
 */
void set_site(int leg, float x, float y, float z) {
    // 计算目标位置与当前位置的距离分量
    float length_x = 0, length_y = 0, length_z = 0;
    float length; // 总距离

    // 只有当参数不是KEEP时才更新对应坐标轴的位置
    if (x != KEEP)
        length_x = x - sst.site_now[leg][0];
    if (y != KEEP)
        length_y = y - sst.site_now[leg][1];
    if (z != KEEP)
        length_z = z - sst.site_now[leg][2];

    // 计算三维空间中的总距离
    length = sqrt(pow(length_x, 2) + pow(length_y, 2) + pow(length_z, 2));

    // 根据距离计算移动速度向量
    if (length != 0) {
        // 单位化方向向量并乘以速度系数
        sst.temp_speed[leg][0] = length_x / length * move_speed * speed_multiple;
        sst.temp_speed[leg][1] = length_y / length * move_speed * speed_multiple;
        sst.temp_speed[leg][2] = length_z / length * move_speed * speed_multiple;
    } else {
        // 目标位置与当前位置重合时，速度设为0
        sst.temp_speed[leg][0] = 0;
        sst.temp_speed[leg][1] = 0;
        sst.temp_speed[leg][2] = 0;
    }

    // 更新期望位置
    if (x != KEEP)
        sst.site_expect[leg][0] = x;
    if (y != KEEP)
        sst.site_expect[leg][1] = y;
    if (z != KEEP)
        sst.site_expect[leg][2] = z;
}

/*
 * 判断是否处于站立状态
 */
bool is_stand(void) {
    if (sst.site_now[0][2] == z_default)
        return true;
    else
        return false;
}

/*
 * 坐下
 * 阻塞函数
 */
void sit(void) {
		int leg;
    move_speed = stand_seat_speed;
    for (leg = 0; leg < 4; leg++) {
        set_site(leg, KEEP, KEEP, z_boot);
    }
    wait_all_reach();
}

/*
 * 站立
 * 阻塞函数
 */
void stand(void) {
		int leg;
    move_speed = stand_seat_speed;
    for (leg = 0; leg < 4; leg++) {
        set_site(leg, KEEP, KEEP, z_default);
    }
    wait_all_reach();
}

/*
 * 身体初始化(复位)
 * 阻塞函数
 */
void b_init(void) {
    set_site(0, x_default, y_default, z_default);
    set_site(1, x_default, y_default, z_default);
    set_site(2, x_default, y_default, z_default);
    set_site(3, x_default, y_default, z_default);
    wait_all_reach();
}

/*
 * 初始位到前进准备
 * 阻塞函数
 */
void step_start(void) {
    move_speed = 1;
    body_right(x_default/2);

    move_speed = leg_move_speed;
    set_site(2, x_default + x_default/2, y_start + y_step, z_up);
    wait_all_reach();
    set_site(2, x_default + x_default/2, y_start, z_up);
    wait_all_reach();
    set_site(2, x_default + x_default/2, y_start, z_default);
    wait_all_reach();

    move_speed = 1;
    body_left(x_default/2);

    move_speed = leg_move_speed;
    set_site(3, x_default, y_start + y_step, z_up);
    wait_all_reach();
    set_site(3, x_default, y_start, z_up);
    wait_all_reach();
    set_site(3, x_default, y_start, z_default);
    wait_all_reach();
}

/*
 * 前后切换左右移动------------------------------------------------------------------------------
 * 阻塞函数------------------------------------------------------------------------------
 * 参数: step - 要移动的步数
 */
void step_qh_switch_zy(void) {
    if (sst.site_now[2][1] == y_start) { // 判断腿2的位置是否符合切换需求
        move_speed = leg_move_speed;
        set_site(2, x_default, y_start, z_up);
        wait_all_reach();
        set_site(2, x_start + x_step, y_default , z_up);
        wait_all_reach();
        set_site(2, x_start + x_step, y_default , z_default);
        wait_all_reach();
        set_site(0, x_default, y_start + y_step, z_up);
        wait_all_reach();
        set_site(0, x_start + x_step, y_default, z_up);
        wait_all_reach();
        set_site(0, x_start + x_step, y_default, z_default);
        wait_all_reach();

        move_speed = 1;
        body_right(zy_step());//重心右移
        move_speed = leg_move_speed;
        set_site(3, x_default, y_start, z_up);
        wait_all_reach();
        set_site(3, x_start , y_default , z_up);
        wait_all_reach();
        set_site(3, x_start + zy_step(), y_default , z_default);
        wait_all_reach();
        move_speed = 1;
        body_left(zy_step());//重心左移

        move_speed = leg_move_speed;
        set_site(1, x_default, y_start + y_step, z_up);
        wait_all_reach();
        set_site(1, x_start , y_default, z_up);
        wait_all_reach();
        set_site(1, x_start , y_default, z_default);
        wait_all_reach();
    } else {
        move_speed = leg_move_speed;
        set_site(0, x_default, y_start, z_up);
        wait_all_reach();
        set_site(0, x_start + x_step, y_default , z_up);
        wait_all_reach();
        set_site(0, x_start + x_step, y_default , z_default);
        wait_all_reach();
        set_site(2, x_default, y_start + y_step, z_up);
        wait_all_reach();
        set_site(2, x_start + x_step, y_default, z_up);
        wait_all_reach();
        set_site(2, x_start + x_step, y_default, z_default);
        wait_all_reach();

        move_speed = 1;
        body_left(zy_step());//重心左移
        move_speed = leg_move_speed;
        set_site(1, x_default, y_start, z_up);
        wait_all_reach();
        set_site(1, x_start , y_default , z_up);
        wait_all_reach();
        set_site(1, x_start + zy_step(), y_default , z_default);
        wait_all_reach();
        move_speed = 1;
        body_right(zy_step());//重心右移

        move_speed = leg_move_speed;
        set_site(3, x_default, y_start + y_step, z_up);
        wait_all_reach();
        set_site(3, x_start , y_default, z_up);
        wait_all_reach();
        set_site(3, x_start , y_default, z_default);
        wait_all_reach();
    }
}

/*
 * 左右切换前后移动------------------------------------------------------------------------------
 * 阻塞函数------------------------------------------------------------------------------
 * 参数: step - 要移动的步数
 */
void step_zy_switch_qh(void) {
    move_speed = leg_move_speed;
    if (sst.site_now[2][0] == x_start) { // 判断腿2的位置是否符合切换需求
        move_speed = leg_move_speed;
        set_site(2, x_start, y_default, z_up);
        wait_all_reach();
        set_site(2, x_default, y_start + y_step , z_up);
        wait_all_reach();
        set_site(2, x_default, y_start + y_step , z_default);
        wait_all_reach();
        set_site(3, x_start + x_step, y_default, z_up);
        wait_all_reach();
        set_site(3, x_default, y_start + y_step, z_up);
        wait_all_reach();
        set_site(3, x_default, y_start + y_step, z_default);
        wait_all_reach();

        move_speed = 1;
        body_back(qh_step());//重心移
        move_speed = leg_move_speed;
        set_site(0, x_start, y_default, z_up);
        wait_all_reach();
        set_site(0, x_default, y_start , z_up);
        wait_all_reach();
        set_site(0, x_default, y_start + qh_step() , z_default);
        wait_all_reach();
        move_speed = 1;
        body_forward(qh_step());//重心移

        move_speed = leg_move_speed;
        set_site(1, x_start + x_step, y_default, z_up);
        wait_all_reach();
        set_site(1, x_default, y_start , z_up);
        wait_all_reach();
        set_site(1, x_default, y_start , z_default);
        wait_all_reach();
    } else {
        move_speed = leg_move_speed;
        set_site(3, x_start, y_default, z_up);
        wait_all_reach();
        set_site(3, x_default, y_start + y_step , z_up);
        wait_all_reach();
        set_site(3, x_default, y_start + y_step , z_default);
        wait_all_reach();
        set_site(2, x_start + x_step, y_default, z_up);
        wait_all_reach();
        set_site(2, x_default, y_start + y_step, z_up);
        wait_all_reach();
        set_site(2, x_default, y_start + y_step, z_default);
        wait_all_reach();

        move_speed = 1;
        body_forward(qh_step());//重心移
        move_speed = leg_move_speed;
        set_site(1, x_start, y_default, z_up);
        wait_all_reach();
        set_site(1, x_default, y_start, z_up);
        wait_all_reach();
        set_site(1, x_default, y_start + qh_step() , z_default);
        wait_all_reach();
        move_speed = 1;
        body_back(qh_step());//重心移

        move_speed = leg_move_speed;
        set_site(0, x_start + x_step, y_default, z_up);
        wait_all_reach();
        set_site(0, x_default, y_start , z_up);
        wait_all_reach();
        set_site(0, x_default, y_start , z_default);
        wait_all_reach();
    }
    
}

/*
 * 左转
 * 阻塞函数
 * 参数: step - 要转的步数
 */
void turn_left(unsigned int step) {
    move_speed = spot_turn_speed;
    while (step-- > 0) {
        if (sst.site_now[3][1] == y_start) {
            // 腿3&1移动
            set_site(3, x_default + x_offset, y_start, z_up);
            wait_all_reach();

            set_site(0, get_turn_x1() - x_offset, get_turn_y1(), z_default);
            set_site(1, get_turn_x0() - x_offset, get_turn_y0(), z_default);
            set_site(2, get_turn_x1() + x_offset, get_turn_y1(), z_default);
            set_site(3, get_turn_x0() + x_offset, get_turn_y0(), z_up);
            wait_all_reach();

            set_site(3, get_turn_x0() + x_offset, get_turn_y0(), z_default);
            wait_all_reach();

            set_site(0, get_turn_x1() + x_offset, get_turn_y1(), z_default);
            set_site(1, get_turn_x0() + x_offset, get_turn_y0(), z_default);
            set_site(2, get_turn_x1() - x_offset, get_turn_y1(), z_default);
            set_site(3, get_turn_x0() - x_offset, get_turn_y0(), z_default);
            wait_all_reach();

            set_site(1, get_turn_x0() + x_offset, get_turn_y0(), z_up);
            wait_all_reach();

            set_site(0, x_default + x_offset, y_start, z_default);
            set_site(1, x_default + x_offset, y_start, z_up);
            set_site(2, x_default - x_offset, y_start + y_step, z_default);
            set_site(3, x_default - x_offset, y_start + y_step, z_default);
            wait_all_reach();

            set_site(1, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        } else {
            // 腿0&2移动
            set_site(0, x_default + x_offset, y_start, z_up);
            wait_all_reach();

            set_site(0, get_turn_x0() + x_offset, get_turn_y0(), z_up);
            set_site(1, get_turn_x1() + x_offset, get_turn_y1(), z_default);
            set_site(2, get_turn_x0() - x_offset, get_turn_y0(), z_default);
            set_site(3, get_turn_x1() - x_offset, get_turn_y1(), z_default);
            wait_all_reach();

            set_site(0, get_turn_x0() + x_offset, get_turn_y0(), z_default);
            wait_all_reach();

            set_site(0, get_turn_x0() - x_offset, get_turn_y0(), z_default);
            set_site(1, get_turn_x1() - x_offset, get_turn_y1(), z_default);
            set_site(2, get_turn_x0() + x_offset, get_turn_y0(), z_default);
            set_site(3, get_turn_x1() + x_offset, get_turn_y1(), z_default);
            wait_all_reach();

            set_site(2, get_turn_x0() + x_offset, get_turn_y0(), z_up);
            wait_all_reach();

            set_site(0, x_default - x_offset, y_start + y_step, z_default);
            set_site(1, x_default - x_offset, y_start + y_step, z_default);
            set_site(2, x_default + x_offset, y_start, z_up);
            set_site(3, x_default + x_offset, y_start, z_default);
            wait_all_reach();

            set_site(2, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
    }
}

/*
 * 高度记忆步态（左转改版） 
 * 阻塞函数
 * 参数: step - 要转的步数
 * 
 * 腿编号说明：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
 * FSR_Get返回值：1=悬空，0=触地
 */
void height_memory_left(unsigned int step) {

    move_speed = spot_turn_speed;
    while (step-- > 0) {
        if (sst.site_now[3][1] == y_start) {
            // ==================== 相位1: 腿3(左后)&腿1(右后)移动 ====================
            
            // --- 腿3(左后)运动序列 ---------------------------------------------
            // a. 抬腿到安全高度
            set_site(3, x_default + x_offset, y_start, Z_now[3] + (z_up - z_default));
            wait_all_reach();

            // b. 移动到转向位置1（保持抬升高度）
            set_site(0, get_turn_x1() - x_offset, get_turn_y1(), Z_now[0]);
            set_site(1, get_turn_x0() - x_offset, get_turn_y0(), Z_now[1]);
            set_site(2, get_turn_x1() + x_offset, get_turn_y1(), Z_now[2]);
            set_site(3, get_turn_x0() + x_offset, get_turn_y0(), Z_now[3] + (z_up - z_default));
            wait_all_reach();

            // c. ⭐ 下落并触地检测
            Z_now[3] = z_up;
            while (FSR_Get(3)) {  // 悬空则继续下降
                Z_now[3] -= DETECT_STEP;
                set_site(3, get_turn_x0() + x_offset, get_turn_y0(), Z_now[3]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[3] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[3] -= SOFT_LANDING_OFFSET;
            set_site(3, get_turn_x0() + x_offset, get_turn_y0(), Z_now[3]);
            wait_all_reach();
            
            // e. 更新当前位置记录
            sst.site_now[3][2] = Z_now[3];

            // --- 身体运动序列 ---------------------------------------------
            // 移动到转向位置2
            set_site(0, get_turn_x1() + x_offset, get_turn_y1(), Z_now[0]);
            set_site(1, get_turn_x0() + x_offset, get_turn_y0(), Z_now[1]);
            set_site(2, get_turn_x1() - x_offset, get_turn_y1(), Z_now[2]);
            set_site(3, get_turn_x0() - x_offset, get_turn_y0(), Z_now[3]);
            wait_all_reach();

            // --- 腿1(右后)运动序列 ---------------------------------------------
            // a. 抬腿到安全高度
            set_site(1, get_turn_x0() + x_offset, get_turn_y0(), Z_now[1] + (z_up - z_default));
            wait_all_reach();

            // b. 移动到目标位置
            set_site(0, x_default + x_offset, y_start, Z_now[0]);
            set_site(1, x_default + x_offset, y_start, Z_now[1] + (z_up - z_default));
            set_site(2, x_default - x_offset, y_start + y_step, Z_now[2]);
            set_site(3, x_default - x_offset, y_start + y_step, Z_now[3]);
            wait_all_reach();

            // c. ⭐ 下落并触地检测
            Z_now[1] = z_up;
            while (FSR_Get(1)) {  // 悬空则继续下降
                Z_now[1] -= DETECT_STEP;
                set_site(1, x_default + x_offset, y_start, Z_now[1]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[1] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[1] -= SOFT_LANDING_OFFSET;
            set_site(1, x_default + x_offset, y_start, Z_now[1]);
            wait_all_reach();
            
            // e. 更新当前位置记录
            sst.site_now[1][2] = Z_now[1];
            
            // 等待腿稳定触地
            delay_ms(30);
            
        } else {
            // ==================== 相位2: 腿0(右前)&腿2(左前)移动 ====================
            
            // --- 腿0(右前)运动序列 ---------------------------------------------------
            // a. 抬腿到安全高度
            set_site(0, x_default + x_offset, y_start, Z_now[0] + (z_up - z_default));
            wait_all_reach();

            // b. 移动到转向位置
            set_site(0, get_turn_x0() + x_offset, get_turn_y0(), Z_now[0] + (z_up - z_default));
            set_site(1, get_turn_x1() + x_offset, get_turn_y1(), Z_now[1]);
            set_site(2, get_turn_x0() - x_offset, get_turn_y0(), Z_now[2]);
            set_site(3, get_turn_x1() - x_offset, get_turn_y1(), Z_now[3]);
            wait_all_reach();

            // c. ⭐ 下落并触地检测
            Z_now[0] = z_up;
            while (FSR_Get(0)) {  // 悬空则继续下降
                Z_now[0] -= DETECT_STEP;
                set_site(0, get_turn_x0() + x_offset, get_turn_y0(), Z_now[0]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[0] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[0] -= SOFT_LANDING_OFFSET;
            set_site(0, get_turn_x0() + x_offset, get_turn_y0(), Z_now[0]);
            wait_all_reach();
            
            // e. 更新当前位置记录
            sst.site_now[0][2] = Z_now[0];

            // --- 身体运动序列 ---------------------------------------------------
            // 移动到转向位置2
            set_site(0, get_turn_x0() - x_offset, get_turn_y0(), Z_now[0]);
            set_site(1, get_turn_x1() - x_offset, get_turn_y1(), Z_now[1]);
            set_site(2, get_turn_x0() + x_offset, get_turn_y0(), Z_now[2]);
            set_site(3, get_turn_x1() + x_offset, get_turn_y1(), Z_now[3]);
            wait_all_reach();

            // --- 腿2(左前)运动序列 ------------------------------------------------------
            // a. 抬腿到安全高度
            set_site(2, get_turn_x0() + x_offset, get_turn_y0(), Z_now[2] + (z_up - z_default));
            wait_all_reach();

            // b. 移动到目标位置
            set_site(0, x_default - x_offset, y_start + y_step, Z_now[0]);
            set_site(1, x_default - x_offset, y_start + y_step, Z_now[1]);
            set_site(2, x_default + x_offset, y_start, Z_now[2] + (z_up - z_default));
            set_site(3, x_default + x_offset, y_start, Z_now[3]);
            wait_all_reach();

            // c. ⭐ 下落并触地检测
            Z_now[2] = z_up;
            while (FSR_Get(2)) {  // 悬空则继续下降
                Z_now[2] -= DETECT_STEP;
                set_site(2, x_default + x_offset, y_start, Z_now[2]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[2] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[2] -= SOFT_LANDING_OFFSET;
            set_site(2, x_default + x_offset, y_start, Z_now[2]);
            wait_all_reach();
            
            // e. 更新当前位置记录
            sst.site_now[2][2] = Z_now[2];
            
            // 等待腿稳定触地
            delay_ms(30);
        }
    }
}



/*
 * 右转
 * 阻塞函数
 * 参数: step - 要转的步数
 */
void turn_right(unsigned int step) {
    move_speed = spot_turn_speed;
    while (step-- > 0) {
        if (sst.site_now[2][1] == y_start) {
            // 腿2&0移动
            set_site(2, x_default + x_offset, y_start, z_up);
            wait_all_reach();

            set_site(0, get_turn_x0() - x_offset, get_turn_y0(), z_default);
            set_site(1, get_turn_x1() - x_offset, get_turn_y1(), z_default);
            set_site(2, get_turn_x0() + x_offset, get_turn_y0(), z_up);
            set_site(3, get_turn_x1() + x_offset, get_turn_y1(), z_default);
            wait_all_reach();

            set_site(2, get_turn_x0() + x_offset, get_turn_y0(), z_default);
            wait_all_reach();

            set_site(0, get_turn_x0() + x_offset, get_turn_y0(), z_default);
            set_site(1, get_turn_x1() + x_offset, get_turn_y1(), z_default);
            set_site(2, get_turn_x0() - x_offset, get_turn_y0(), z_default);
            set_site(3, get_turn_x1() - x_offset, get_turn_y1(), z_default);
            wait_all_reach();

            set_site(0, get_turn_x0() + x_offset, get_turn_y0(), z_up);
            wait_all_reach();

            set_site(0, x_default + x_offset, y_start, z_up);
            set_site(1, x_default + x_offset, y_start, z_default);
            set_site(2, x_default - x_offset, y_start + y_step, z_default);
            set_site(3, x_default - x_offset, y_start + y_step, z_default);
            wait_all_reach();

            set_site(0, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        } else {
            // 腿1&3移动
            set_site(1, x_default + x_offset, y_start, z_up);
            wait_all_reach();

            set_site(0, get_turn_x1() + x_offset, get_turn_y1(), z_default);
            set_site(1, get_turn_x0() + x_offset, get_turn_y0(), z_up);
            set_site(2, get_turn_x1() - x_offset, get_turn_y1(), z_default);
            set_site(3, get_turn_x0() - x_offset, get_turn_y0(), z_default);
            wait_all_reach();

            set_site(1, get_turn_x0() + x_offset, get_turn_y0(), z_default);
            wait_all_reach();

            set_site(0, get_turn_x1() - x_offset, get_turn_y1(), z_default);
            set_site(1, get_turn_x0() - x_offset, get_turn_y0(), z_default);
            set_site(2, get_turn_x1() + x_offset, get_turn_y1(), z_default);
            set_site(3, get_turn_x0() + x_offset, get_turn_y0(), z_default);
            wait_all_reach();

            set_site(3, get_turn_x0() + x_offset, get_turn_y0(), z_up);
            wait_all_reach();

            set_site(0, x_default - x_offset, y_start + y_step, z_default);
            set_site(1, x_default - x_offset, y_start + y_step, z_default);
            set_site(2, x_default + x_offset, y_start, z_default);
            set_site(3, x_default + x_offset, y_start, z_up);
            wait_all_reach();

            set_site(3, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
    }
}

/*
 * 高度记忆步态（右转改版） 
 * 阻塞函数
 * 参数: step - 要转的步数
 * 
 * 腿编号说明：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
 * FSR_Get返回值：1=悬空，0=触地
 */
void height_memory_right(unsigned int step) {

    move_speed = spot_turn_speed;
    while (step-- > 0) {
        if (sst.site_now[2][1] == y_start) {
            // ==================== 相位1: 腿2(左前)&腿0(右前)移动 ====================
            
            // --- 腿2(左前)运动序列 ---------------------------------------------
            // a. 抬腿到安全高度
            set_site(2, x_default + x_offset, y_start, Z_now[2] + (z_up - z_default));
            wait_all_reach();

            // b. 移动到转向位置1（保持抬升高度）
            set_site(0, get_turn_x0() - x_offset, get_turn_y0(), Z_now[0]);
            set_site(1, get_turn_x1() - x_offset, get_turn_y1(), Z_now[1]);
            set_site(2, get_turn_x0() + x_offset, get_turn_y0(), Z_now[2] + (z_up - z_default));
            set_site(3, get_turn_x1() + x_offset, get_turn_y1(), Z_now[3]);
            wait_all_reach();

            // c. ⭐ 下落并触地检测
            Z_now[2] = z_up;
            while (FSR_Get(2)) {  // 悬空则继续下降
                Z_now[2] -= DETECT_STEP;
                set_site(2, get_turn_x0() + x_offset, get_turn_y0(), Z_now[2]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[2] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[2] -= SOFT_LANDING_OFFSET;
            set_site(2, get_turn_x0() + x_offset, get_turn_y0(), Z_now[2]);
            wait_all_reach();
            
            // e. 更新当前位置记录
            sst.site_now[2][2] = Z_now[2];

            // --- 身体运动序列 ---------------------------------------------
            // 移动到转向位置2
            set_site(0, get_turn_x0() + x_offset, get_turn_y0(), Z_now[0]);
            set_site(1, get_turn_x1() + x_offset, get_turn_y1(), Z_now[1]);
            set_site(2, get_turn_x0() - x_offset, get_turn_y0(), Z_now[2]);
            set_site(3, get_turn_x1() - x_offset, get_turn_y1(), Z_now[3]);
            wait_all_reach();

            // --- 腿0(右前)运动序列 ---------------------------------------------
            // a. 抬腿到安全高度
            set_site(0, get_turn_x0() + x_offset, get_turn_y0(), Z_now[0] + (z_up - z_default));
            wait_all_reach();

            // b. 移动到目标位置
            set_site(0, x_default + x_offset, y_start, Z_now[0] + (z_up - z_default));
            set_site(1, x_default + x_offset, y_start, Z_now[1]);
            set_site(2, x_default - x_offset, y_start + y_step, Z_now[2]);
            set_site(3, x_default - x_offset, y_start + y_step, Z_now[3]);
            wait_all_reach();

            // c. ⭐ 下落并触地检测
            Z_now[0] = z_up;
            while (FSR_Get(0)) {  // 悬空则继续下降
                Z_now[0] -= DETECT_STEP;
                set_site(0, x_default + x_offset, y_start, Z_now[0]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[0] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[0] -= SOFT_LANDING_OFFSET;
            set_site(0, x_default + x_offset, y_start, Z_now[0]);
            wait_all_reach();
            
            // e. 更新当前位置记录
            sst.site_now[0][2] = Z_now[0];
            
            // 等待腿稳定触地
            delay_ms(30);
            
        } else {
            // ==================== 相位2: 腿1(右后)&腿3(左后)移动 ====================
            
            // --- 腿1(右后)运动序列 ---------------------------------------------
            // a. 抬腿到安全高度
            set_site(1, x_default + x_offset, y_start, Z_now[1] + (z_up - z_default));
            wait_all_reach();

            // b. 移动到转向位置1
            set_site(0, get_turn_x1() + x_offset, get_turn_y1(), Z_now[0]);
            set_site(1, get_turn_x0() + x_offset, get_turn_y0(), Z_now[1] + (z_up - z_default));
            set_site(2, get_turn_x1() - x_offset, get_turn_y1(), Z_now[2]);
            set_site(3, get_turn_x0() - x_offset, get_turn_y0(), Z_now[3]);
            wait_all_reach();

            // c. ⭐ 下落并触地检测
            Z_now[1] = z_up;
            while (FSR_Get(1)) {  // 悬空则继续下降
                Z_now[1] -= DETECT_STEP;
                set_site(1, get_turn_x0() + x_offset, get_turn_y0(), Z_now[1]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[1] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[1] -= SOFT_LANDING_OFFSET;
            set_site(1, get_turn_x0() + x_offset, get_turn_y0(), Z_now[1]);
            wait_all_reach();
            
            // e. 更新当前位置记录
            sst.site_now[1][2] = Z_now[1];

            // --- 身体运动序列 ---------------------------------------------
            // 移动到转向位置2
            set_site(0, get_turn_x1() - x_offset, get_turn_y1(), Z_now[0]);
            set_site(1, get_turn_x0() - x_offset, get_turn_y0(), Z_now[1]);
            set_site(2, get_turn_x1() + x_offset, get_turn_y1(), Z_now[2]);
            set_site(3, get_turn_x0() + x_offset, get_turn_y0(), Z_now[3]);
            wait_all_reach();

            // --- 腿3(左后)运动序列 ---------------------------------------------
            // a. 抬腿到安全高度
            set_site(3, get_turn_x0() + x_offset, get_turn_y0(), Z_now[3] + (z_up - z_default));
            wait_all_reach();

            // b. 移动到目标位置
            set_site(0, x_default - x_offset, y_start + y_step, Z_now[0]);
            set_site(1, x_default - x_offset, y_start + y_step, Z_now[1]);
            set_site(2, x_default + x_offset, y_start, Z_now[2]);
            set_site(3, x_default + x_offset, y_start, Z_now[3] + (z_up - z_default));
            wait_all_reach();

            // c. ⭐ 下落并触地检测
            Z_now[3] = z_up;
            while (FSR_Get(3)) {  // 悬空则继续下降
                Z_now[3] -= DETECT_STEP;
                set_site(3, x_default + x_offset, y_start, Z_now[3]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[3] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[3] -= SOFT_LANDING_OFFSET;
            set_site(3, x_default + x_offset, y_start, Z_now[3]);
            wait_all_reach();
            
            // e. 更新当前位置记录
            sst.site_now[3][2] = Z_now[3];
            
            // 等待腿稳定触地
            delay_ms(30);
        }
    }
}


/*
 * 前进
 * 阻塞函数
 * 参数: step - 要转的步数
 */
void step_forward(unsigned int step) {
    if (sst.site_now[2][0] == x_start && sst.site_now[0][0] == x_start || sst.site_now[1][0] == x_start&& sst.site_now[3][0] == x_start) {
        step_zy_switch_qh();
    } 
    while (step-- > 0) {
        if (sst.site_now[2][1] == y_start) {//判断腿2的位置是否符合前进的需求，处于0为
            // 腿2&1移动
            move_speed = leg_move_speed;
            set_site(2, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site(2, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site(2, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site(0, x_default + x_offset, y_start, z_default);
            set_site(1, x_default + x_offset, y_start + 2 * y_step, z_default);
            set_site(2, x_default - x_offset, y_start + y_step, z_default);
            set_site(3, x_default - x_offset, y_start + y_step, z_default);
            wait_all_reach();

            move_speed = leg_move_speed;
            set_site(1, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site(1, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site(1, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        } else {
            // 腿0&3移动
            move_speed = leg_move_speed;
            set_site(0, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site(0, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site(0, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site(0, x_default - x_offset, y_start + y_step, z_default);
            set_site(1, x_default - x_offset, y_start + y_step, z_default);
            set_site(2, x_default + x_offset, y_start, z_default);
            set_site(3, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();

            move_speed = leg_move_speed;
            set_site(3, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site(3, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site(3, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
    }
}


/*
 * 高度记忆步态（前进改版）
 * 阻塞函数
 * 参数: step - 要转的步数
 * 
 * 腿编号说明：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
 * 运动顺序：右前(0) → 身体前移 → 左后(3)  或  左前(2) → 身体前移 → 右后(1)
 * FSR_Get返回值：非0=悬空，0=触地
 */
void height_memory_forward(unsigned int step) {
   
    while (step-- > 0) {
        if (sst.site_now[0][1] == y_start) {//判断腿0的位置是否符合前进的需求，处于0为
            // ==================== 第1步：右前腿(0)移动 ====================
            move_speed = leg_move_speed;
            
            // a. 抬腿到安全高度（基于记忆高度）
            set_site(0, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            
            // b. Y方向前移（保持抬升高度）
            set_site(0, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            
            // c. ⭐ 下落并触地检测（关键部分）
            // FSR_Get返回1表示悬空，返回0表示触地
            Z_now[0] = z_up;
            while (FSR_Get(0)) {  // 悬空则继续下降
                Z_now[0] -= DETECT_STEP;  // 更新记忆高度
                set_site(0, x_default + x_offset, y_start + 2 * y_step, Z_now[0]);
                wait_all_reach();

                delay_ms(DETECT_DELAY);  // 给FSR响应时间
                // 安全检查：防止过度下降
                if (Z_now[0] < Z_MIN_LIMIT) {
                    break;  // 达到最小高度限制，强制停止
                }
            }
            
            // d. 触地后微调（确保稳定支撑）
            Z_now[0] -= SOFT_LANDING_OFFSET;
            set_site(0, x_default + x_offset, y_start + 2 * y_step, Z_now[0]);
            wait_all_reach();
            
            // 等待腿稳定触地
            delay_ms(30);

            // ==================== 第2步：身体前移 ====================
            move_speed = body_move_speed;
            set_site(0, x_default - x_offset, y_start + y_step, Z_now[0]);
            set_site(1, x_default - x_offset, y_start + y_step, Z_now[1]);
            set_site(2, x_default + x_offset, y_start, Z_now[2]);
            set_site(3, x_default + x_offset, y_start + 2 * y_step, Z_now[3]);
            wait_all_reach();
            
            // 等待身体稳定
            delay_ms(30);

            // ==================== 第3步：左后腿(3)移动 ====================
            move_speed = leg_move_speed;
            
            // a. 抬腿到安全高度
            set_site(3, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            
            // b. Y方向前移
            set_site(3, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            
            // c. ⭐ 下落并触地检测
            Z_now[3] = z_up;
            while (FSR_Get(3)) {  // 悬空则继续下降
                Z_now[3] -= DETECT_STEP;
                set_site(3, x_default + x_offset, y_start, Z_now[3]);
                wait_all_reach();

                delay_ms(DETECT_DELAY);
                if (Z_now[3] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[3] -= SOFT_LANDING_OFFSET;
            set_site(3, x_default + x_offset, y_start , Z_now[3]);
            wait_all_reach();
            
            // 等待腿稳定触地
            delay_ms(30);

        } else {

            // ==================== 第4步：左前腿(2)移动 ====================
            move_speed = leg_move_speed;
            
            // a. 抬腿到安全高度
            set_site(2, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            
            // b. Y方向前移
            set_site(2, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            
            // c. ⭐ 下落并触地检测
            Z_now[2] = z_up;
            while (FSR_Get(2)) {  // 悬空则继续下降
                Z_now[2] -= DETECT_STEP;
                set_site(2, x_default + x_offset, y_start + 2 * y_step, Z_now[2]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[2] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[2] -= SOFT_LANDING_OFFSET;
            set_site(2, x_default + x_offset, y_start + 2 * y_step, Z_now[2]);
            wait_all_reach();
            
            // 等待腿稳定触地
            delay_ms(30);

            // ==================== 第5步：身体前移 ====================
            move_speed = body_move_speed;
            set_site(0, x_default + x_offset, y_start, Z_now[0]);
            set_site(1, x_default + x_offset, y_start + 2 * y_step, Z_now[1]);
            set_site(2, x_default - x_offset, y_start + y_step, Z_now[2]);
            set_site(3, x_default - x_offset, y_start + y_step, Z_now[3]);
            wait_all_reach();
            
            // 等待身体稳定
            delay_ms(30);

            // ==================== 第6步：右后腿(1)移动 ====================
            move_speed = leg_move_speed;
            
            // a. 抬腿到安全高度
            set_site(1, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            
            // b. Y方向前移
            set_site(1, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            
            // c. ⭐ 下落并触地检测
            Z_now[1] = z_up;
            while (FSR_Get(1)) {  // 悬空则继续下降
                Z_now[1] -= DETECT_STEP;
                set_site(1, x_default + x_offset, y_start, Z_now[1]);
                wait_all_reach();
                delay_ms(DETECT_DELAY);
                
                if (Z_now[1] < Z_MIN_LIMIT) {
                    break;
                }
            }
            
            // d. 触地后微调
            Z_now[1] -= SOFT_LANDING_OFFSET;
            set_site(1, x_default + x_offset, y_start, Z_now[1]);
            wait_all_reach();
            
            // 等待腿稳定触地
            delay_ms(30);
        }
    }
}


// --- PID 控制相关定义开始 (如果项目中已有请忽略此部分) ---
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float last_error;
    float integral;
    float max_integral; // 积分限幅
} PID_Controller;

// 声明PID控制器变量
static PID_Controller pitch_pid;
static PID_Controller roll_pid;

// PID控制器初始化函数
void PID_Init(void) {
    pitch_pid.Kp = 10.0f;
    pitch_pid.Ki = 0.0f;
    pitch_pid.Kd = 5.0f;
    pitch_pid.last_error = 0.0f;
    pitch_pid.integral = 0.0f;
    pitch_pid.max_integral = 50.0f;
    
    roll_pid.Kp = 10.0f;
    roll_pid.Ki = 0.0f;
    roll_pid.Kd = 0.0f;
    roll_pid.last_error = 0.0f;
    roll_pid.integral = 0.0f;
    roll_pid.max_integral = 50.0f;
}

/**
 * @brief 重置PID控制器的状态
 * 
 * 将PID控制器的历史误差和积分项清零，用于重新初始化控制器状态。
 * 
 * @param pid PID控制器指针，指向需要重置的PID控制器结构体
 */
void PID_Reset(PID_Controller *pid) {
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
}

float PID_Calculate(PID_Controller *pid, float error, float dt) {
    // 声明所有变量在函数开头
    float P, I, D;
    float derivative;
    
    // 比例项
    P = pid->Kp * error;
    
    // 积分项 (带限幅)
    pid->integral += error * dt;
    if (pid->integral > pid->max_integral) pid->integral = pid->max_integral;
    if (pid->integral < -pid->max_integral) pid->integral = -pid->max_integral;
    I = pid->Ki * pid->integral;
    
    // 微分项
    derivative = (error - pid->last_error) / dt;
    D = pid->Kd * derivative;
    
    pid->last_error = error;
    
    return P + I + D;
}
// --- PID 控制相关定义结束 ---


/**
  * @brief  自平衡控制 - PID版本（快速稳定，抑制超调）
  * @param  Pitch: 俯仰角（度），向前为负，向后为正
  * @param  Roll: 横滚角（度），向左为负，向右为正
  * @retval 无
  * @note   使用PID控制器实现快速稳定的平衡调节
  *         核心改进：
  *         1. PID控制替代纯比例控制，抑制超调和振荡
  *         2. 积分限幅防止积分饱和
  *         3. 微分项抑制变化率，提高稳定性
  *         
  *         腿编号：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
  */
void Balance_Control_PID(float Pitch, float Roll) {
    int i;
    float pitch_output, roll_output;
    float dz[4];
    const float DT = 0.05f;  // 采样时间50ms（根据主循环频率调整）
    
    /* 死区判断：±2°内不调整（减小死区提高灵敏度） */
    if (fabs(Pitch) < 2.0f && fabs(Roll) < 2.0f) {
        /* 在死区内时重置PID积分项，避免累积 */
        PID_Reset(&pitch_pid);
        PID_Reset(&roll_pid);
        return;
    }
    
    /* 计算PID输出（单位：角度补偿量） */
    pitch_output = PID_Calculate(&pitch_pid, Pitch, DT);
    roll_output = PID_Calculate(&roll_pid, Roll, DT);
    
    /* 将PID输出转换为每条腿的高度调整量（单位：mm） */
    /* 原则：哪边低就抬高哪边 */
    /* 腿编号：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH) */
    dz[3] = (-pitch_output + roll_output) * 1.0f;   // 左后
    dz[1] = (-pitch_output - roll_output) * 1.0f;   // 右后
    dz[2] = (+pitch_output + roll_output) * 1.0f;   // 左前
    dz[0] = (+pitch_output - roll_output) * 1.0f;   // 右前
    
    /* 应用调整到期望位置 */
    for (i = 0; i < 4; i++) {
        float new_z = sst.site_now[i][2] + dz[i];
        
        /* Z轴硬性限位 */
        if (new_z > -40.0f) new_z = -40.0f;
        if (new_z < -95.0f) new_z = -95.0f;

        move_speed = 8;
        set_site(i, KEEP, KEEP, new_z);

        // Z_now[i] = new_z;  // 更新记忆高度
    }
    
    /* 非阻塞：依赖servos_service逐步执行 */
    servos_service();
}

/**
  * @brief  自平衡控制 - 简化版 - [已废弃，被PID版本替换]
  * @param  Pitch: 俯仰角（度），向前为负，向后为正
  * @param  Roll: 横滚角（度），向左为负，向右为正
  * @retval 无
  * @note   核心思想：通过调整四条腿的相对高度差来校正姿态
  *         保持所有腿始终触地，不改变绝对高度基准
  *         
  *         腿编号：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
  */
void Balance_Control(float Pitch, float Roll) {
    int i;
    float pitch_rad, roll_rad;
    float dz[4];
    float max_adjust, min_adjust;
    float avg_adjust;  // 移到函数开头声明
    const float MAX_SINGLE_ADJUST = 20.0f;  // 单腿最大调整8mm
    
    // 死区判断：±2°内不调整
    if (fabs(Pitch) < 2.0f && fabs(Roll) < 2.0f) {
        return;
    }
    
    // 角度转弧度
    pitch_rad = Pitch * 3.14159f / 180.0f;
    roll_rad = Roll * 3.14159f / 180.0f;
    
    // 计算每条腿的相对调整量（单位：mm）
    // 原则：哪边低就抬高哪边
    // 腿编号：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
    dz[3] = (-pitch_rad + roll_rad) * 70.0f;   //左后
    dz[1] = (-pitch_rad - roll_rad) * 70.0f;   //右后
    dz[2] = (+pitch_rad + roll_rad) * 70.0f;   //左前
    dz[0] = (+pitch_rad - roll_rad) * 70.0f;   //右前
    
    // 找出最大和最小调整量
    max_adjust = dz[0];
    min_adjust = dz[0];
    for (i = 1; i < 4; i++) {
        if (dz[i] > max_adjust) max_adjust = dz[i];
        if (dz[i] < min_adjust) min_adjust = dz[i];
    }
    
    // 归一化：确保总调整量为0（保持重心稳定）
    // 将所有腿的调整量减去平均值
    avg_adjust = (max_adjust + min_adjust) / 2.0f;
    for (i = 0; i < 4; i++) {
        dz[i] -= avg_adjust;
    }
    
    
    // 限制单次最大调整量（防止突变）
    
    for (i = 0; i < 4; i++) {
        if (dz[i] > MAX_SINGLE_ADJUST) dz[i] = MAX_SINGLE_ADJUST;
        if (dz[i] < -MAX_SINGLE_ADJUST) dz[i] = -MAX_SINGLE_ADJUST;
    }
    
    // 应用调整到期望位置
    for (i = 0; i < 4; i++) {
        float new_z = sst.site_now[i][2] + dz[i];
        // float new_z = Z_now[i] + dz[i];//特殊地形调整
        
        // Z轴硬性限位
        if (new_z > -40.0f) new_z = -40.0f;
        if (new_z < -95.0f) new_z = -95.0f;

        move_speed= 4;
        set_site(i, KEEP, KEEP, new_z);
    }
    
    // 等待到达目标位置
    // wait_all_reach();
        servos_service();
    
}


/**
 * @brief  智能自适应平衡控制（融合FSR检测+单腿独立调节）
 * @param  Pitch: 俯仰角（度），向前为负，向后为正
 * @param  Roll: 横滚角（度），向左为负，向右为正
 * @retval 无
 * @note   核心特性：
 *         1. 单腿独立调节，避免对角线耦合导致的过度调整
 *         2. 结合FSR实时触地检测，确保不失去支撑
 *         3. 智能判断：已触地的腿进行平衡调整，悬空的腿优先触地
 *         
 *         腿编号：0=右前(RF), 2=左前(LF), 1=右后(RH), 3=左后(LH)
 */
void Smart_Adaptive_Balance(float Pitch, float Roll) {
    int i;
    float pitch_output, roll_output;
    float dz[4];
    float target_z ,current_z;
    const float DT = 0.05f;  // 采样时间50ms（根据主循环频率调整）
    
    /* 死区判断：±2°内不调整 */
    if (fabs(Pitch) < 2.0f && fabs(Roll) < 2.0f) {
        /* 在死区内时重置PID积分项，避免累积 */
        PID_Reset(&pitch_pid);
        PID_Reset(&roll_pid);
        return;
    }
    
    /* 计算PID输出（单位：角度补偿量） */
    pitch_output = PID_Calculate(&pitch_pid, Pitch, DT);
    roll_output = PID_Calculate(&roll_pid, Roll, DT);
    
    /* 
     * 单腿独立调整策略：
     * 每条腿根据自身位置和姿态误差独立计算调整量
     * 原则：哪边低就抬高哪边
     * 
     * 腿编号说明：
     * 0=右前(RF): 需要抵抗前倾(+pitch)和右倾(-roll)
     * 2=左前(LF): 需要抵抗前倾(+pitch)和左倾(+roll)
     * 1=右后(RH): 需要抵抗后倾(-pitch)和右倾(-roll)
     * 3=左后(LH): 需要抵抗后倾(-pitch)和左倾(+roll)
     */
    dz[0] = (+pitch_output - roll_output) * 1.0f;   // 右前 (RF)
    dz[2] = (+pitch_output + roll_output) * 1.0f;   // 左前 (LF)
    dz[1] = (-pitch_output - roll_output) * 1.0f;   // 右后 (RH)
    dz[3] = (-pitch_output + roll_output) * 1.0f;   // 左后 (LH)
    
    /* 智能应用调整到期望位置 */
    for (i = 0; i < 4; i++) {
        uint8_t is_touching = !FSR_Get(i);  // FSR返回0表示触地，取反后1=触地, 0=悬空
        current_z = sst.site_now[i][2];
        target_z = current_z + dz[i];
        
        if (is_touching) {
            /* 
             * 已触地的腿：进行平衡调整 
             * 这是稳定支撑的腿，可以安全地调整高度来校正姿态
             */
            
            /* Z轴硬性限位：防止超出机械范围 */
            if (target_z > -40.0f) target_z = -40.0f;   // 最高限制
            if (target_z < -95.0f) target_z = -95.0f;   // 最低限制
            
            move_speed = 8;  // 使用较快的响应速度
            set_site(i, KEEP, KEEP, target_z);
            
        } else {
            /* 
             * 悬空的腿：优先触地，暂不进行平衡调整
             * 这可能是因为：
             * 1. 正在执行步态动作（抬腿移动）
             * 2. 地面不平导致暂时悬空
             * 
             * 策略：轻微向下调整，加速触地过程
             */
            target_z = current_z - 2.0f;  // 缓慢下降2mm
            
            /* 安全检查：防止过度下降 */
            #ifndef Z_MIN_LIMIT
            #define Z_MIN_LIMIT -95.0f
            #endif
            
            if (target_z < Z_MIN_LIMIT) {
                target_z = Z_MIN_LIMIT;
            }

            move_speed = 4;  // 使用较慢的速度，避免冲击
            set_site(i, KEEP, KEEP, target_z);
        }
    }
    // Z_now[i] = target_z;  // 更新记忆高度
    /* 非阻塞执行：依赖servos_service逐步执行 */
    servos_service();
}




/*
 * 后退
 * 阻塞函数
 * 参数: step - 要转的步数
 */
void step_back(unsigned int step) {
    if (sst.site_now[2][0] == x_start && sst.site_now[0][0] == x_start || sst.site_now[3][0] == x_start&& sst.site_now[1][0] == x_start) {
        step_zy_switch_qh();
    } 
    while (step-- > 0) {
        if (sst.site_now[3][1] == y_start) {
            // 腿3&0移动
            move_speed = leg_move_speed;
            set_site(3, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site(3, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site(3, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site(0, x_default + x_offset, y_start + 2 * y_step, z_default);
            set_site(1, x_default + x_offset, y_start, z_default);
            set_site(2, x_default - x_offset, y_start + y_step, z_default);
            set_site(3, x_default - x_offset, y_start + y_step, z_default);
            wait_all_reach();

            move_speed = leg_move_speed;
            set_site(0, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site(0, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site(0, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        } else {
            // 腿1&2移动
            move_speed = leg_move_speed;
            set_site(1, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site(1, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site(1, x_default + x_offset, y_start + 2 * y_step, z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site(0, x_default - x_offset, y_start + y_step, z_default);
            set_site(1, x_default - x_offset, y_start + y_step, z_default);
            set_site(2, x_default + x_offset, y_start + 2 * y_step, z_default);
            set_site(3, x_default + x_offset, y_start, z_default);
            wait_all_reach();

            move_speed = leg_move_speed;
            set_site(2, x_default + x_offset, y_start + 2 * y_step, z_up);
            wait_all_reach();
            set_site(2, x_default + x_offset, y_start, z_up);
            wait_all_reach();
            set_site(2, x_default + x_offset, y_start, z_default);
            wait_all_reach();
        }
    }
}

/*
 * 左移
 * 阻塞函数
 * 参数: step - 要移动的步数
 */
void step_left(unsigned int step) {
    if (sst.site_now[2][1] == y_start && sst.site_now[3][1] == y_start || sst.site_now[0][1] == y_start && sst.site_now[1][1] == y_start) {
        step_qh_switch_zy();
    }  
    while (step-- > 0) {
        if (sst.site_now[3][0] == x_start) { // 判断腿3的位置是否符合左移需求
            // 腿3&0移动
            move_speed = leg_move_speed;
            set_site(3, x_start, y_default, z_up);
            wait_all_reach();
            set_site(3, x_start + 2 * x_step, y_default , z_up);
            wait_all_reach();
            set_site(3, x_start + 2 * x_step, y_default , z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site(0, x_start + 2 * x_step, y_default, z_default);
            set_site(1, x_start + x_step, y_default , z_default);
            set_site(2, x_start, y_default , z_default);
            set_site(3, x_start + x_step, y_default, z_default);
            wait_all_reach();

            move_speed = leg_move_speed;
            set_site(0, x_start + 2 * x_step, y_default, z_up);
            wait_all_reach();
            set_site(0, x_start, y_default, z_up);
            wait_all_reach();
            set_site(0, x_start, y_default, z_default);
            wait_all_reach();
        } else {
            // 腿1&2移动
            move_speed = leg_move_speed;
            set_site(2, x_start, y_default, z_up);
            wait_all_reach();
            set_site(2, x_start + 2 * x_step, y_default , z_up);
            wait_all_reach();
            set_site(2, x_start + 2 * x_step, y_default , z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site(0, x_start + x_step, y_default, z_default);
            set_site(1, x_start + 2 * x_step, y_default , z_default);
            set_site(2, x_start + x_step, y_default , z_default);
            set_site(3, x_start, y_default, z_default);
            wait_all_reach();

            move_speed = leg_move_speed;
            set_site(1, x_start + 2 * x_step, y_default, z_up);
            wait_all_reach();
            set_site(1, x_start, y_default, z_up);
            wait_all_reach();
            set_site(1, x_start, y_default, z_default);
            wait_all_reach();
        }
    }
}

/*
 * 右移
 * 阻塞函数
 * 参数: step - 要移动的步数
 */
void step_right(unsigned int step) {
    if (sst.site_now[2][1] == y_start && sst.site_now[3][1] == y_start || sst.site_now[0][1] == y_start && sst.site_now[1][1] == y_start) {
        step_qh_switch_zy();
    }  
    while (step-- > 0) {
        if (sst.site_now[1][0] == x_start) { // 判断腿2的位置是否符合右移需求
             // 腿3&0移动
            move_speed = leg_move_speed;
            set_site(1, x_start, y_default, z_up);
            wait_all_reach();
            set_site(1, x_start + 2 * x_step, y_default , z_up);
            wait_all_reach();
            set_site(1, x_start + 2 * x_step, y_default , z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site(0, x_start, y_default, z_default);
            set_site(1, x_start + x_step, y_default , z_default);
            set_site(2, x_start + 2 * x_step, y_default , z_default);
            set_site(3, x_start + x_step, y_default, z_default);
            wait_all_reach();

            move_speed = leg_move_speed;
            set_site(2, x_start + 2 * x_step, y_default, z_default);
            wait_all_reach();
            set_site(2, x_start, y_default, z_up);
            wait_all_reach();
            set_site(2, x_start, y_default, z_default);
            wait_all_reach();
        } else {
            // 腿1&2移动
            move_speed = leg_move_speed;
            set_site(0, x_start, y_default, z_up);
            wait_all_reach();
            set_site(0, x_start + 2 * x_step, y_default , z_up);
            wait_all_reach();
            set_site(0, x_start + 2 * x_step, y_default , z_default);
            wait_all_reach();

            move_speed = body_move_speed;
            set_site(0, x_start + x_step, y_default, z_default);
            set_site(1, x_start, y_default , z_default);
            set_site(2, x_start + x_step, y_default , z_default);
            set_site(3, x_start + 2 * x_step, y_default, z_default);
            wait_all_reach();

            move_speed = leg_move_speed;
            set_site(3, x_start + 2 * x_step, y_default, z_up);
            wait_all_reach();
            set_site(3, x_start, y_default, z_up);
            wait_all_reach();
            set_site(3, x_start, y_default, z_default);
            wait_all_reach();
        }
    }
}


//重心向左移动
void body_left(int i) {
    set_site(0, sst.site_now[0][0] + i, KEEP, KEEP);
    set_site(1, sst.site_now[1][0] + i, KEEP, KEEP);
    set_site(2, sst.site_now[2][0] - i, KEEP, KEEP);
    set_site(3, sst.site_now[3][0] - i, KEEP, KEEP);
    wait_all_reach();
}

//重心向右移动
void body_right(int i) {
    set_site(0, sst.site_now[0][0] - i, KEEP, KEEP);
    set_site(1, sst.site_now[1][0] - i, KEEP, KEEP);
    set_site(2, sst.site_now[2][0] + i, KEEP, KEEP);
    set_site(3, sst.site_now[3][0] + i, KEEP, KEEP);
    wait_all_reach();
}

//重心向前移动
void body_forward(int i) {
    set_site(0, KEEP, sst.site_now[0][1] - i, KEEP);
    set_site(1, KEEP, sst.site_now[1][1] + i, KEEP);
    set_site(2, KEEP, sst.site_now[2][1] - i, KEEP);
    set_site(3, KEEP, sst.site_now[3][1] + i, KEEP);
    wait_all_reach();
}

//重心向后移动
void body_back(int i) {
    set_site(0, KEEP, sst.site_now[0][1] + i, KEEP);
    set_site(1, KEEP, sst.site_now[1][1] - i, KEEP);
    set_site(2, KEEP, sst.site_now[2][1] + i, KEEP);
    set_site(3, KEEP, sst.site_now[3][1] - i, KEEP);
    wait_all_reach();
}


// 重心向上移动
void body_up(int i) {
    set_site(0, KEEP, KEEP, sst.site_now[0][2] - i);
    set_site(1, KEEP, KEEP, sst.site_now[1][2] + i);
    set_site(2, KEEP, KEEP, sst.site_now[2][2] - i);
    set_site(3, KEEP, KEEP, sst.site_now[3][2] + i);
    wait_all_reach();
}

// 重心向下移动
void body_down(int i) {
    set_site(0, KEEP, KEEP, sst.site_now[0][2] + i);
    set_site(1, KEEP, KEEP, sst.site_now[1][2] - i);
    set_site(2, KEEP, KEEP, sst.site_now[2][2] + i);
    set_site(3, KEEP, KEEP, sst.site_now[3][2] - i);
    wait_all_reach();
}


// 动作命令处理
void action_cmd(void) {
    int n_step = 1;  // 默认每步1次
    servos_cmd(ly_signal, n_step);
}

// 伺服电机命令处理
void servos_cmd(int action_mode, int n_step) {
    switch (action_mode) {
        case 1:
            if (!is_stand())
                stand();
            step_forward(n_step);//前进
            break;

        case 5:
            if (!is_stand())
                stand();
            step_back(n_step);//后退
            break;

        case 7:
            if (!is_stand())
                stand();
            step_left(n_step);//左平移
            break;

        case 3:
            if (!is_stand())
                stand();
            step_right(n_step);//右平移
            break;

        case 8:
            if (!is_stand())
                stand();
            turn_left(n_step);//左转
            break;

        case 2:
            if (!is_stand())
                stand();
            turn_right(n_step);//右转
            break;

        case 0x10:
            b_init();
            break;

        case 0x11:
            sit();
            break;
            
        case 0x12:
            stand();
            break;

        case 0x20:
            step_start();
            break;

        case 0x21:
            height_memory_forward(n_step); //测试动作1
            break;

        case 0x22:
            height_memory_left(n_step); //测试动作2
            break;

        case 0x23:
            height_memory_right(n_step); //测试动作3
            break;

        default:
            break;
    }
}
