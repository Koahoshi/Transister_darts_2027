#include "Reload.h"

/* 换弹测试参数 (后续接真实换弹状态机时替换) */
#define RELOAD_STEP_DEG   1.07f    /* 每次转动弧度 */
#define RELOAD_KP         1.5f   /* MIT 位置增益 (范围 0~500) */
#define RELOAD_KD         0.3f     /* MIT 速度阻尼 (范围 0~5) */

/**
 * @brief 换弹机构初始化: 使能 6220 电机
 */
void Gimbal_Init(void)
{
    G6220_Enable();   /* 使能成功后电机指示灯由红变绿 */
}

/**
 * @brief 换弹流程 (测试版: 每次调用让 6220 正转 60°)
 *
 * @note  发射指令暂由 freertos 每 5s 调用本函数一次。
 *        这里只写控制输出 G6220s_Row.outXxx, 真正的 CAN 发送由
 *        Robot_Control 每 2ms 完成, 无需在此发送。
 */
void Reload(void)
{


    /* 写入 MIT 控制输出 (位置用弧度, 与 G6220_setParameter 口径一致) */
    G6220s_Row.outPosition = RELOAD_STEP_DEG;
    G6220s_Row.outSpeed    = 0.0f;
    G6220s_Row.outKp       = RELOAD_KP;
    G6220s_Row.outKd       = RELOAD_KD;
    G6220s_Row.outTorque   = 0.0f;
    
}
