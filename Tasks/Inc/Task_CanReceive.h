/**
 * @file Task_CanReceive.h
 * @author MOON
 * @brief
 * @version 0.1
 * @date 2023-08-07
 *
 * @copyright Copyright (c) 2021
 *
 */
#ifndef __TASK_CANMSG_H
#define __TASK_CANMSG_H

#include "cmsis_os.h"
#include "queue.h"
#include "Extern_Handles.h"
#include "BSP_CAN.h"

#include "G6220_Motor.h"
#include "M6020_Motor.h"
#include "M2006_Motor.h"
#include "M3508_Motor.h"




void Can1Receives(void const *argument);
void Can2Receives(void const *argument);

#endif /*__TASK_CANMSG_H*/
