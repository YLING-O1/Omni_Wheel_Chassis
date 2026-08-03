//
// Created by 34285 on 2026/6/4.
//

#ifndef DRV_CAN_H
#define DRV_CAN_H

#include <stdbool.h>

#include "stm32h7xx_hal.h"
#include "drv_math.h"

#define RPM_TO_RADPS (2.0f * PI / 60.0f)

#ifndef CAN_GET_CURRENT_TIMESTAMP
#define CAN_GET_CURRENT_TIMESTAMP() ((uint64_t)HAL_GetTick())
#endif

/**
 * @brief 电机状态枚举类型
 *
 */
typedef enum
{
    RM_Motor_Status_Disable = 0,
    RM_Motor_Status_Enable
}Enum_RM_Motor_Status;

/**
 * @brief 电机ID枚举类型
 * @attention M3508:201~204, M2006:205~208, GM6020:209~20B, 也可根据需求重新定义
 *
 */
typedef enum
{
    RM_Motor_ID_UNDEFINED = 0,
    RM_Motor_ID_0x201,
    RM_Motor_ID_0x202,
    RM_Motor_ID_0x203,
    RM_Motor_ID_0x204,
    RM_Motor_ID_0x205,
    RM_Motor_ID_0x206,
    RM_Motor_ID_0x207,
    RM_Motor_ID_0x208,
    RM_Motor_ID_0x209,
    RM_Motor_ID_0x20A,
    RM_Motor_ID_0x20B
}Enum_RM_Motor_ID;

/**
 * @brief CAN电机的ID分配情况
 *
 */
typedef enum
{
    RM_Motor_ID_Status_FREE = 0,
    RM_Motor_ID_Status_ALLOCATED
}Enum_RM_Motor_ID_Allocated_Status;

/**
 * @brief 电机控制方式
 *
 */
typedef enum
{
    Control_Method_OPENLOOP = 0,
    Control_Method_VOLTAGE,
    Control_Method_CURRENT,
    Control_Method_TORQUE,
    Control_Method_OMEGA,
    Control_Method_ANGLE
}Enum_Control_Method;

/**
 * @brief CAN通信单帧接收数据结构体
 */
typedef struct
{
    FDCAN_RxHeaderTypeDef Rx_Header;
    uint8_t Rx_Data[64];
} Struct_CAN_Rx_Frame;

/**
 * @brief CAN通信接收回调函数数据类型
 *
 */
typedef void (*CAN_Call_Back)(Struct_CAN_Rx_Frame*);

/**
 * @brief CAN总线管理对象结构体
 *
 */
typedef struct
{
    FDCAN_HandleTypeDef *CAN_Handler;
    Struct_CAN_Rx_Frame Rx_Frame;
    CAN_Call_Back Callback_Function;
    uint64_t Rx_Timestamp;
} Struct_CAN_Manage_Object;

extern volatile bool init_finished;

extern Struct_CAN_Manage_Object CAN1_Manage_Object;
extern Struct_CAN_Manage_Object CAN2_Manage_Object;
extern Struct_CAN_Manage_Object CAN3_Manage_Object;

void FDCAN_Filter_Config(FDCAN_HandleTypeDef *hfdcan, uint8_t index, uint8_t type, uint32_t id1, uint32_t id2);
void CAN_Init(FDCAN_HandleTypeDef *hfdcan, CAN_Call_Back Callback_Function);
uint8_t CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *Data, uint32_t Length);

void TIM_100us_CAN_PeriodElapsedCallback(void);
void TIM_1ms_CAN_PeriodElapsedCallback(void);
uint8_t *Allocate_Tx_Data(FDCAN_HandleTypeDef *hfdcan, Enum_RM_Motor_ID Motor_ID);

#endif
