/**
 * @file drv_can.c
 * @author HLY
 *
 * @date 适用于STM32H7xx系列的CAN通信驱动
 */

#include "drv_can.h"

Struct_CAN_Manage_Object CAN1_Manage_Object = {0};
Struct_CAN_Manage_Object CAN2_Manage_Object = {0};
Struct_CAN_Manage_Object CAN3_Manage_Object = {0};

//CAN通信发送缓冲区
uint8_t CAN1_0x200_Tx_Data[8];
uint8_t CAN1_0x1FF_Tx_Data[8];
uint8_t CAN1_0x2FF_Tx_Data[8];
uint8_t CAN1_0x1FE_Tx_Data[8];
uint8_t CAN1_0x2FE_Tx_Data[8];

uint8_t CAN2_0x200_Tx_Data[8];
uint8_t CAN2_0x1FF_Tx_Data[8];
uint8_t CAN2_0x2FF_Tx_Data[8];
uint8_t CAN2_0x1FE_Tx_Data[8];
uint8_t CAN2_0x2FE_Tx_Data[8];

uint8_t CAN3_0x200_Tx_Data[8];
uint8_t CAN3_0x1FF_Tx_Data[8];
uint8_t CAN3_0x2FF_Tx_Data[8];
uint8_t CAN3_0x1FE_Tx_Data[8];
uint8_t CAN3_0x2FE_Tx_Data[8];

static Struct_CAN_Manage_Object *CAN_Get_Manage_Object(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan == NULL)
    {
        return NULL;
    }

    if (hfdcan->Instance == FDCAN1)
    {
        return &CAN1_Manage_Object;
    }

    if (hfdcan->Instance == FDCAN2)
    {
        return &CAN2_Manage_Object;
    }

    if (hfdcan->Instance == FDCAN3)
    {
        return &CAN3_Manage_Object;
    }

    return NULL;
}

/**
 * @brief 配置CAN的滤波器
 *
 * @param hfdcan FDCAN句柄
 * @param index 滤波器编号索引
 * @param type 滤波器类型,FDCAN_FILTER_RANGE(范围模式)，
 *                      FDCAN_FILTER_DUAL(双ID模式)，
 *                      FDCAN_FILTER_MASK(掩码模式)，
 *                      FDCAN_FILTER_RANGE_NO_EIDM(不应用全局扩展 ID 掩码的范围模式)
 * @param id1 ID参数1
 * @param id2 ID参数2
 */
void FDCAN_Filter_Config(FDCAN_HandleTypeDef *hfdcan, uint8_t index, uint8_t type, uint32_t id1, uint32_t id2)
{
    //自定义滤波器结构体名称
    FDCAN_FilterTypeDef FDCAN_filter_mask_structure = {0};

    FDCAN_filter_mask_structure.IdType = FDCAN_STANDARD_ID;
    FDCAN_filter_mask_structure.FilterIndex = index;
    FDCAN_filter_mask_structure.FilterType = type;
    FDCAN_filter_mask_structure.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    FDCAN_filter_mask_structure.FilterID1 = id1;
    FDCAN_filter_mask_structure.FilterID2 = id2;
    FDCAN_filter_mask_structure.RxBufferIndex = 0;
    FDCAN_filter_mask_structure.IsCalibrationMsg = 0;

    HAL_FDCAN_ConfigFilter(hfdcan, &FDCAN_filter_mask_structure);

    HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT,
                                         FDCAN_REJECT,
                                         FDCAN_FILTER_REMOTE,
                                         FDCAN_FILTER_REMOTE);

    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                                   FDCAN_IT_BUS_OFF |
                                                   FDCAN_IT_ERROR_PASSIVE |
                                                   FDCAN_IT_ARB_PROTOCOL_ERROR |
                                                   FDCAN_IT_DATA_PROTOCOL_ERROR, 0U);
}

/**
 * @brief 初始化CAN总线
 *
 * @param hfdcan FDCAN句柄
 * @param Callback_Function 处理回调函数
 */
void CAN_Init(FDCAN_HandleTypeDef *hfdcan, CAN_Call_Back Callback_Function)
{
    Struct_CAN_Manage_Object *manage_object = CAN_Get_Manage_Object(hfdcan);
    if (manage_object == NULL)
    {
        return;
    }
    manage_object->CAN_Handler = hfdcan;
    manage_object->Callback_Function = Callback_Function;

    HAL_FDCAN_Start(hfdcan);
}

/**
 * @brief 发送CAN数据帧
 *
 * @param hfdcan CAN编号
 * @param ID ID
 * @param Data 被发送的数据指针
 * @param Length 数据长度,FDCAN_DLC_BYTES_(Length)
 * @return uint8_t 执行状态
 */
uint8_t CAN_Send_Data(FDCAN_HandleTypeDef *hfdcan, uint16_t ID, uint8_t *Data, uint32_t Length)
{
    FDCAN_TxHeaderTypeDef tx_header = {0};

    if ((hfdcan == NULL) || (Data == NULL))
    {
        return HAL_ERROR;
    }

    tx_header.Identifier = ID;
    tx_header.IdType = FDCAN_STANDARD_ID;
    tx_header.TxFrameType = FDCAN_DATA_FRAME;
    tx_header.DataLength = Length;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch = FDCAN_BRS_OFF;
    tx_header.FDFormat = FDCAN_CLASSIC_CAN;
    tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker = 0;

    //假设你要发送 64 字节的 FD 报文，并且开启波特率切换提速
    // tx_header.DataLength = FDCAN_DLC_BYTES_64;     // 数据长度改为 64 字节
    // tx_header.FDFormat = FDCAN_FD_CAN;             // 开启 CAN-FD 格式
    // tx_header.BitRateSwitch = FDCAN_BRS_ON;        // 开启波特率切换 (数据段会按高速发送)

    return HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, Data);
}

/**
 * @brief CAN的定时100us中断发送回调函数
 *
 */
void TIM_100us_CAN_PeriodElapsedCallback(void)
{

}

/**
 * @brief CAN的定时1ms中断发送回调函数
 *
 */
void TIM_1ms_CAN_PeriodElapsedCallback(void)
{
    if (CAN1_Manage_Object.CAN_Handler != NULL)
    {
        CAN_Send_Data(CAN1_Manage_Object.CAN_Handler, 0x200, CAN1_0x200_Tx_Data, FDCAN_DLC_BYTES_8);
        // CAN_Send_Data(CAN1_Manage_Object.CAN_Handler, 0x1FF, CAN1_0x1FF_Tx_Data, FDCAN_DLC_BYTES_8);
        // CAN_Send_Data(CAN1_Manage_Object.CAN_Handler, 0x2FF, CAN1_0x2FF_Tx_Data, FDCAN_DLC_BYTES_8);
        // CAN_Send_Data(CAN1_Manage_Object.CAN_Handler, 0x1FE, CAN1_0x1FE_Tx_Data, FDCAN_DLC_BYTES_8);
        // CAN_Send_Data(CAN1_Manage_Object.CAN_Handler, 0x2FE, CAN1_0x2FE_Tx_Data, FDCAN_DLC_BYTES_8);
    }
    // else if (CAN2_Manage_Object.CAN_Handler != NULL)
    // {
    //     CAN_Send_Data(CAN2_Manage_Object.CAN_Handler, 0x200, CAN2_0x200_Tx_Data, FDCAN_DLC_BYTES_8);
    //     CAN_Send_Data(CAN2_Manage_Object.CAN_Handler, 0x1FF, CAN2_0x1FF_Tx_Data, FDCAN_DLC_BYTES_8);
    //     CAN_Send_Data(CAN2_Manage_Object.CAN_Handler, 0x2FF, CAN2_0x2FF_Tx_Data, FDCAN_DLC_BYTES_8);
    //     CAN_Send_Data(CAN2_Manage_Object.CAN_Handler, 0x1FE, CAN2_0x1FE_Tx_Data, FDCAN_DLC_BYTES_8);
    //     CAN_Send_Data(CAN2_Manage_Object.CAN_Handler, 0x2FE, CAN2_0x2FE_Tx_Data, FDCAN_DLC_BYTES_8);
    // }
    // else if (CAN3_Manage_Object.CAN_Handler != NULL)
    // {
    //     CAN_Send_Data(CAN3_Manage_Object.CAN_Handler, 0x200, CAN3_0x200_Tx_Data, FDCAN_DLC_BYTES_8);
    //     CAN_Send_Data(CAN3_Manage_Object.CAN_Handler, 0x1FF, CAN3_0x1FF_Tx_Data, FDCAN_DLC_BYTES_8);
    //     CAN_Send_Data(CAN3_Manage_Object.CAN_Handler, 0x2FF, CAN3_0x2FF_Tx_Data, FDCAN_DLC_BYTES_8);
    //     CAN_Send_Data(CAN3_Manage_Object.CAN_Handler, 0x1FE, CAN3_0x1FE_Tx_Data, FDCAN_DLC_BYTES_8);
    //     CAN_Send_Data(CAN3_Manage_Object.CAN_Handler, 0x2FE, CAN3_0x2FE_Tx_Data, FDCAN_DLC_BYTES_8);
    // }
}

/**
 * @brief 分配CAN发送缓冲区
 *
 * @param hfdcan CAN编号
 * @param Motor_ID CAN ID
 * @return 缓冲区指针
 */
uint8_t *Allocate_Tx_Data(FDCAN_HandleTypeDef *hfdcan, Enum_RM_Motor_ID Motor_ID)
{
    uint8_t *tmp_tx_data_ptr = NULL;
    if (hfdcan->Instance == FDCAN1)
    {
        switch (Motor_ID)
        {
            case (RM_Motor_ID_0x201):
                {
                    tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[0]);
                }
                break;
            case (RM_Motor_ID_0x202):
                {
                    tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[2]);
                }
                break;
            case (RM_Motor_ID_0x203):
                {
                    tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[4]);
                }
                break;
            case (RM_Motor_ID_0x204):
                {
                    tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[6]);
                }
                break;
            case (RM_Motor_ID_0x205):
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FF_Tx_Data[0]);
                }
                break;
            case (RM_Motor_ID_0x206):
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FF_Tx_Data[2]);
                }
                break;
            case (RM_Motor_ID_0x207):
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FF_Tx_Data[4]);
                }
                break;
            case (RM_Motor_ID_0x208):
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FF_Tx_Data[6]);
                }
                break;
            case (RM_Motor_ID_0x209):
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FE_Tx_Data[0]);
                }
                break;
            case (RM_Motor_ID_0x20A):
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FE_Tx_Data[2]);
                }
                break;
            case (RM_Motor_ID_0x20B):
                {
                    tmp_tx_data_ptr = &(CAN1_0x1FE_Tx_Data[4]);
                }
                break;
            default:
                break;
        }
    }
    // else if (hfdcan->Instance == FDCAN2)
    // {
    //     switch (Motor_ID)
    //     {
    //         case (RM_Motor_ID_0x201):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[0]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x202):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[2]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x203):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[4]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x204):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[6]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x205):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x1FF_Tx_Data[0]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x206):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x1FF_Tx_Data[2]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x207):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x1FF_Tx_Data[4]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x208):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x1FF_Tx_Data[6]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x209):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x1FE_Tx_Data[0]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x20A):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x1FE_Tx_Data[2]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x20B):
    //         {
    //             tmp_tx_data_ptr = &(CAN2_0x1FE_Tx_Data[4]);
    //         }
    //             break;
    //         default:
    //             break;
    //     }
    // }
    // else if (hfdcan->Instance == FDCAN3)
    // {
    //     switch (Motor_ID)
    //     {
    //         case (RM_Motor_ID_0x201):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x200_Tx_Data[0]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x202):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x200_Tx_Data[2]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x203):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x200_Tx_Data[4]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x204):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x200_Tx_Data[6]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x205):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x1FF_Tx_Data[0]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x206):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x1FF_Tx_Data[2]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x207):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x1FF_Tx_Data[4]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x208):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x1FF_Tx_Data[6]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x209):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x1FE_Tx_Data[0]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x20A):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x1FE_Tx_Data[2]);
    //         }
    //             break;
    //         case (RM_Motor_ID_0x20B):
    //         {
    //             tmp_tx_data_ptr = &(CAN3_0x1FE_Tx_Data[4]);
    //         }
    //             break;
    //         default:
    //             break;
    //     }
    // }

    return tmp_tx_data_ptr;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    Struct_CAN_Manage_Object *manage_object = CAN_Get_Manage_Object(hfdcan);

    //可以使用RxFifo0ITs这个参数判断是哪个中断出了问题
    (void)RxFifo0ITs;

    if (manage_object == NULL)
    {
        return;
    }

    //CAN通信是高速的通信方式，CPU可能没有第一时间响应CAN中断，导致这段时间里FIFO0里积压了多条报文
    while (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &manage_object->Rx_Frame.Rx_Header,
                                  manage_object->Rx_Frame.Rx_Data) == HAL_OK)
    {
        //先完成所有电机和对象初始化，最后才调用CAN_Init()启动CAN，那么可以完全删除init_finished及相关判断
        // if (!init_finished)
        // {
        //     continue;
        // }

        manage_object->Rx_Timestamp = CAN_GET_CURRENT_TIMESTAMP();

        if (manage_object->Callback_Function != NULL)
        {
            manage_object->Callback_Function(&manage_object->Rx_Frame);
        }
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((ErrorStatusITs & FDCAN_IT_BUS_OFF) != 0U)
    {
        HAL_FDCAN_Stop(hfdcan);
        HAL_FDCAN_Start(hfdcan);
    }
}
