/**
 * @file bsp_usart.c
 * @author neozng
 * @brief  串口bsp层的实现
 * @version beta
 * @date 2022-11-01
 *
 * @copyright Copyright (c) 2022
 *
 */
#include "bsp_usart.h"
#include "bsp_log.h"
#include "stdlib.h"
#include "memory.h"
#include "usart.h"

/* usart service instance, modules' info would be recoreded here using USARTRegister() */
/* usart服务实例,所有注册了usart的模块信息会被保存在这里 */
static uint8_t idx;
static USARTInstance *usart_instance[DEVICE_USART_CNT] = {NULL};

/**
 * @brief 启动串口服务,会在每个实例注册之后自动启用接收,当前实现为DMA接收,后续可能添加IT和BLOCKING接收
 *
 * @todo 串口服务会在每个实例注册之后自动启用接收,当前实现为DMA接收,后续可能添加IT和BLOCKING接收
 *       可能还要将此函数修改为extern,使得module可以控制串口的启停
 *
 * @param _instance instance owned by module,模块拥有的串口实例
 */
void USARTServiceInit(USARTInstance *_instance)
{
    HAL_UARTEx_ReceiveToIdle_DMA(_instance->usart_handle, _instance->recv_buff, _instance->recv_buff_size);
    // 关闭dma half transfer中断防止两次进入HAL_UARTEx_RxEventCallback()
    // 这是HAL库的一个设计失误,发生DMA传输完成/半完成以及串口IDLE中断都会触发HAL_UARTEx_RxEventCallback()
    // 我们只希望处理第一种和第三种情况,因此直接关闭DMA半传输中断
    __HAL_DMA_DISABLE_IT(_instance->usart_handle->hdmarx, DMA_IT_HT);
}

USARTInstance *USARTRegister(USART_Init_Config_s *init_config)
{
    if (idx >= DEVICE_USART_CNT) // 超过最大实例数
        while (1)
            LOGERROR("[bsp_usart] USART exceed max instance count!");

    for (uint8_t i = 0; i < idx; i++) // 检查是否已经注册过
        if (usart_instance[i]->usart_handle == init_config->usart_handle)
            while (1)
                LOGERROR("[bsp_usart] USART instance already registered!");

    USARTInstance *instance = (USARTInstance *)malloc(sizeof(USARTInstance));
    memset(instance, 0, sizeof(USARTInstance));

    instance->usart_handle = init_config->usart_handle;
    instance->recv_buff_size = init_config->recv_buff_size;
    instance->module_callback = init_config->module_callback;

    usart_instance[idx++] = instance;
    USARTServiceInit(instance);
    return instance;
}

/* @todo 当前仅进行了形式上的封装,后续要进一步考虑是否将module的行为与bsp完全分离 */
void USARTSend(USARTInstance *_instance, uint8_t *send_buf, uint16_t send_size, USART_TRANSFER_MODE mode)
{
    switch (mode)
    {
    case USART_TRANSFER_BLOCKING:
        HAL_UART_Transmit(_instance->usart_handle, send_buf, send_size, 100);
        break;
    case USART_TRANSFER_IT:
        HAL_UART_Transmit_IT(_instance->usart_handle, send_buf, send_size);
        break;
    case USART_TRANSFER_DMA:
        HAL_UART_Transmit_DMA(_instance->usart_handle, send_buf, send_size);
        break;
    default:
        while (1)
            ; // illegal mode! check your code context! 检查定义instance的代码上下文,可能出现指针越界
        break;
    }
}


void USART_Vofa_Justfloat_Transmit(float SendValue1,
                                   float SendValue2,
                                   float SendValue3,
                                   float SendValue4,
                                   float SendValue5,
                                   float SendValue6,
                                   float SendValue7)
{
    __attribute__((section(".AXI_SRAM"))) static uint8_t Rx_Buf[52];

    uint8_t *SendValue1_Pointer,
            *SendValue2_Pointer,
            *SendValue3_Pointer,
            *SendValue4_Pointer,
            *SendValue5_Pointer,
            *SendValue6_Pointer,
            *SendValue7_Pointer;
            

    SendValue1_Pointer  = (uint8_t *)&SendValue1;
    SendValue2_Pointer  = (uint8_t *)&SendValue2;
    SendValue3_Pointer  = (uint8_t *)&SendValue3;
    SendValue4_Pointer  = (uint8_t *)&SendValue4;
    SendValue5_Pointer  = (uint8_t *)&SendValue5;
    SendValue6_Pointer  = (uint8_t *)&SendValue6;
    SendValue7_Pointer  = (uint8_t *)&SendValue7;



    // float 1
    Rx_Buf[0]  = *(SendValue1_Pointer);
    Rx_Buf[1]  = *(SendValue1_Pointer + 1);
    Rx_Buf[2]  = *(SendValue1_Pointer + 2);
    Rx_Buf[3]  = *(SendValue1_Pointer + 3);

    // float 2
    Rx_Buf[4]  = *(SendValue2_Pointer);
    Rx_Buf[5]  = *(SendValue2_Pointer + 1);
    Rx_Buf[6]  = *(SendValue2_Pointer + 2);
    Rx_Buf[7]  = *(SendValue2_Pointer + 3);

    // float 3
    Rx_Buf[8]  = *(SendValue3_Pointer);
    Rx_Buf[9]  = *(SendValue3_Pointer + 1);
    Rx_Buf[10] = *(SendValue3_Pointer + 2);
    Rx_Buf[11] = *(SendValue3_Pointer + 3);

    // float 4
    Rx_Buf[12] = *(SendValue4_Pointer);
    Rx_Buf[13] = *(SendValue4_Pointer + 1);
    Rx_Buf[14] = *(SendValue4_Pointer + 2);
    Rx_Buf[15] = *(SendValue4_Pointer + 3);

    // float 5
    Rx_Buf[16] = *(SendValue5_Pointer);
    Rx_Buf[17] = *(SendValue5_Pointer + 1);
    Rx_Buf[18] = *(SendValue5_Pointer + 2);
    Rx_Buf[19] = *(SendValue5_Pointer + 3);

    // float 6
    Rx_Buf[20] = *(SendValue6_Pointer);
    Rx_Buf[21] = *(SendValue6_Pointer + 1);
    Rx_Buf[22] = *(SendValue6_Pointer + 2);
    Rx_Buf[23] = *(SendValue6_Pointer + 3);

    // float 7
    Rx_Buf[24] = *(SendValue7_Pointer);
    Rx_Buf[25] = *(SendValue7_Pointer + 1);
    Rx_Buf[26] = *(SendValue7_Pointer + 2);
    Rx_Buf[27] = *(SendValue7_Pointer + 3);

    
    // JustFloat 帧尾 0x7F800000
    Rx_Buf[48] = 0x00;
    Rx_Buf[49] = 0x00;
    Rx_Buf[50] = 0x80;
    Rx_Buf[51] = 0x7F;

    HAL_UART_Transmit_DMA(&huart1, Rx_Buf, sizeof(Rx_Buf));
}


/* 串口发送时,gstate会被设为BUSY_TX */
uint8_t USARTIsReady(USARTInstance *_instance)
{
    if (_instance->usart_handle->gState | HAL_UART_STATE_BUSY_TX)
        return 0;
    else
        return 1;
}

/**
 * @brief 每次dma/idle中断发生时，都会调用此函数.对于每个uart实例会调用对应的回调进行进一步的处理
 *        例如:视觉协议解析/遥控器解析/裁判系统解析
 *
 * @note  通过__HAL_DMA_DISABLE_IT(huart->hdmarx,DMA_IT_HT)关闭dma half transfer中断防止两次进入HAL_UARTEx_RxEventCallback()
 *        这是HAL库的一个设计失误,发生DMA传输完成/半完成以及串口IDLE中断都会触发HAL_UARTEx_RxEventCallback()
 *        我们只希望处理，因此直接关闭DMA半传输中断第一种和第三种情况
 *
 * @param huart 发生中断的串口
 * @param Size 此次接收到的总数居量,暂时没用
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    for (uint8_t i = 0; i < idx; ++i)
    { // find the instance which is being handled
        if (huart == usart_instance[i]->usart_handle)
        { // call the callback function if it is not NULL
            if (usart_instance[i]->module_callback != NULL)
            {
                usart_instance[i]->module_callback();
                 memset(usart_instance[i]->recv_buff, 0, Size); // 接收结束后清空buffer,对于变长数据是必要的
            }
            HAL_UARTEx_ReceiveToIdle_DMA(usart_instance[i]->usart_handle, usart_instance[i]->recv_buff, usart_instance[i]->recv_buff_size);
            __HAL_DMA_DISABLE_IT(usart_instance[i]->usart_handle->hdmarx, DMA_IT_HT);
            return; // break the loop
        }
    }
}

/**
 * @brief 当串口发送/接收出现错误时,会调用此函数,此时这个函数要做的就是重新启动接收
 *
 * @note  最常见的错误:奇偶校验/溢出/帧错误
 *
 * @param huart 发生错误的串口
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0; i < idx; ++i)
    {
        if (huart == usart_instance[i]->usart_handle)
        {
            HAL_UARTEx_ReceiveToIdle_DMA(usart_instance[i]->usart_handle, usart_instance[i]->recv_buff, usart_instance[i]->recv_buff_size);
            __HAL_DMA_DISABLE_IT(usart_instance[i]->usart_handle->hdmarx, DMA_IT_HT);
            LOGWARNING("[bsp_usart] USART error callback triggered, instance idx [%d]", i);
            return;
        }
    }
}
// /**
//  * @file bsp_usart.c
//  * @author neozng (modified)
//  * @brief USART BSP layer implementation
//  */

// #include "bsp_usart.h"
// #include "string.h"
// #include "stdlib.h"

// /* ===================== 静态变量 ===================== */

// /* 当前已注册的串口实例数量 */
// static uint8_t usart_idx = 0;

// /* 串口实例表 */
// static USARTInstance *usart_instance[DEVICE_USART_CNT] = {0};

// /* ===================== 内部函数 ===================== */

// /**
//  * @brief 启动 DMA 接收
//  */
// static void USART_StartReceive(USARTInstance *instance)
// {
//     HAL_UART_Receive_DMA(instance->usart_handle,
//                          instance->recv_buff,
//                          instance->recv_buff_size);
// }

// /* ===================== 接口实现 ===================== */

// USARTInstance *USARTRegister(USART_Init_Config_s *init_config)
// {
//     USARTInstance *instance = NULL;

//     /* 超过最大实例数量 */
//     if (usart_idx >= DEVICE_USART_CNT)
//         return NULL;

//     /* 防止重复注册同一个 UART */
//     for (uint8_t i = 0; i < usart_idx; i++)
//     {
//         if (usart_instance[i]->usart_handle == init_config->usart_handle)
//         {
//             return NULL;
//         }
//     }

//     /* 申请实例空间 */
//     instance = (USARTInstance *)malloc(sizeof(USARTInstance));
//     if (instance == NULL)
//         return NULL;

//     /* 清零 */
//     memset(instance, 0, sizeof(USARTInstance));

//     /* 保存配置 */
//     instance->usart_handle    = init_config->usart_handle;
//     instance->module_callback = init_config->module_callback;

//     /* 接收长度保护 */
//     if (init_config->recv_buff_size > USART_RXBUFF_LIMIT)
//         instance->recv_buff_size = USART_RXBUFF_LIMIT;
//     else
//         instance->recv_buff_size = init_config->recv_buff_size;

//     /* 加入实例表 */
//     usart_instance[usart_idx++] = instance;

//     /* 启动 DMA 接收 */
//     USART_StartReceive(instance);

//     return instance;
// }

// void USARTServiceInit(USARTInstance *_instance)
// {
//     if (_instance == NULL)
//         return;

//     USART_StartReceive(_instance);
// }

// void USARTSend(USARTInstance *_instance,
//                uint8_t *send_buf,
//                uint16_t send_size,
//                USART_TRANSFER_MODE mode)
// {
//     if (_instance == NULL)
//         return;

//     switch (mode)
//     {
//     case USART_TRANSFER_BLOCKING:
//         HAL_UART_Transmit(_instance->usart_handle, send_buf, send_size, 100);
//         break;

//     case USART_TRANSFER_IT:
//         HAL_UART_Transmit_IT(_instance->usart_handle, send_buf, send_size);
//         break;

//     case USART_TRANSFER_DMA:
//         HAL_UART_Transmit_DMA(_instance->usart_handle, send_buf, send_size);
//         break;

//     default:
//         break;
//     }
// }

// uint8_t USARTIsReady(USARTInstance *_instance)
// {
//     if (_instance == NULL)
//         return 0;

//     if (_instance->usart_handle->gState == HAL_UART_STATE_READY)
//         return 1;
//     else
//         return 0;
// }

// /* ===================== HAL 回调 ===================== */

// /**
//  * @brief DMA 接收完成回调
//  */
// void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
// {
//     for (uint8_t i = 0; i < usart_idx; i++)
//     {
//         if (huart == usart_instance[i]->usart_handle)
//         {
//             if (usart_instance[i]->module_callback)
//             {
//                 usart_instance[i]->module_callback();
//             }

//             /* 清空接收缓冲区（防止解析残留） */
//             memset(usart_instance[i]->recv_buff, 0,
//                    usart_instance[i]->recv_buff_size);

//             /* 重新启动接收 */
//             USART_StartReceive(usart_instance[i]);
//             return;
//         }
//     }
// }

// /**
//  * @brief 串口错误回调（溢出、帧错误等）
//  */
// void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
// {
//     for (uint8_t i = 0; i < usart_idx; i++)
//     {
//         if (huart == usart_instance[i]->usart_handle)
//         {
//             /* 直接重启 DMA 接收 */
//             USART_StartReceive(usart_instance[i]);
//             return;
//         }
//     }
// }

