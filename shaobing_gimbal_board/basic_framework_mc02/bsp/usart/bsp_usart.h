#ifndef BSP_RC_H
#define BSP_RC_H

#include <stdint.h>
#include "main.h"

#define DEVICE_USART_CNT 8     // MC02串口数量8个，其中
#define USART_RXBUFF_LIMIT 256 // 如果协议需要更大的buff,请修改这里

// 模块回调函数,用于解析协议
typedef void (*usart_module_callback)();

// 仅需要任务解析的串口使用。每个队列由一个串口中断写入、一个控制任务读取。
#define USART_CHUNK_MAX 36u
#define USART_CHUNK_COUNT 8u

typedef struct
{
    uint32_t tick_ms;
    uint16_t size;
    uint8_t bytes[USART_CHUNK_MAX];
} USARTRxChunk;

typedef struct
{
    USARTRxChunk chunks[USART_CHUNK_COUNT];
    volatile uint8_t first, count, lost;
} USARTRxQueue;

typedef enum { USART_RX_EMPTY, USART_RX_DATA, USART_RX_LOST } USARTRxResult;

/* 发送模式枚举 */
typedef enum
{
    USART_TRANSFER_NONE=0,
    USART_TRANSFER_BLOCKING,
    USART_TRANSFER_IT,
    USART_TRANSFER_DMA,
} USART_TRANSFER_MODE;

// 串口实例结构体,每个module都要包含一个实例.
// 由于串口是独占的点对点通信,所以不需要考虑多个module同时使用一个串口的情况,因此不用加入id;当然也可以选择加入,这样在bsp层可以访问到module的其他信息
typedef struct
{
    uint8_t recv_buff[USART_RXBUFF_LIMIT]; // 预先定义的最大buff大小,如果太小请修改USART_RXBUFF_LIMIT
    uint8_t recv_buff_size;                // 模块接收一包数据的大小
    UART_HandleTypeDef *usart_handle;      // 实例对应的usart_handle
    usart_module_callback module_callback; // 解析收到的数据的回调函数
    USARTRxQueue *rx_queue;                // 非空时只入队，在任务中解析
    uint16_t received_size;                // 旧回调也可读取本次实际长度
} USARTInstance;

/* usart 初始化配置结构体 */
typedef struct
{
    uint8_t recv_buff_size;                // 模块接收一包数据的大小
    UART_HandleTypeDef *usart_handle;      // 实例对应的usart_handle
    usart_module_callback module_callback; // 解析收到的数据的回调函数
} USART_Init_Config_s;

/**
 * @brief 注册一个串口实例,返回一个串口实例指针
 *
 * @param init_config 传入串口初始化结构体
 */
USARTInstance *USARTRegister(USART_Init_Config_s *init_config);
USARTInstance *USARTRegisterBuffered(UART_HandleTypeDef *handle, uint8_t size, USARTRxQueue *queue);
void USARTQueueFromISR(USARTRxQueue *queue, const uint8_t *data, uint16_t size);
USARTRxResult USARTReadChunk(USARTRxQueue *queue, USARTRxChunk *out);

/**
 * @brief 启动串口服务,需要传入一个usart实例.一般用于lost callback的情况(使用串口的模块daemon)
 *
 * @param _instance
 */
void USARTServiceInit(USARTInstance *_instance);


/**
 * @brief 通过调用该函数可以发送一帧数据,需要传入一个usart实例,发送buff以及这一帧的长度
 * @note 在短时间内连续调用此接口,若采用IT/DMA会导致上一次的发送未完成而新的发送取消.
 * @note 若希望连续使用DMA/IT进行发送,请配合USARTIsReady()使用,或自行为你的module实现一个发送队列和任务.
 * @todo 是否考虑为USARTInstance增加发送队列以进行连续发送?
 * 
 * @param _instance 串口实例
 * @param send_buf 待发送数据的buffer
 * @param send_size how many bytes to send
 */
void USARTSend(USARTInstance *_instance, uint8_t *send_buf, uint16_t send_size,USART_TRANSFER_MODE mode);


void USART_Vofa_Justfloat_Transmit(float SendValue1,
                                   float SendValue2,
                                   float SendValue3,
                                   float SendValue4,
                                   float SendValue5,
                                   float SendValue6,
                                   float SendValue7);

/**
 * @brief 判断串口是否准备好,用于连续或异步的IT/DMA发送
 *
 * @param _instance 要判断的串口实例
 * @return uint8_t ready 1, busy 0
 */
uint8_t USARTIsReady(USARTInstance *_instance);
uint8_t USARTTrySendIT(USARTInstance *instance, const uint8_t *bytes, uint16_t size);

#endif
