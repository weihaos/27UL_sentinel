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
    if (_instance && _instance->usart_handle->RxState == HAL_UART_STATE_READY &&
        HAL_UARTEx_ReceiveToIdle_DMA(_instance->usart_handle, _instance->recv_buff,
                                    _instance->recv_buff_size) == HAL_OK)
        __HAL_DMA_DISABLE_IT(_instance->usart_handle->hdmarx, DMA_IT_HT);
}

static USARTInstance *RegisterPort(USART_Init_Config_s *init_config, USARTRxQueue *queue)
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
    instance->rx_queue = queue;

    usart_instance[idx++] = instance;
    USARTServiceInit(instance);
    return instance;
}

USARTInstance *USARTRegister(USART_Init_Config_s *init_config)
{
    return RegisterPort(init_config, NULL);
}

USARTInstance *USARTRegisterBuffered(UART_HandleTypeDef *handle, uint8_t size, USARTRxQueue *queue)
{
    if (!handle || !size || size > USART_CHUNK_MAX || !queue)
        return NULL;
    memset(queue, 0, sizeof(*queue));
    USART_Init_Config_s config = {.usart_handle = handle, .recv_buff_size = size};
    return RegisterPort(&config, queue);
}

void USARTQueueFromISR(USARTRxQueue *queue, const uint8_t *data, uint16_t size)
{
    if (!data || !size || size > USART_CHUNK_MAX || queue->count == USART_CHUNK_COUNT)
    {
        // 不拼接丢字节前后的半帧，也不再执行积压的陈旧命令。
        queue->first = queue->count = 0;
        queue->lost = 1;
        return;
    }
    USARTRxChunk *chunk = &queue->chunks[(queue->first + queue->count) % USART_CHUNK_COUNT];
    chunk->tick_ms = HAL_GetTick();
    chunk->size = size;
    memcpy(chunk->bytes, data, size);
    ++queue->count;
}

USARTRxResult USARTReadChunk(USARTRxQueue *queue, USARTRxChunk *out)
{
    // 任务只在复制一个固定大小的分片时屏蔽中断，解析在临界区外完成。
    USARTRxResult result = USART_RX_EMPTY;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (queue->lost)
    {
        queue->lost = 0;
        result = USART_RX_LOST;
    }
    else if (queue->count)
    {
        *out = queue->chunks[queue->first];
        queue->first = (queue->first + 1u) % USART_CHUNK_COUNT;
        --queue->count;
        result = USART_RX_DATA;
    }
    __set_PRIMASK(mask);
    return result;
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
    // 7 路 float + 4 字节帧尾，115200 8N1 约需 2.78 ms。
    static uint8_t tx[32] __attribute__((section(".AXI_SRAM"), aligned(32)));
    static uint32_t last_ms;
    static uint8_t sent;
    uint32_t now = HAL_GetTick();
    if (huart10.gState != HAL_UART_STATE_READY || (sent && now - last_ms < 4u))
        return;

    const float values[7] = {SendValue1, SendValue2, SendValue3, SendValue4,
                             SendValue5, SendValue6, SendValue7};
    const uint8_t tail[4] = {0, 0, 0x80, 0x7f};
    memcpy(tx, values, sizeof(values));
    memcpy(tx + sizeof(values), tail, sizeof(tail));
    if (HAL_UART_Transmit_DMA(&huart10, tx, sizeof(tx)) == HAL_OK)
    {
        last_ms = now;
        sent = 1;
    }
}

uint8_t USARTIsReady(USARTInstance *instance)
{
    return instance && instance->usart_handle->gState == HAL_UART_STATE_READY;
}

uint8_t USARTTrySendIT(USARTInstance *instance, const uint8_t *bytes, uint16_t size)
{
    return USARTIsReady(instance) &&
           HAL_UART_Transmit_IT(instance->usart_handle, bytes, size) == HAL_OK;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    for (uint8_t i = 0; i < idx; ++i)
    {
        USARTInstance *port = usart_instance[i];
        if (huart != port->usart_handle)
            continue;

        port->received_size = Size <= port->recv_buff_size ? Size : 0;
        if (port->rx_queue)
            USARTQueueFromISR(port->rx_queue, port->recv_buff, port->received_size);
        else if (port->module_callback && port->received_size)
        {
            port->module_callback();
            memset(port->recv_buff, 0, port->received_size);
        }
        USARTServiceInit(port);
        return;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0; i < idx; ++i)
    {
        USARTInstance *port = usart_instance[i];
        if (huart != port->usart_handle)
            continue;
        if (port->rx_queue)
            USARTQueueFromISR(port->rx_queue, NULL, 0);
        USARTServiceInit(port);
        return;
    }
}
