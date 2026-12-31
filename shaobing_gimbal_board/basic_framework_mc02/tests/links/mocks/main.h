#pragma once
#include <stdint.h>

typedef struct {
    uint8_t gState, RxState;
    uint8_t *rx;
    const uint8_t *tx;
    uint16_t rx_size, tx_size;
    unsigned sent;
} UART_HandleTypeDef;

#define HAL_UART_STATE_READY 0
#define HAL_OK 0
#define HAL_BUSY 1
#define __HAL_DMA_DISABLE_IT(handle, flag) ((void)0)
extern uint32_t mock_ms, irq_mask;
static inline uint32_t HAL_GetTick(void) { return mock_ms; }
static inline uint32_t __get_PRIMASK(void) { return irq_mask; }
static inline void __disable_irq(void) { irq_mask = 1; }
static inline void __set_PRIMASK(uint32_t m) { irq_mask = m; }

int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *port, uint8_t *rx, uint16_t size);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *port, const uint8_t *tx, uint16_t size);
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *port, const uint8_t *tx, uint16_t size);
#define HAL_UART_Transmit(port, tx, size, timeout) HAL_UART_Transmit_IT(port, tx, size)
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *port, uint16_t size);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *port);
