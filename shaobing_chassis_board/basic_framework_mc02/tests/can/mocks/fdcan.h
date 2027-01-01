#pragma once
#include <stdint.h>

/* STM32H7 HAL subset for classical CAN. The vendor encodes DLC in bits 16..19. */
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef struct {
    struct {
        uint32_t StdFiltersNbr;
    } Init;
} FDCAN_HandleTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator, BitRateSwitch, FDFormat,
        TxEventFifoControl, MessageMarker;
} FDCAN_TxHeaderTypeDef;
typedef struct {
    uint32_t Identifier, IdType, RxFrameType, DataLength, FDFormat;
} FDCAN_RxHeaderTypeDef;
typedef struct {
    uint32_t FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2, IdType, IsCalibrationMsg;
} FDCAN_FilterTypeDef;

extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
#define FDCAN_RX_FIFO0 0u
#define FDCAN_RX_FIFO1 1u
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE 1
#define FDCAN_IT_RX_FIFO0_FULL 2
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST 4
#define FDCAN_IT_RX_FIFO0_WATERMARK 8
#define FDCAN_IT_RX_FIFO1_NEW_MESSAGE 16
#define FDCAN_IT_RX_FIFO1_FULL 32
#define FDCAN_IT_RX_FIFO1_MESSAGE_LOST 64
#define FDCAN_IT_RX_FIFO1_WATERMARK 128
#define FDCAN_FILTER_DUAL 1
#define FDCAN_FILTER_TO_RXFIFO0 0
#define FDCAN_FILTER_TO_RXFIFO1 1
#define FDCAN_STANDARD_ID 0
#define FDCAN_DATA_FRAME 0
#define FDCAN_ESI_ACTIVE 0
#define FDCAN_BRS_OFF 0
#define FDCAN_CLASSIC_CAN 0
#define FDCAN_NO_TX_EVENTS 0

#define FDCAN_DLC_BYTES_0 (0u << 16)
#define FDCAN_DLC_BYTES_1 (1u << 16)
#define FDCAN_DLC_BYTES_2 (2u << 16)
#define FDCAN_DLC_BYTES_3 (3u << 16)
#define FDCAN_DLC_BYTES_4 (4u << 16)
#define FDCAN_DLC_BYTES_5 (5u << 16)
#define FDCAN_DLC_BYTES_6 (6u << 16)
#define FDCAN_DLC_BYTES_7 (7u << 16)
#define FDCAN_DLC_BYTES_8 (8u << 16)

#define HAL_FDCAN_ConfigRxFifoOverwrite(...) ((void)0)
#define HAL_FDCAN_ConfigGlobalFilter(...) ((void)0)
#ifdef CHASSIS
#define HAL_FDCAN_ConfigFilter(h, f) ((void)(f))
#else
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, FDCAN_FilterTypeDef *);
extern struct FakeCan3 {
    uint32_t PSR, ECR, TXBRP, CCCR;
} fake_can3;
#define FDCAN3 (&fake_can3)
#define FDCAN_PSR_LEC_Pos 0u
#define FDCAN_PSR_LEC 7u
#define FDCAN_PSR_BO 0x80u
#define FDCAN_PSR_EP 0x20u
#define FDCAN_PSR_EW 0x40u
#define FDCAN_ECR_TEC_Pos 0u
#define FDCAN_ECR_TEC 0xffu
#define FDCAN_ECR_REC_Pos 8u
#define FDCAN_ECR_REC 0x7f00u
#define FDCAN_ECR_CEL_Pos 16u
#define FDCAN_ECR_CEL 0xff0000u
#define FDCAN_CCCR_INIT 1u
#endif
#define HAL_FDCAN_Start(...) ((void)0)
#define HAL_FDCAN_ActivateNotification(h, x, y) ((void)(x))

typedef struct {
    volatile uint32_t CYCCNT;
} FakeDwt;
extern FakeDwt *DWT;
#define SystemCoreClock 480000000u
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, FDCAN_TxHeaderTypeDef *, uint8_t *);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t, FDCAN_RxHeaderTypeDef *, uint8_t *);
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *, uint32_t);
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *, uint32_t);
