#pragma once
#include <stdint.h>
typedef struct { unsigned int bus; } FDCAN_HandleTypeDef;
typedef struct
{
    uint32_t Identifier, IdType, TxFrameType, DataLength, FDFormat, BitRateSwitch;
} FDCAN_TxHeaderTypeDef;
extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
#define FDCAN_DLC_BYTES_0 0u
#define FDCAN_DLC_BYTES_1 (1u << 16)
#define FDCAN_DLC_BYTES_2 (2u << 16)
#define FDCAN_DLC_BYTES_3 (3u << 16)
#define FDCAN_DLC_BYTES_4 (4u << 16)
#define FDCAN_DLC_BYTES_5 (5u << 16)
#define FDCAN_DLC_BYTES_6 (6u << 16)
#define FDCAN_DLC_BYTES_7 (7u << 16)
#define FDCAN_DLC_BYTES_8 (8u << 16)
#define FDCAN_STANDARD_ID 0u
#define FDCAN_DATA_FRAME 0u
#define FDCAN_CLASSIC_CAN 0u
#define FDCAN_BRS_OFF 0u
