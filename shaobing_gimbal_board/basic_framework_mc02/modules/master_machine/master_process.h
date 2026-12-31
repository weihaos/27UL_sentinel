#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "bsp_usart.h"
#include "seasky_protocol.h"

#define VISION_RECV_SIZE 36u // DMA 分片大小，可能包含多帧或半帧
#define VISION_SEND_SIZE VISION_FRAME_SIZE

// EC 没有单独的目标状态位。确认发送端模式 0 仍提供有效角度后，才可设为 1。
#ifndef VISION_NO_FIRE_HAS_TARGET
#define VISION_NO_FIRE_HAS_TARGET 0
#endif
#if VISION_NO_FIRE_HAS_TARGET != 0 && VISION_NO_FIRE_HAS_TARGET != 1
#error "VISION_NO_FIRE_HAS_TARGET must be 0 or 1"
#endif

#pragma pack(1)
typedef enum
{
	NO_FIRE = 0,
	AUTO_FIRE = 1,
	AUTO_AIM = 2
} Fire_Mode_e;

typedef enum
{
	NO_TARGET = 0,
	TARGET_CONVERGING = 1,
	READY_TO_FIRE = 2
} Target_State_e;

typedef enum
{
	NO_TARGET_NUM = 0,
	HERO1 = 1,
	ENGINEER2 = 2,
	INFANTRY3 = 3,
	INFANTRY4 = 4,
	INFANTRY5 = 5,
	OUTPOST = 6,
	SENTRY = 7,
	BASE = 8
} Target_Type_e;

typedef struct
{
	Fire_Mode_e fire_mode;
	Target_State_e target_state; // 旧协议保留字段，当前 EC 的目标许可见 VisionStatus
	//Target_Type_e target_type;

	float yaw;
	float pitch;

	unsigned char Chassis_Mode;
	float vel_x;
	float vel_y;
//	float angle;
    float vel_yaw;
//	float gimbal_select;
//	float spin_command;
} Vision_Recv_s;



typedef enum
{
	COLOR_NONE = 0,
	COLOR_BLUE = 1,
	COLOR_RED = 2,
} Enemy_Color_e;

typedef enum
{
	VISION_MODE_AIM = 0,
	VISION_MODE_SMALL_BUFF = 1,
	VISION_MODE_BIG_BUFF = 2
} Work_Mode_e;

typedef enum
{
	BULLET_SPEED_NONE = 0,
	BIG_AMU_10 = 10,
	SMALL_AMU_15 = 15,
	BIG_AMU_16 = 16,
	SMALL_AMU_18 = 18,
	SMALL_AMU_30 = 30,
} Bullet_Speed_e;

typedef struct
{
	//Enemy_Color_e enemy_color;
	//Work_Mode_e work_mode;
	//Bullet_Speed_e bullet_speed;

//	Fire_Mode_e fire_mode;
//	Target_State_e target_state;

    uint8_t enemy_color;
	float pitch;
	float yaw;

	uint16_t current_hp;
	uint8_t game_progress;
	uint8_t hurt_type;
//	float roll;

//	float control_id;
//	float game_progress;
//	float current_HP;

//	float current_base_hp;		// 己方基地血量
//	float allow_fire_amount; 	//允许发射的子弹数量
//	float current_outpost_hp; 	//当前前哨站血量
//	float current_enemy_base_hp;  //当前敌方基地血量
//	float current_enemy_outpost_hp; //当前敌方前哨站血量
//  float hero_x;
//  float hero_y;
//	float cmd_x;
//	float cmd_y;
	//云台手控制信息
	// float cmd_enable;
} Vision_Send_s;

typedef struct
{
  unsigned char Type;
  unsigned char Work_Mode;
  float Control_1;
  float Control_2;
  float Control_3;
} Vision_Recv;

#pragma pack()

typedef struct
{
    uint32_t aim_seq, nav_seq; // 已解析的最新有效帧序号，包含本拍暂缓交付的恢复帧
    uint8_t aim_online;       // EC 链路本拍有效，含 NO_FIRE
    uint8_t target_valid;     // 允许使用 EC 角度
    uint8_t fire_permitted;   // 仅表示本拍 EC 许可，不能代替控制层的使能条件
    uint8_t nav_valid;
} VisionStatus;

/**
 * @brief 调用此函数初始化和视觉的串口通信
 *
 * @param handle 用于和视觉通信的串口handle(C板上一般为USART1,丝印为USART2,4pin)
 */
Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle);

// RobotTask 单一消费者，每拍仅调用一种快照接口。时间戳取自接收中断。
VisionStatus VisionGetControlSnapshot(Vision_Recv_s *out);

// 兼容旧调用。aim_valid 表示角度许可，序号始终与 VisionStatus 一致。
void VisionGetSnapshot(Vision_Recv_s *out, uint8_t *aim_valid, uint8_t *nav_valid,
                       uint32_t *aim_seq, uint32_t *nav_seq);

/**
 * @brief 发送视觉数据
 *
 */
void VisionSend();

/**
 * @brief 设置视觉发送标志位
 *
 * @param enemy_color
 * @param work_mode
 * @param bullet_speed
 */
void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed);

/**
 * @brief 设置发送数据的姿态部分
 *
 * @param yaw
 * @param pitch
 */
void VisionSetAltitude(float yaw, float pitch, float roll);

void VisionSet(uint8_t enemy_color,float yaw, float pitch);

#endif // !MASTER_PROCESS_H
