/************************************头文件*******************************************/
#include "arm_math.h"
// #include "init.h"
#include "user_lib.h"




/************************************宏定义*******************************************/

#define MotorDrive_TORQUE_N_A 0.3f
#define MotorDrive_RATIO      13.733
#define MotorDrive_MAXCURRENT 16384

#define ICMD_TO_IR            0.001220703125f     // 20/16384
#define KT                    0.021845f           // 电流转力矩  MotorDrive_TORQUE_N_A / MotorDrive_RATIO
#define PM_FACTOR             0.1047120418848168f // 机械功率比例系数 1/9.55
#define TORQUE_CURRENT        2.6e-5f
#define CURRENT_TO_T_3508     2.79230285e-6f //  // ICMD_TO_IR*KT*PM_FACTOR 反馈电流转力矩
#define CURRENT_TO_T_6020     0.5e-4f        // 0.741

#define CAP_PROVIDE_MAX       80  // 55
#define CAP_GO_MAX            120 // 快跑
#define CAP_FIY_MAX           150

#define MotorDrive_PW_K1      3.0e-07f  // 2.81e-07f
#define MotorDrive_PR_K2      1.95e-07f // 1.95e-07f
#define MotorRudder_PW_K1     1.23e-07f
#define MotorRudder_PR_K2     0.9e-7f
#define Motors_A              2.2f


#define Power_FunGroundInit                                                                                            \
 {                                                                                                                  \
        &power_init,                                                                                                   \
        &power_control,                                                                                                \
}


typedef struct {

    float Pw_k1;
    float Pr_k2;
    float a;   // 静态补偿
    float Pm;  // 机械功率
    float Pw;  // 速度平方项
    float Pr;  // 力矩平方项
    float Pin; // 根据电流值计算的功率

    int16_t MotorCurrent;
    int16_t MotorSpeed_RPM;
    int16_t OutCurrent;
    uint8_t workFlag;

} MotorPower_t;

typedef struct {
    MotorPower_t MotorDrivePower[4];
    MotorPower_t MotorRudderPower[4];
    float MotorDrive_AllPin;
    float MotorRudder_AllPin;
    float Motors_AllPin;
    float powerFix;
    uint32_t WorkPower;
    float Ratio;
} PowerData_t;

/***********************************接口函数声明**************************************/
typedef struct {
    void (*power_init)(void);
    float (*power_control)(int16_t MotorDriveCurrent[4], int16_t MotorDriveSpeed_RPS[4], int16_t MotorRubberCurrent[4],
                           int16_t MotorRubberSpeed_RPM[4], uint32_t MaxUserPower);
} Power_Fun_t;

extern Power_Fun_t Power_Fun;

extern float power_control_Unevenly(int16_t MotorDriveCurrent[4], int16_t MotorDriveSpeed_RPS[4],
                                    int16_t MotorRubberCurrent[4], int16_t MotorRubberSpeed_RPM[4],
                                    uint32_t MaxUserPower, uint8_t chassisForwardBackFlag,
                                    uint8_t chassisRightLeftFlag);
/*************************************************************************************/
