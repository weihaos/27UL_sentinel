#include "power_control.h"
/***********************************全局变量******************************************/
float _1k = MotorDrive_PW_K1;
float _2k = MotorDrive_PR_K2;


/***********************************函数定义******************************************/


/*******************************数据定义************************************/
PowerData_t power_data;
/*******************************函数声明************************************/
void power_init(void);
float power_control(int16_t MotorDriveCurrent[4], int16_t MotorDriveSpeed_RPS[4], int16_t MotorRubberCurrent[4],
                    int16_t MotorRubberSpeed_RPM[4], uint32_t MaxUserPower);
static void power_GetPower(int16_t MotorDriveCurrent[4], int16_t MotorDriveSpeed_RPS[4], int16_t MotorRubberCurrent[4],
                           int16_t MotorRubberSpeed_RPM[4]);
static float power_GetCurrent(uint32_t MaxUserPower);
static float power_GetCurrent_Unevenly(uint32_t MaxUserPower, int8_t vxFlag, int8_t vyFlag);
/*******************************接口赋值*************************************/
Power_Fun_t Power_Fun = Power_FunGroundInit;
#undef Power_FunGroundInit
void power_init(void) {
    for (int i = 0; i < 4; i++) {
        power_data.MotorDrivePower[i].Pw_k1  = MotorDrive_PW_K1;
        power_data.MotorDrivePower[i].Pr_k2  = MotorDrive_PR_K2;
        power_data.MotorDrivePower[i].a      = Motors_A;
        power_data.MotorRudderPower[i].Pw_k1 = MotorRudder_PW_K1;
        power_data.MotorRudderPower[i].Pr_k2 = MotorRudder_PR_K2;
        power_data.MotorRudderPower[i].a     = Motors_A;
    }
}
float power_control(int16_t MotorDriveCurrent[4], int16_t MotorDriveSpeed_RPS[4], int16_t MotorRubberCurrent[4],
                    int16_t MotorRubberSpeed_RPM[4], uint32_t MaxUserPower) {
    power_GetPower(MotorDriveCurrent, MotorDriveSpeed_RPS, MotorRubberCurrent, MotorRubberSpeed_RPM);
    float ratio = 1;

    ratio = power_GetCurrent(MaxUserPower);

    for (int i = 0; i < 4; i++) {
        MotorDriveCurrent[i] = int16_constrain(power_data.MotorDrivePower[i].OutCurrent, -1.0f * MotorDrive_MAXCURRENT,
                                               MotorDrive_MAXCURRENT);
    }
    return ratio;
}
float power_control_Unevenly(int16_t MotorDriveCurrent[4], int16_t MotorDriveSpeed_RPS[4],
                             int16_t MotorRubberCurrent[4], int16_t MotorRubberSpeed_RPM[4], uint32_t MaxUserPower,
                             uint8_t chassisForwardBackFlag, uint8_t chassisRightLeftFlag) {
    power_GetPower(MotorDriveCurrent, MotorDriveSpeed_RPS, MotorRubberCurrent, MotorRubberSpeed_RPM);

    float ratio = power_GetCurrent_Unevenly(MaxUserPower, chassisForwardBackFlag, chassisRightLeftFlag);

    for (int i = 0; i < 4; i++) {
        MotorDriveCurrent[i] = int16_constrain(power_data.MotorDrivePower[i].OutCurrent, -1.0f * MotorDrive_MAXCURRENT,
                                               MotorDrive_MAXCURRENT);
    }
    return ratio;
}

static void power_GetPower(int16_t MotorDriveCurrent[4], int16_t MotorDriveSpeed_RPS[4], int16_t MotorRubberCurrent[4],
                           int16_t MotorRubberSpeed_RPM[4]) {
    power_data.MotorDrive_AllPin  = 0;
    power_data.MotorRudder_AllPin = 0;
    for (int i = 0; i < 4; i++) {
        power_data.MotorDrivePower[i].MotorCurrent    = MotorDriveCurrent[i];
        power_data.MotorDrivePower[i].MotorSpeed_RPM  = MotorDriveSpeed_RPS[i];
        power_data.MotorRudderPower[i].MotorCurrent   = MotorRubberCurrent[i];
        power_data.MotorRudderPower[i].MotorSpeed_RPM = MotorRubberSpeed_RPM[i];

        power_data.MotorDrivePower[i].Pm = CURRENT_TO_T_3508 * power_data.MotorDrivePower[i].MotorSpeed_RPM *
                                           power_data.MotorDrivePower[i].MotorCurrent;

        power_data.MotorRudderPower[i].Pm = CURRENT_TO_T_6020 * power_data.MotorRudderPower[i].MotorSpeed_RPM *
                                            power_data.MotorRudderPower[i].MotorCurrent;
        power_data.MotorDrivePower[i].Pw = /*power_data.MotorDrivePower[i].Pw_k1*/ _1k *
                                           power_data.MotorRudderPower[i].MotorSpeed_RPM *
                                           power_data.MotorRudderPower[i].MotorSpeed_RPM;
        power_data.MotorDrivePower[i].Pr = /*power_data.MotorDrivePower[i].Pr_k2*/ _2k *
                                           power_data.MotorDrivePower[i].MotorCurrent *
                                           power_data.MotorDrivePower[i].MotorCurrent;

        if (power_data.MotorDrivePower[i].Pm > 0) // 电机减速做的负功能被利用吗？
        {
            power_data.MotorDrivePower[i].Pin = power_data.MotorDrivePower[i].Pm + power_data.MotorDrivePower[i].Pw +
                                                power_data.MotorDrivePower[i].Pr + power_data.MotorDrivePower[i].a;
            power_data.MotorDrivePower[i].workFlag = 1; // 做正功
        } else {
            power_data.MotorDrivePower[i].Pin =
                power_data.MotorDrivePower[i].Pw + power_data.MotorDrivePower[i].Pr + power_data.MotorDrivePower[i].a;
            power_data.MotorDrivePower[i].workFlag = 0; // 做负功
        }
        if (power_data.MotorRudderPower[i].Pm > 0) {
            power_data.MotorRudderPower[i].Pin =
                power_data.MotorRudderPower[i].Pm; // + power_6020.w_2[i] + power_6020.t_2[i];
        } else {
            power_data.MotorRudderPower[i].Pin = 0; // power_6020.w_2[i] + power_6020.t_2[i];
        }
        power_data.MotorDrive_AllPin += power_data.MotorDrivePower[i].Pin;
        power_data.MotorRudder_AllPin += power_data.MotorRudderPower[i].Pin;
    }
}

/**
 *@brief  功率预测与逆向解算
 *
 * @param MaxUserPower
 * @return float
 */
static float power_GetCurrent(uint32_t MaxUserPower) {
    power_data.WorkPower     = MaxUserPower;
    power_data.Motors_AllPin = power_data.MotorDrive_AllPin + power_data.MotorRudder_AllPin;
    if (power_data.Motors_AllPin > power_data.WorkPower) {
        float a = 0;
        float b = 0;
        float c = 0;

        for (int i = 0; i < 4; i++) {
            if (power_data.MotorDrivePower[i].workFlag == 1) {
                b += fabs(power_data.MotorDrivePower[i].Pm);
            } else {
                b += 0;
            }
            a += power_data.MotorDrivePower[i].Pr;
            c += power_data.MotorDrivePower[i].Pw + power_data.MotorDrivePower[i].a;
        }
        c -= power_data.WorkPower;

        power_data.Ratio = (-b + sqrt(b * b - 4 * a * c)) / (2 * a);

    } else {
        power_data.Ratio = 1;
    }
    for (int i = 0; i < 4; i++) {
        power_data.MotorDrivePower[i].OutCurrent = power_data.Ratio * power_data.MotorDrivePower[i].MotorCurrent;
    }
    return power_data.Ratio;
}

// 不平均分配功率


/*重新排布电机顺序*/
void getWheelOrder(MotorPower_t* MotorPowerList, MotorPower_t** TempList, int8_t vxFlag, int8_t vyFlag) {
    /*根据不同移动方向，前后左右四个电机谁是前轮，谁是后轮也会轮换变化，
    按照右前、左前、左后、右后的顺序依次指向电机功率结构体*/

    // 循环依次错位
    uint8_t count = 1 * (vxFlag == 0 && vyFlag > 0) + 2 * (vxFlag < 0 && vyFlag == 0) + 3 * (vxFlag == 0 && vyFlag < 0);

    for (uint8_t i = 0; i < 4; i++) {
        uint8_t index = i + count > 4 ? (i + count) % 4 : i + count;
        TempList[i]   = &MotorPowerList[index];
    }
}

/*分别计算前后部分两个轮子的电流值比例*/
static float power_GetPartCurrent(MotorPower_t** MotorDrivePowerList, float workPower) {
    float allOfPartPower = (*MotorDrivePowerList[0]).Pin + (*MotorDrivePowerList[1]).Pin;
    float ratio;

    if (allOfPartPower > workPower) {
        float a = 0;
        float b = 0;
        float c = 0;

        for (uint8_t i = 0; i < 2; i++) {
            if ((*MotorDrivePowerList[i]).workFlag == 1) {
                b += fabs((*MotorDrivePowerList[i]).Pm);
            } else {
                b += 0;
            }
            a += (*MotorDrivePowerList[i]).Pr;
            c += (*MotorDrivePowerList[i]).Pw + (*MotorDrivePowerList[i]).a;
        }
        c -= workPower;

        ratio = (-b + sqrt(b * b - 4 * a * c)) / (2 * a);

    } else {
        ratio = 1;
    }

    return ratio;
}

static float power_GetCurrent_Unevenly(uint32_t MaxUserPower, int8_t vxFlag, int8_t vyFlag) {
    float K[2];
    float Ratio[2];
    K[0] = 0.4f;
    K[1] = 0.6f;

    // 建立一个指向电机功率结构体的指针数组
    MotorPower_t* MotorPowerPointList[4] = {0};

    for (uint8_t i = 0; i < 4; i++) {
        MotorPowerPointList[i] = &power_data.MotorDrivePower[i];
    }
    // 按照移动方向，按右前，左前，左后，右后的顺序依次指向
    getWheelOrder(power_data.MotorDrivePower, MotorPowerPointList, vxFlag, vyFlag);

    Ratio[0] = power_GetPartCurrent(MotorPowerPointList, K[0] * (MaxUserPower - power_data.MotorRudder_AllPin));
    Ratio[1] = power_GetPartCurrent(MotorPowerPointList + 2, K[1] * (MaxUserPower - power_data.MotorRudder_AllPin));

    for (uint8_t i = 0; i < 4; i++) {
        (*MotorPowerPointList[i]).OutCurrent = Ratio[i < 2] * (*MotorPowerPointList[i]).MotorCurrent;
    }

    // 不知道返回值有啥用，先返回个平均值
    return (Ratio[0] + Ratio[1]) / 2;
}
