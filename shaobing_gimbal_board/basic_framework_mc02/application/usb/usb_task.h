/*
#ifndef USB_TASK_H
#define USB_TASK_H

#include "main.h"

typedef struct 
{
     //data 
    float pitch;
    float small_yaw;
    float big_yaw;
    float fire;
} Recieve_t;

typedef enum {
    STATE_WAIT_SOF = 0,  
    STATE_GET_DATA,      
    STATE_GET_CRC,       
    STATE_CHECK_CRC      
} RecieveState;

RecieveState state = STATE_WAIT_SOF;
uint8_t data_buf[64] = {0};  
uint8_t data_len = 0;        
uint8_t data_idx = 0;        
uint8_t crc_calc = 0;        

void CV_transmit_data(uint8_t byte) 

void USBTask();

#endif
*/