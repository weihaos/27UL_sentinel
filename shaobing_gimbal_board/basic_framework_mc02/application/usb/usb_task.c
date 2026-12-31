/*
#include "usb_task.h"
#include "bsp_usart.h"


float pitch;
float small_yaw;
float big_yaw;
float fire;




void CV_transmit_data(uint8_t byte) 
{
    switch(state) {
        case STATE_WAIT_SOF:
            if (byte == 0xA5) {  
                state = STATE_GET_LEN;
                crc_calc = byte;  
            }
            break;
        
        case STATE_GET_LEN:
            data_len = byte;
            crc_calc ^= byte;  
            if (data_len > 0 && data_len <= 60) {  
                state = STATE_GET_DATA;
                data_idx = 0;
            } 
            else 
            {
                state = STATE_WAIT_SOF; 
            }
            break;
        
        case STATE_GET_DATA:
            data_buf[data_idx++] = byte;
            crc_calc ^= byte;
            if (data_idx == data_len) 
            {  
                state = STATE_GET_CRC;
            }
            break;
        
        case STATE_GET_CRC:
            if (byte == crc_calc) 
            {  
                state = STATE_CHECK_CRC;
            } 
            else 
            {
                state = STATE_WAIT_SOF;  
            }
            break;
        
        case STATE_CHECK_CRC://数据处理
            pitch = data_buf[0];
            small_yaw = data_buf[1];
            big_yaw = data_buf[2];
            fire = data_buf[3];
            state = STATE_WAIT_SOF;
            break;
    }
}


void USBTask()
{
    //USART_Vofa_Justfloat_Transmit(0,0,0,0,0,0,0);
};
*/