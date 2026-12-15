#ifndef __SAVE_INFO_H__
#define __SAVE_INFO_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"


typedef struct
{
    uint16_t usLen;
    uint8_t  ucData[100];
}xUSBInfo_t;

typedef struct
{
    uint32_t mode_index;
	  uint32_t  select_m1ch;
    uint32_t  select_m2ch;
	  uint32_t  baud;
	  uint32_t send_rate;
	  uint32_t vref;  
}xMacInfo_t;


void save_xMacInfo_to_flash(void);
void read_xMacInfo_from_flash(void);
void protocol_analysis(uint8_t * data, uint8_t len);



extern xUSBInfo_t xUSBInfo;
extern xMacInfo_t xMacInfo;

#ifdef __cplusplus
}
#endif
#endif 

