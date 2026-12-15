#include "save_info.h"
#include "flash.h"
#include <string.h>
#include "stdlib.h"
#include <stdio.h>
#include "usbd_cdc_if.h"
xMacInfo_t xMacInfo = {0};
xUSBInfo_t xUSBInfo = {0};
void save_xMacInfo_to_flash(void)
{
	STMFLASH_Write(FLASH_ADDR,(uint32_t*)&xMacInfo,sizeof(xMacInfo_t));
}
void read_xMacInfo_from_flash(void)
{
	STMFLASH_Read(FLASH_ADDR,(uint32_t*)&xMacInfo,sizeof(xMacInfo_t));
	    if (xMacInfo.mode_index > 0x0C || 
        xMacInfo.select_m1ch > 9 || 
        xMacInfo.select_m2ch > 9 ||
        xMacInfo.vref < 3200 || xMacInfo.vref > 3400)
    {
		xMacInfo.mode_index=0x01;
		xMacInfo.select_m1ch=0x00;
		xMacInfo.select_m2ch=0x00;
		xMacInfo.baud=460800;
		xMacInfo.send_rate=50;
		xMacInfo.vref=3300;  
		
    }
}
/**
 * @brief 协议解析函数，处理接收到的AT指令并执行相应操作
 * 
 * @param data 接收到的数据缓冲区（以uint8_t数组形式存储的AT指令字符串）
 * @param len  数据长度（指令字符串的有效长度）
 * 
 * @note 支持的AT指令格式：
 *       - "AT"                  : 简单测试指令，回复"OK"
 *       - "AT+MODE=<mode>"      : 设置工作模式（0~4）
 *       - "AT+M1CH=<channel>"   : 设置M1通道（0~9），并强制切到模式3
 *       - "AT+M2CH=<channel>"   : 设置M2通道（0~9），并强制切到模式4
 *       - "AT+BAUD=<baudrate>"  : 设置串口波特率（110~1000000）
 *       - "AT+RATE=<rate>"      : 设置发送速率（0~10000）
 * 
 * @note 所有成功操作均会保存配置到Flash，并回复"OK"；失败则回复"ERROR"。
 */
void protocol_analysis(uint8_t * data, uint8_t len)
{
    if (strncmp((char*)data, "AT", 2) == 0 && len <= 4)
    {
        USB_printf("OK\n");
    }

    else if (strncmp((char*)data, "AT+MODE=", 8) == 0 && len <= 15)
    {
        int mode = atoi((char*)data + 8);

        if (mode >= 0 && mode <= 0x0C)
        {
            xMacInfo.mode_index = mode;
            save_xMacInfo_to_flash();
            USB_printf("OK\n");
        }
        else
        {
            USB_printf("ERROR\n");
        }
    }

    else if (strncmp((char*)data, "AT+M1CH=", 8) == 0 && len <= 15)
    {
        int channel = atoi((char*)data + 8);

        if (channel >= 0 && channel <= 9)
        {
            xMacInfo.select_m1ch = channel;
            xMacInfo.mode_index = 0x09;
            save_xMacInfo_to_flash();
            USB_printf("OK\n");
        }
        else
        {
            USB_printf("ERROR\n");
        }
    }

    else if (strncmp((char*)data, "AT+M2CH=", 8) == 0 && len <= 15)
    {
        int channel = atoi((char*)data + 8);

        if (channel >= 0 && channel <= 9)
        {
            xMacInfo.select_m2ch = channel;
            xMacInfo.mode_index = 0x0A;
            save_xMacInfo_to_flash();
            USB_printf("OK\n");
        }
        else
        {
            USB_printf("ERROR\n");
        }
    }

    else if (strncmp((char*)data, "AT+BAUD=", 8) == 0 && len <= 20)
    {
        int baud = atoi((char*)data + 8);

        if (baud >= 110 && baud <= 1000000)
        {
            xMacInfo.baud = baud;
            save_xMacInfo_to_flash();
            USB_printf("OK\n");
        }
        else
        {
            USB_printf("ERROR\n");
        }
    }

    else if (strncmp((char*)data, "AT+RATE=", 8) == 0 && len <= 20)
    {
        int rate = atoi((char*)data + 8);

        if (rate >= 0 && rate <= 10000)
        {
            xMacInfo.send_rate = rate;
            save_xMacInfo_to_flash();
            USB_printf("OK\n");
        }
        else
        {
            USB_printf("ERROR\n");
        }
    }

    else if (strncmp((char*)data, "AT+VREF=", 8) == 0 && len <= 20)
    {
        int vref = atoi((char*)data + 8);

        if (vref >= 3200 && vref <= 3400)
        {
            xMacInfo.vref = vref;
            save_xMacInfo_to_flash();
            USB_printf("OK\n");
        }
        else
        {
            USB_printf("ERR\n");
        }
    }
}

