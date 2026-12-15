#include "logic.h"
#include "ad7606.h"
#include "usbd_cdc_if.h"


void send_mode1()//ad7606_mv[0]
{
   USB_printf("<v>:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",ad7606_mv[0],ad7606_mv[1],ad7606_mv[2],ad7606_mv[3],ad7606_mv[4],ad7606_mv[5],ad7606_mv[6],ad7606_mv[7]);
}
void send_mode3()
{
   USB_printf("<v>:%.3f,%.3f\r\n",ad7606_mv[0],ad7606_mv[1]);
}
void send_mode4()
{
   USB_printf("<v>:%.3f,%.3f,%.3f\r\n",ad7606_mv[0],ad7606_mv[1],ad7606_mv[2]);
}
void send_mode5()
{
   USB_printf("<v>:%.3f,%.3f,%.3f,%.3f\r\n",ad7606_mv[0],ad7606_mv[1],ad7606_mv[2],ad7606_mv[3]);
}
void send_mode6()
{
   USB_printf("<v>:%.3f,%.3f,%.3f,%.3f,%.3f\r\n",ad7606_mv[0],ad7606_mv[1],ad7606_mv[2],ad7606_mv[3],ad7606_mv[4]);
}
void send_mode7()
{
   USB_printf("<v>:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",ad7606_mv[0],ad7606_mv[1],ad7606_mv[2],ad7606_mv[3],ad7606_mv[4],ad7606_mv[5]);
}
void send_mode8()
{
   USB_printf("<v>:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",ad7606_mv[0],ad7606_mv[1],ad7606_mv[2],ad7606_mv[3],ad7606_mv[4],ad7606_mv[5],ad7606_mv[6]);
}

/******************************Output ten ADC sampling values*********************************************/

void send_mode2()
{

    USB_printf("CH0:%05d  %.3fV\n", ad7606_code[0],ad7606_mv[0] );
    USB_printf("CH1:%05d  %.3fV\n", ad7606_code[1],ad7606_mv[1] );
    USB_printf("CH2:%05d  %.3fV\n", ad7606_code[2],ad7606_mv[2] );
    USB_printf("CH3:%05d  %.3fV\n", ad7606_code[3],ad7606_mv[3] );
    USB_printf("CH4:%05d  %.3fV\n", ad7606_code[4],ad7606_mv[4] );
    USB_printf("CH5:%05d  %.3fV\n", ad7606_code[5],ad7606_mv[5] );
    USB_printf("CH6:%05d  %.3fV\n", ad7606_code[6],ad7606_mv[6] );
    USB_printf("CH7:%05d  %.3fV\n", ad7606_code[7],ad7606_mv[7] );
}
void send_mode1_ch(uint8_t ch)
{
	
	USB_printf("<%d>:%.3f\n",ch,ad7606_mv[ch]);
}
/******************************Output single channel ADC sampling value*************************************/
void send_mode2_ch(uint8_t ch)
{
	USB_printf("CH%d:%d  %.3fV\n",ch, ad7606_code[ch], ad7606_mv[ch]);
}