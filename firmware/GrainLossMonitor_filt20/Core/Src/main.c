#include "main.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"
#include "ad7606.h"
#include <string.h>
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include "systemclock.h"
#include "logic.h"
#include "save_info.h"
#include "filt20_stream.h"
/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  MX_SPI1_Init();
  MX_USB_DEVICE_Init();
	read_xMacInfo_from_flash();
  DWT_Delay_Init();
  HAL_Delay(100U);
  AD7606_Init();


  if (HAL_TIM_Base_Start_IT(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
	
	
  while (1)
  { 
		      for(int i=1; i<=xMacInfo.send_rate; i++){
             HAL_Delay(0);
					}
		           switch(xMacInfo.mode_index)
            {
                case 0x01:
                    send_mode1();//default--Support waveform display
                    break;

                case 0x02:
                    send_mode2();//ascii show
                    break;

                case 0x03:
									  send_mode3();
                    break;
                case 0x04:
									  send_mode4();                    
                    break;
                case 0x05:
                    send_mode5();
                    break;
                case 0x06:
                    send_mode6();
                    break;	
                case 0x07:
                    send_mode7();
                    break; 
                case 0x08:
                    send_mode8();
                    break;									
                case 0x09:
                    send_mode1_ch(xMacInfo.select_m1ch);//ascii show - mode1 single channel
                    break;
                case 0x0A:
                    send_mode2_ch(xMacInfo.select_m2ch);//ascii show - mode2 single channel
                    break;									
                case 0x0B:
                    /* 20 Hz 四阶巴特沃斯 SOS 级联 + 前后向（零相位）滤波。
                     * 40 kHz 抽取到 2 kHz，凑满 2000 点成段处理后整段发出。
                     * 输出格式 <v>:原始mV,滤波mV —— VOFA+ 两条曲线直接对比。 */
                    (void)FILT20_ProcessPending();
                    break;
                case 0x0C:
                    /* 同一组 biquad，只跑正向（因果），逐点输出，延迟约 21 ms。
                     * 输出格式 <v>:滤波值 —— 单列，保证 2 kHz 不丢点。 */
                    (void)FILT20_ProcessPending();
                    break;
                case 0x0D:
                    /* 压平模式：20 Hz 零相位 + 1.2 Hz 零相位 FIR（2401 抽头）。
                     * 输出格式 <v>:raw,flat —— 两列，延迟约 1.6 s。 */
                    (void)FILT20_ProcessPending();
                    break;
                case 0xFF:
                    break;

                default:
                    break;
            }  

  }
}
/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
