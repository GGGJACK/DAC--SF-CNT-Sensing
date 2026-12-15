#include "ad7606.h"
#include "spi.h"
#include "filt20_stream.h"

static uint16_t ad7606_raw[AD7606_CHANNEL_COUNT];
int16_t ad7606_code[AD7606_CHANNEL_COUNT];
float ad7606_mv[AD7606_CHANNEL_COUNT];
static uint16_t ad7606_spi_tx[AD7606_SPI_WORD_COUNT] = {
  0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFFU,
  0xFFFFU, 0xFFFFU, 0xFFFFU, 0xFFFFU
};
static uint16_t ad7606_spi_rx[AD7606_SPI_WORD_COUNT];
static volatile uint8_t ad7606_dma_busy = 0U;
static volatile uint32_t ad7606_dma_error_count = 0U;
 void AD7606_Init(void);
 void DWT_Delay_Init(void);
static void AD7606_Reset(void);
static void AD7606_SetOversampling(uint8_t mode);



 void AD7606_Init(void)
{
  HAL_GPIO_WritePin(AD7606_CS_GPIO_Port, AD7606_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(AD7606_CONVST_GPIO_Port, AD7606_CONVST_Pin, GPIO_PIN_SET);
  AD7606_SetOversampling(0);
  AD7606_Reset();
}
 void DWT_Delay_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

 void DWT_DelayUs(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = us * (HAL_RCC_GetHCLKFreq() / 1000000U);

  while ((DWT->CYCCNT - start) < ticks)
  {
  }
}
static void AD7606_Reset(void)
{
  HAL_GPIO_WritePin(AD7606_RST_GPIO_Port, AD7606_RST_Pin, GPIO_PIN_RESET);
  DWT_DelayUs(1);
  HAL_GPIO_WritePin(AD7606_RST_GPIO_Port, AD7606_RST_Pin, GPIO_PIN_SET);
  DWT_DelayUs(2);
  HAL_GPIO_WritePin(AD7606_RST_GPIO_Port, AD7606_RST_Pin, GPIO_PIN_RESET);
  DWT_DelayUs(1);
}

static void AD7606_SetOversampling(uint8_t mode)
{
  GPIO_PinState os0 = GPIO_PIN_RESET;
  GPIO_PinState os1 = GPIO_PIN_RESET;
  GPIO_PinState os2 = GPIO_PIN_RESET;
  switch (mode)
  {
    case 1: os2 = GPIO_PIN_SET; break;                     /* 2x */
    case 2: os1 = GPIO_PIN_SET; break;                     /* 4x */
    case 3: os1 = GPIO_PIN_SET; os2 = GPIO_PIN_SET; break; /* 8x */
    case 4: os0 = GPIO_PIN_SET; break;                     /* 16x */
    case 5: os0 = GPIO_PIN_SET; os2 = GPIO_PIN_SET; break; /* 32x */
    case 6: os0 = GPIO_PIN_SET; os1 = GPIO_PIN_SET; break; /* 64x */
    default: break;                                        /* no oversampling */
  }

  HAL_GPIO_WritePin(AD7606_OS0_GPIO_Port, AD7606_OS0_Pin, os0);
  HAL_GPIO_WritePin(AD7606_OS1_GPIO_Port, AD7606_OS1_Pin, os1);
  HAL_GPIO_WritePin(AD7606_OS2_GPIO_Port, AD7606_OS2_Pin, os2);
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM4)
  {
    if (ad7606_dma_busy == 0U)
    {
      HAL_GPIO_WritePin(AD7606_CONVST_GPIO_Port, AD7606_CONVST_Pin,GPIO_PIN_RESET);
      DWT_DelayUs(1U);
      HAL_GPIO_WritePin(AD7606_CONVST_GPIO_Port, AD7606_CONVST_Pin,GPIO_PIN_SET);
    }
    else
    {
      ad7606_dma_error_count++;
    }
  }
}
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin != AD7606_BUSY_Pin)
  {
    return;
  }

  if (ad7606_dma_busy != 0U)
  {
    ad7606_dma_error_count++;
    return;
  }

  ad7606_dma_busy = 1U;
  HAL_GPIO_WritePin(AD7606_CS_GPIO_Port, AD7606_CS_Pin, GPIO_PIN_RESET);

  if (HAL_SPI_TransmitReceive_DMA(&hspi1,
                                  (uint8_t *)ad7606_spi_tx,
                                  (uint8_t *)ad7606_spi_rx,
                                  AD7606_SPI_WORD_COUNT) != HAL_OK)
  {
    HAL_GPIO_WritePin(AD7606_CS_GPIO_Port, AD7606_CS_Pin, GPIO_PIN_SET);
    ad7606_dma_busy = 0U;
    ad7606_dma_error_count++;
  }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi->Instance == SPI1)
  {
    HAL_GPIO_WritePin(AD7606_CS_GPIO_Port, AD7606_CS_Pin, GPIO_PIN_SET);

    for (uint8_t stream_index = 0U;
         stream_index < AD7606_SPI_WORD_COUNT;
         stream_index++)
    {
      uint8_t channel_index =//4 5 6 7 8 1 2 3 4 
        (uint8_t)((stream_index + 4U) % AD7606_CHANNEL_COUNT);

      ad7606_raw[channel_index] = ad7606_spi_rx[stream_index];
 			if(ad7606_raw[channel_index]>>15 ==1)  //判断最高位是否为1， 为1时表示为负数值
		{
			//Polar_flag[i]=1;  //负数标记位
			ad7606_code[channel_index] = 32768-(ad7606_raw[channel_index] & 0x7fff);  //得到负数码值
			ad7606_code[channel_index]=-1*ad7606_code[channel_index];
		}
		
		else
		{
			ad7606_code[channel_index]=ad7606_raw[channel_index];  //不为负数，则正常转换码值输出
		}
			
     // ad7606_code[channel_index] = (int16_t)ad7606_raw[channel_index];
		  ad7606_mv[channel_index]=(float)ad7606_code[channel_index]*5.f/32768.f;
    }

    /* 40 kHz 原始样本送入 20 Hz 滤波链（内部按 mode_index 决定是否累计） */
    FILT20_Push(ad7606_mv[FILT20_Channel()]);
    ad7606_dma_busy = 0U;
  }
}
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi->Instance == SPI1)
  {
    HAL_GPIO_WritePin(AD7606_CS_GPIO_Port, AD7606_CS_Pin, GPIO_PIN_SET);
    ad7606_dma_busy = 0U;
    ad7606_dma_error_count++;
  }
}