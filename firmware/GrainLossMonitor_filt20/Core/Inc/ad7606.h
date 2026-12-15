#ifndef __AD7606_H__
#define __AD7606_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#define AD7606_CHANNEL_COUNT      8U
#define AD7606_RANGE_MV           10000L
/* The module uses DOUTB only: AIN5-8 are followed by AIN1-4. */
#define AD7606_SPI_WORD_COUNT     AD7606_CHANNEL_COUNT
extern int16_t ad7606_code[AD7606_CHANNEL_COUNT];
extern float ad7606_mv[AD7606_CHANNEL_COUNT];
 void AD7606_Init(void);
 void DWT_Delay_Init(void);
 void DWT_DelayUs(uint32_t us);


#ifdef __cplusplus
}
#endif
#endif /*__AD7606_H__ */

