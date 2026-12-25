#include "sys.h"
#include "ucos_ii.h" /* OSTimeDlyHMSM used by GetEchoTimer */
 
void hcsr04_NVIC(void);
void Delay_Ms(uint16_t time);
void Delay_Us(uint16_t time);
extern void Hcsr04Init(void);
extern float Hcsr04GetLength(void );
extern float Hcsr04GetLength2(void );

