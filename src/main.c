#include "main.h"
#include "gpio.h"
#include "Uart.h"
// include other CubeMX init headers as needed

/*  CODE BEGIN Includes */
#include "app.h"   
/*  CODE END Includes */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART6_UART_Init();  // <-- must exist if using USART6
  // MX_TIMx_Init();       // optional if you use a timer, but our code uses HAL_GetTick()

  /*  CODE BEGIN 2 */
  App_Init();    // initialize FSM/parser/executor state
  App_Start();   // start USART6 RX interrupt
  /*  CODE END 2 */

  while (1)
  {
    /* CODE BEGIN WHILE */
    App_Task();   // run the app "scheduler": parse bytes, run executor, dispatch events

    // optional: sleep until next interrupt to reduce CPU use
    // __WFI();
    /* USER CODE END WHILE */

    /*  CODE BEGIN 3 */
  }
}