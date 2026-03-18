#include "pid_common.h"
#include "pid_logger.h"
#include "pid_mpu6050.h"
#include "pid_pwm.h"

#include <Driver_USART.h>
#include <stm32f4xx_hal.h.>
#include <system_stm32f4xx.h>

#include <stdint.h>
#include <string.h>

/************************ D A T A ************************/

/* osMessage Queue used to transfer raw sensor data for processing and actuation */
osMessageQueueId_t sensor_to_actuator_raw_queue = NULL;
/* osMessage Queue used to transfer processed sensor to logger */
osMessageQueueId_t sensor_to_actuator_processed_queue = NULL;

/************************ P R O T O T Y P E ************************/
/**
 * @brief Initializes the RCC (Reset and Clock Control) to set up the system clock.
 *
 */
static void init_Clock(void);

/**
 * @brief Initialize all common osMessageQueues
 *
 */
static void init_OsQueues(void);

/************************ P U B L I C  F U N C T I O N S ************************/
int main()
{
    /* Update System Clock */
    init_Clock();
    SystemCoreClockUpdate();

    /* Initialize osKernel */
    osKernelInitialize();

    /* Initialize Os Message Queues */
    init_OsQueues();
    /* Initialize MPU6050 Interface and Threads */
    pid_mpu6050_Init();
    /* Initialize PWM Controller Thread and Timer Config */
    pid_pwm_Init();
    /* Initialize UART Interface for Logger */
    pid_logger_Init();

    /* Start Kernel */
    osKernelStart();

    return 0;
}

/* RTOS Idle Thread */
void osRtxidleThread(void *arg)
{
    (void)arg;
    for (;;)
    {
        __NOP();
    }
}

/************************ P R I V A T E  F U N C T I O N S ************************/

static void init_Clock(void)
{
    /* Enable HSE */
    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY))
        ;

    /* Configure PLL */
    RCC->PLLCFGR = (CLK_PLLM << RCC_PLLCFGR_PLLM_Pos) | /* PLLM = 25 */
                   (CLK_PLLN << RCC_PLLCFGR_PLLN_Pos) | /* PLLN = 336 */
                   (CLK_PLLP << RCC_PLLCFGR_PLLP_Pos) | /* PLLP = 4 (00=2, 01=4) */
                   RCC_PLLCFGR_PLLSRC_HSE;              /* HSE as source */

    /* Enable PLL */
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY))
        ;

    /* Configure Flash latency (VERY IMPORTANT) */
    FLASH->ACR = FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_LATENCY_2WS; /* 84MHz requires 2 wait states */

    /* Set prescalers */
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1;  /* AHB = 84 MHz */
    RCC->CFGR |= RCC_CFGR_PPRE1_DIV2; /* APB1 = 42 MHz */
    RCC->CFGR |= RCC_CFGR_PPRE2_DIV1; /* APB2 = 84 MHz */

    /* Switch to PLL */
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL)
        ;
}

static void init_OsQueues(void)
{
    osMessageQueueAttr_t sensor_to_actuator_raw_queue_attr = {
        .name = "sensor_to_actuator_raw_queue",
    };
    osMessageQueueAttr_t sensor_to_actuator_processed_queue_attr = {
        .name = "sensor_to_actuator_processed_queue",
    };
    sensor_to_actuator_raw_queue =
        osMessageQueueNew(10, sizeof(pid_sensor_data_queue_t), &sensor_to_actuator_raw_queue_attr);
    sensor_to_actuator_processed_queue =
        osMessageQueueNew(10, sizeof(pid_sensor_data_queue_t), &sensor_to_actuator_processed_queue_attr);
}