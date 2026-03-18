#include "pid_logger.h"
#include "pid_common.h"
#include "pid_mpu6050.h"

#include <Driver_USART.h>

/************************ D A T A ************************/

extern osMessageQueueId_t control_to_logger_processed_queue;
static osEventFlagsId_t uart_logger_thread_event_flags_id;

static osThreadId_t pid_logger_log_processed_data_thread_id;

#define UART_LOG_BUFFER_SIZE 	(sizeof(mpu6050_processed_data_t) + sizeof(uint32_t) + 1)

/************************ P R O T O T Y P E ************************/
/**
 * @brief osThread used to log processed sensor data
 *
 * @param [in] arg osThread Argument
 *
 */
static void logger_LogProcessedDataThread(void *arg);

/**
 * @brief UART1 Event Callback
 *
 * @param event UART ISR Event
 */
static void logger_UartCallback(uint32_t event);

/**
 * @brief RTOS Constructs Init for logger
 *
 * @return bool, true is successful, false otherwise
 */
static bool logger_RtosInit(void);

/************************ P U B L I C  F U N C T I O N S ************************/

bool pid_logger_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();

    bool result = false;

    uint32_t usart_control_flags = ARM_USART_MODE_ASYNCHRONOUS | ARM_USART_DATA_BITS_8 | ARM_USART_STOP_BITS_1 |
                                   ARM_USART_PARITY_NONE | ARM_USART_FLOW_CONTROL_NONE;
    if (Driver_USART1.Initialize(logger_UartCallback) != ARM_DRIVER_OK)
    {
        result = false;
    }
    else if (Driver_USART1.PowerControl(ARM_POWER_FULL) != ARM_DRIVER_OK)
    {
        result = false;
    }
    else if (Driver_USART1.Control(usart_control_flags, UART_BAUDRATE) != ARM_DRIVER_OK)
    {
        result = false;
    }
    else if (Driver_USART1.Control(ARM_USART_CONTROL_TX, 1) != ARM_DRIVER_OK)
    {
        result = false;
    }
    else if (logger_RtosInit() != true)
    {
        result = false;
    }
    else
    {
        result = true;
    }

    return result;
}

/************************ P R I V A T E  F U N C T I O N S ************************/

static bool logger_RtosInit(void)
{
    bool thread_creation_successful = false;
    pid_logger_log_processed_data_thread_id = osThreadNew(logger_LogProcessedDataThread, NULL, NULL);
    if (pid_logger_log_processed_data_thread_id != NULL)
    {
        thread_creation_successful = true;
    }

    osEventFlagsAttr_t event_flags_attr = {
        .name = "logger_thread_event_flags",
    };
    uart_logger_thread_event_flags_id = osEventFlagsNew(&event_flags_attr);
    return thread_creation_successful;
}

static void logger_LogProcessedDataThread(void *arg)
{
    (void)arg;
    while (1)
    {
        pid_sensor_data_queue_t processed_queue_data;
        osStatus_t status =
            osMessageQueueGet(control_to_logger_processed_queue, &processed_queue_data, NULL, osWaitForever);

        if (status == osOK)
        {
            uint8_t buffer[UART_LOG_BUFFER_SIZE] = {0u}; /* 5u = PWM Signal + \n */
            (void)memset(&buffer[0u], 0u, sizeof(buffer));
            /* Transmit the processed sensor data over UART */
            (void)memcpy(&buffer[0u], &processed_queue_data.processed_sensor_data, sizeof(mpu6050_processed_data_t));
			(void)memcpy(&buffer[sizeof(mpu6050_processed_data_t)], &processed_queue_data.duty_cycle, sizeof(uint32_t));
            buffer[UART_LOG_BUFFER_SIZE - 1u] = '\n';
            Driver_USART1.Send(buffer, sizeof(buffer));
            uint32_t os_flags = osEventFlagsWait(uart_logger_thread_event_flags_id,
                                                 LOGGER_UART_TRANSFER_COMPLETE_FLAG | LOGGER_UART_TRANSFER_ERROR_FLAG,
                                                 osFlagsWaitAny, osWaitForever);
        }
    }
}

void logger_UartCallback(uint32_t event)
{
    /* clang-format off */
    switch (event)
    {
        case ARM_USART_EVENT_SEND_COMPLETE:
        {
            osEventFlagsSet(uart_logger_thread_event_flags_id, LOGGER_UART_TRANSFER_COMPLETE_FLAG);
            break;
        }
        default:
		{
            osEventFlagsSet(uart_logger_thread_event_flags_id, LOGGER_UART_TRANSFER_ERROR_FLAG);
			break;
		}
    }
    /* clang-format on */
}