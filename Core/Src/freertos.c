/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "spi.h"
#include "usart.h"
#include "queue.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/*
 * Protocol: a packet is a string of non-zero bytes terminated by 0x00.
 *
 * SPI (master, full duplex): every transaction is one fixed frame of
 * BUFFER_SIZE bytes. MOSI carries the next packet from UART padded with
 * zeros (or only zeros when there is nothing to send, just to poll the
 * slave). MISO carries a packet from the slave; a frame starting with 0x00
 * means "slave has nothing to send".
 *
 * UART: received bytes are split into packets on 0x00. Data without a
 * terminator is also forwarded when it reaches PACKET_MAX_LEN bytes or the
 * line stays idle for UART_IDLE_FLUSH_MS. Packets from SPI are sent to UART
 * together with the 0x00 terminator.
 */
#define BUFFER_SIZE           255U              /* SPI frame size and UART RX ring size */
#define PACKET_MAX_LEN        (BUFFER_SIZE - 1U) /* UART->SPI payload, frame always keeps a 0x00 */
#define QUEUE_LENGTH          10U

#define SPI_POLL_PERIOD_MS    10U   /* poll period of the slave when there is nothing to send */
#define SPI_XFER_TIMEOUT_MS   50U   /* one frame at 1 Mbit/s takes ~2 ms */
#define UART_POLL_PERIOD_MS   1U    /* RX ring (255 bytes) fills in ~22 ms at 115200 */
#define UART_IDLE_FLUSH_MS    20U   /* forward unterminated data after this pause */

typedef struct
{
  uint16_t len;                  /* payload length, without the 0x00 terminator */
  uint8_t  data[BUFFER_SIZE];
} Packet_t;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
QueueHandle_t xQueueUSARTtoSPI;
QueueHandle_t xQueueSPItoUSART;

/* SPI side (used only by TaskSPI and the SPI DMA callbacks) */
static uint8_t spiTxFrame[BUFFER_SIZE];
static uint8_t spiRxFrame[BUFFER_SIZE];
static Packet_t spiPacket;
static volatile bool spiXferError = false;

/* UART side (used only by TaskUSART and the UART callbacks) */
static uint8_t uartRxRing[BUFFER_SIZE];       /* circular DMA buffer */
static uint8_t uartTxBuf[BUFFER_SIZE + 1U];   /* payload + 0x00 */
static Packet_t uartRxPacket;                 /* packet being assembled from UART */
static Packet_t uartTxPacket;
static volatile bool uartRxRestartRequest = false;

/* USER CODE END Variables */
/* Definitions for TaskSPI */
osThreadId_t TaskSPIHandle;
const osThreadAttr_t TaskSPI_attributes = {
  .name = "TaskSPI",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for TaskUSART */
osThreadId_t TaskUSARTHandle;
const osThreadAttr_t TaskUSART_attributes = {
  .name = "TaskUSART",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static HAL_StatusTypeDef SPI_TransferFrame(void);
static void UART_StartRx(void);
static uint16_t UART_RxWritePos(void);
/* USER CODE END FunctionPrototypes */

void vTaskSPI(void *argument);
void vTaskUSART(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  xQueueUSARTtoSPI = xQueueCreate(QUEUE_LENGTH, sizeof(Packet_t));
  xQueueSPItoUSART = xQueueCreate(QUEUE_LENGTH, sizeof(Packet_t));
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of TaskSPI */
  TaskSPIHandle = osThreadNew(vTaskSPI, NULL, &TaskSPI_attributes);

  /* creation of TaskUSART */
  TaskUSARTHandle = osThreadNew(vTaskUSART, NULL, &TaskUSART_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* Not enough FreeRTOS heap (configTOTAL_HEAP_SIZE) - stop here, do not run half-initialized */
  if ((xQueueUSARTtoSPI == NULL) || (xQueueSPItoUSART == NULL) ||
      (TaskSPIHandle == NULL) || (TaskUSARTHandle == NULL))
  {
    Error_Handler();
  }
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_vTaskSPI */
/**
  * @brief  Function implementing the TaskSPI thread.
  *         SPI master: sends packets from UART, polls the slave and forwards
  *         its packets to UART.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_vTaskSPI */
void vTaskSPI(void *argument)
{
  /* USER CODE BEGIN vTaskSPI */
  /* Infinite loop */
  for(;;)
  {
    /* Whatever the slave sends must have a place to go: wait while UART side is full */
    if (uxQueueSpacesAvailable(xQueueSPItoUSART) == 0U)
    {
      osDelay(1);
      continue;
    }

    /* Next packet from UART, or an empty (all zeros) frame to poll the slave */
    memset(spiTxFrame, 0, sizeof(spiTxFrame));
    if (xQueueReceive(xQueueUSARTtoSPI, &spiPacket, pdMS_TO_TICKS(SPI_POLL_PERIOD_MS)) == pdPASS)
    {
      memcpy(spiTxFrame, spiPacket.data, spiPacket.len);
    }

    if (SPI_TransferFrame() != HAL_OK)
    {
      continue;
    }

    /* Packet from the slave: bytes up to the first 0x00 */
    uint16_t len = (uint16_t)strnlen((const char *)spiRxFrame, sizeof(spiRxFrame));
    if (len > 0U)
    {
      spiPacket.len = len;
      memcpy(spiPacket.data, spiRxFrame, len);
      /* Space was checked above and this task is the only producer */
      (void)xQueueSend(xQueueSPItoUSART, &spiPacket, 0);
    }
  }
  /* USER CODE END vTaskSPI */
}

/* USER CODE BEGIN Header_vTaskUSART */
/**
* @brief Function implementing the TaskUSART thread.
*        Splits UART RX stream into packets for SPI and sends packets from SPI.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_vTaskUSART */
void vTaskUSART(void *argument)
{
  /* USER CODE BEGIN vTaskUSART */
  uint16_t rxReadPos = 0;
  bool packetReady = false;
  TickType_t lastRxTick = xTaskGetTickCount();

  uartRxPacket.len = 0;
  UART_StartRx();

  /* Infinite loop */
  for(;;)
  {
    /* Reception was stopped by a UART error (see HAL_UART_ErrorCallback) */
    if (uartRxRestartRequest)
    {
      uartRxRestartRequest = false;
      UART_StartRx();
      rxReadPos = 0;
    }

    // ======================== Incoming Packet Handler (UART -> SPI) ===============
    uint16_t writePos = UART_RxWritePos();
    if (writePos != rxReadPos)
    {
      lastRxTick = xTaskGetTickCount();
    }

    for (;;)
    {
      if (packetReady)
      {
        /* Queue full: leave the rest in the ring and try again on the next tick */
        if (xQueueSend(xQueueUSARTtoSPI, &uartRxPacket, 0) != pdPASS)
        {
          break;
        }
        packetReady = false;
        uartRxPacket.len = 0;
      }

      if (rxReadPos == writePos)
      {
        break;
      }

      uint8_t byte = uartRxRing[rxReadPos];
      rxReadPos = (uint16_t)((rxReadPos + 1U) % BUFFER_SIZE);

      if (byte == 0x00U)
      {
        packetReady = (uartRxPacket.len > 0U);   /* skip empty packets */
      }
      else
      {
        uartRxPacket.data[uartRxPacket.len++] = byte;
        packetReady = (uartRxPacket.len >= PACKET_MAX_LEN);
      }
    }

    /* Data without terminator: forward it once the line is quiet */
    if (!packetReady && (uartRxPacket.len > 0U) &&
        ((xTaskGetTickCount() - lastRxTick) >= pdMS_TO_TICKS(UART_IDLE_FLUSH_MS)))
    {
      packetReady = true;
    }

    // ======================== Outgoing Packet Handler (SPI -> UART) ===============
    if (huart1.gState == HAL_UART_STATE_READY)
    {
      if (xQueueReceive(xQueueSPItoUSART, &uartTxPacket, 0) == pdPASS)
      {
        memcpy(uartTxBuf, uartTxPacket.data, uartTxPacket.len);
        uartTxBuf[uartTxPacket.len] = 0x00U;
        (void)HAL_UART_Transmit_DMA(&huart1, uartTxBuf, (uint16_t)(uartTxPacket.len + 1U));
      }
    }

    osDelay(UART_POLL_PERIOD_MS);
  }
  /* USER CODE END vTaskUSART */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* One full-duplex SPI frame: spiTxFrame out, spiRxFrame in. Blocks the calling task. */
static HAL_StatusTypeDef SPI_TransferFrame(void)
{
  (void)ulTaskNotifyTake(pdTRUE, 0);   /* drop a stale notification, if any */
  spiXferError = false;

  if (HAL_SPI_TransmitReceive_DMA(&hspi1, spiTxFrame, spiRxFrame, BUFFER_SIZE) != HAL_OK)
  {
    (void)HAL_SPI_Abort(&hspi1);
    return HAL_ERROR;
  }

  if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SPI_XFER_TIMEOUT_MS)) == 0U)
  {
    (void)HAL_SPI_Abort(&hspi1);
    return HAL_TIMEOUT;
  }

  return spiXferError ? HAL_ERROR : HAL_OK;
}

static void UART_StartRx(void)
{
  memset(uartRxRing, 0, sizeof(uartRxRing));
  (void)HAL_UART_Receive_DMA(&huart1, uartRxRing, BUFFER_SIZE); /* DMA in circular mode */
}

/* Index in uartRxRing where DMA will write the next byte */
static uint16_t UART_RxWritePos(void)
{
  uint16_t pos = (uint16_t)(BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart1.hdmarx));
  return (pos >= BUFFER_SIZE) ? 0U : pos;
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi == &hspi1)
  {
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR((TaskHandle_t)TaskSPIHandle, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  if (hspi == &hspi1)
  {
    BaseType_t woken = pdFALSE;
    spiXferError = true;
    vTaskNotifyGiveFromISR((TaskHandle_t)TaskSPIHandle, &woken);
    portYIELD_FROM_ISR(woken);
  }
}

/* HAL stops DMA reception on any RX error (overrun, noise, framing) - restart it from the task */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    uartRxRestartRequest = true;
  }
}

/* USER CODE END Application */

