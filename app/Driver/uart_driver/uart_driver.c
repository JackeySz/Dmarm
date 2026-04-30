/**
 * @file        uart_driver.c
 * @author      Jackey_Shuo
 * @Version     V1.0
 * @date        9-December-2023
 * @brief       UART Driver Package(Based on HAL).
 */
 
/* Includes ------------------------------------------------------------------*/
#include "uart_driver.h"
#include "controller_protocal.h"

/* External variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart6;
extern DMA_HandleTypeDef hdma_usart6_rx;
/* Private define -------------------------------------------------------------*/
#define USART1_RX_BUF_LEN      35
#define USART6_RX_BUF_LEN			42u
#define USART6_RX_DATA_FRAME_LEN	(21u)	
/* Private function prototypes -----------------------------------------------*/
__WEAK void USART1_rxDataHandler(uint8_t *rxBuf);
__WEAK void USART6_rxDataHandler(uint8_t *rxBuf);
static void uart_rx_idle_callback(UART_HandleTypeDef* huart);

/* Private typedef -----------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
uint8_t usart1_dma_rxbuf[USART1_RX_BUF_LEN];
uint8_t usart6_dma_rxbuf[2][USART6_RX_BUF_LEN];

/* Exported variables --------------------------------------------------------*/

/* Private functions ---------------------------------------------------------*/
static void dma_m0_rxcplt_callback(DMA_HandleTypeDef *hdma)
{
	// 将当前目标内存设置为Memory1
	hdma->Instance->CR |= (uint32_t)(DMA_SxCR_CT);
	USART6_rxDataHandler(usart6_dma_rxbuf[0]);
}

static void dma_m1_rxcplt_callback(DMA_HandleTypeDef *hdma)
{
	// 将当前目标内存设置为Memory0
	hdma->Instance->CR &= ~(uint32_t)(DMA_SxCR_CT);
	USART6_rxDataHandler(usart6_dma_rxbuf[1]);
}
/* Exported functions --------------------------------------------------------*/
/**
  * @brief   callback this function when uart interrupt 
  * @param   uart IRQHandler id
  * @usage   call in uart handler function USARTx_IRQHandler()
  */
void DRV_UART_IRQHandler(UART_HandleTypeDef *huart)
{
    // 判断是否为空闲中断
	if( __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) &&
		__HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE))
	{
		__HAL_UART_CLEAR_IDLEFLAG(huart);	
		
		if(huart == &huart1)
		{
			/* clear DMA transfer complete flag */
			__HAL_DMA_DISABLE(huart->hdmarx);
			/* handle dbus data dbus_buf from DMA */
			USART1_rxDataHandler(usart1_dma_rxbuf);
			memset(usart1_dma_rxbuf, 0, USART1_RX_BUF_LEN);
			__HAL_DMA_SET_COUNTER(huart->hdmarx, USART1_RX_BUF_LEN);
			
			haurt_heart_beat_info.offline_cnt = 0;
			
			/* restart dma transmission */	  
			__HAL_DMA_ENABLE(huart->hdmarx);
		} 
		else if (huart == &huart6)
		{

	/* clear DMA transfer complete flag */
			__HAL_DMA_DISABLE(huart->hdmarx);

			/* handle dbus data dbus_buf from DMA */
			if ((USART6_RX_BUF_LEN - huart->hdmarx->Instance->NDTR) == USART6_RX_DATA_FRAME_LEN)
			{
				if(huart->hdmarx->Instance->CR & DMA_SxCR_CT)
					huart->hdmarx->XferM1CpltCallback(huart->hdmarx);
				else
					huart->hdmarx->XferCpltCallback(huart->hdmarx);
			}
			/* restart dma transmission */
			__HAL_DMA_SET_COUNTER(huart->hdmarx, USART6_RX_BUF_LEN);
			__HAL_DMA_ENABLE(huart->hdmarx);	  
		}  
	}
	
	
}
/**
 *	@brief	start double buffer dma transfer with no interrupt
 */
static HAL_StatusTypeDef DMAEx_MultiBufferStart_NoIT(DMA_HandleTypeDef *hdma, \
                                                    uint32_t SrcAddress, \
                                                    uint32_t DstAddress, \
                                                    uint32_t SecondMemAddress, \
                                                    uint32_t DataLength)
{
    HAL_StatusTypeDef status = HAL_OK;

    /* Memory-to-memory transfer not supported in double buffering mode */
    if (hdma->Init.Direction == DMA_MEMORY_TO_MEMORY)
    {
		hdma->ErrorCode = HAL_DMA_ERROR_NOT_SUPPORTED;
		return HAL_ERROR;
    }   

	/* Set the UART DMA transfer complete callback */
	/* Current memory buffer used is Memory 1 callback */
	hdma->XferCpltCallback   = dma_m0_rxcplt_callback;
	/* Current memory buffer used is Memory 0 callback */
	hdma->XferM1CpltCallback = dma_m1_rxcplt_callback;	

	/* Check callback functions */
	if ((NULL == hdma->XferCpltCallback) || (NULL == hdma->XferM1CpltCallback))
	{
	hdma->ErrorCode = HAL_DMA_ERROR_PARAM;
	return HAL_ERROR;
	}
	
	/* Process locked */
	__HAL_LOCK(hdma);
	
	if(HAL_DMA_STATE_READY == hdma->State)
	{	
		/* Change DMA peripheral state */
		hdma->State = HAL_DMA_STATE_BUSY;

		/* Initialize the error code */
		hdma->ErrorCode = HAL_DMA_ERROR_NONE;

		/* Enable the Double buffer mode */
		hdma->Instance->CR |= (uint32_t)DMA_SxCR_DBM;

		/* Configure DMA Stream destination address */
		hdma->Instance->M1AR = SecondMemAddress;		

		/* Configure DMA Stream data length */
		hdma->Instance->NDTR = DataLength;		
		
		/* Peripheral to Memory */
		if((hdma->Init.Direction) == DMA_MEMORY_TO_PERIPH)
		{   
			/* Configure DMA Stream destination address */
			hdma->Instance->PAR = DstAddress;

			/* Configure DMA Stream source address */
			hdma->Instance->M0AR = SrcAddress;
		}
		/* Memory to Peripheral */
		else
		{
			/* Configure DMA Stream source address */
			hdma->Instance->PAR = SrcAddress;

			/* Configure DMA Stream destination address */
			hdma->Instance->M0AR = DstAddress;
		}		
		
		/* Clear TC flags */
		__HAL_DMA_CLEAR_FLAG (hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma));
		/* Enable TC interrupts*/
//		hdma->Instance->CR  |= DMA_IT_TC;
		
		/* Enable the peripheral */
		__HAL_DMA_ENABLE(hdma); 
	}
	else
	{
		/* Process unlocked */
		__HAL_UNLOCK(hdma);	  

		/* Return error status */
		status = HAL_BUSY;		
	}
	/* Process unlocked */
	__HAL_UNLOCK(hdma);

	return status; 	
}
/**
  * @brief   clear idle it flag after uart receive a frame data
  * @param   uart IRQHandler id
  * @usage   call in DRV_UART_IRQHandler() function
  */
static void uart_rx_idle_callback(UART_HandleTypeDef* huart)
{
	/* clear idle it flag avoid idle interrupt all the time */
	__HAL_UART_CLEAR_IDLEFLAG(huart);	
	
}

static HAL_StatusTypeDef DMA_Start(DMA_HandleTypeDef *hdma, \
                            uint32_t SrcAddress, \
                            uint32_t DstAddress, \
                            uint32_t DataLength)
{
	HAL_StatusTypeDef status = HAL_OK;
	
	/* Process locked */
	__HAL_LOCK(hdma);
	if(HAL_DMA_STATE_READY == hdma->State)
	{
		/* Change DMA peripheral state */
		hdma->State = HAL_DMA_STATE_BUSY;

		/* Initialize the error code */
		hdma->ErrorCode = HAL_DMA_ERROR_NONE;

		/* Configure the source, destination address and the data length */
		/* Clear DBM bit */
		hdma->Instance->CR &= (uint32_t)(~DMA_SxCR_DBM);

		/* Configure DMA Stream data length */
		hdma->Instance->NDTR = DataLength;

		/* Memory to Peripheral */
		if((hdma->Init.Direction) == DMA_MEMORY_TO_PERIPH)
		{
			/* Configure DMA Stream destination address */
			hdma->Instance->PAR = DstAddress;//外设地址

			/* Configure DMA Stream source address */
			hdma->Instance->M0AR = SrcAddress;//储存器
		}
		/* Peripheral to Memory */
		else
		{
			/* Configure DMA Stream source address */
			hdma->Instance->PAR = SrcAddress;

			/* Configure DMA Stream destination address */
			hdma->Instance->M0AR = DstAddress;
		}

		/* Enable the Peripheral */
		__HAL_DMA_ENABLE(hdma);
	}
	else
	{
		/* Process unlocked */
		__HAL_UNLOCK(hdma);

		/* Return error status */
		status = HAL_BUSY;
	} 
	return status; 	
}


void UART_SendData(uint8_t *Data,UART_HandleTypeDef huart)
{
	HAL_UART_Transmit(&huart,Data,sizeof(Data),5);
}

/**
 *	@brief	USART1 Initialization
 */
void USART1_Init(void)
{
	__HAL_UART_CLEAR_IDLEFLAG(&huart1);
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
	
	// Enable the DMA transfer for the receiver request
	SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);	
	
	HAL_DMA_Start(huart1.hdmarx, \
			  (uint32_t)&huart1.Instance->DR, \
			  (uint32_t)usart1_dma_rxbuf, \
			  USART1_RX_BUF_LEN);
}


/*
 *	@brief	remote_control_init
 */
void RC_USART6_init(void)
{
	__HAL_UART_CLEAR_IDLEFLAG(&huart6);
	__HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
	
	// Enable the DMA transfer for the receiver request
	SET_BIT(huart6.Instance->CR3, USART_CR3_DMAR);	
	
	DMAEx_MultiBufferStart_NoIT(huart6.hdmarx, \
							    (uint32_t)&huart6.Instance->DR, \
							    (uint32_t)usart6_dma_rxbuf[0], \
							    (uint32_t)usart6_dma_rxbuf[1], \
							    USART6_RX_DATA_FRAME_LEN);
}

/* rxData Handler [Weak] functions -------------------------------------------*/
/**
 *	@brief	[__WEAK] 需要在Potocol Layer中实现具体的 USART6 处理协议
 */
__WEAK void USART6_rxDataHandler(uint8_t *rxBuf)
{	
}
/**
 *	@brief	[__WEAK] 需要在Potocol Layer中实现具体的 USART1 处理协议
 */
__WEAK void USART1_rxDataHandler(uint8_t *rxBuf)
{	
}
