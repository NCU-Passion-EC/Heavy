/* 包含头文件 ----------------------------------------------------------------*/
#include "bsp_usart.h"
#include "usart.h"
#include "referee.h"

/* 内部宏定义 ----------------------------------------------------------------*/

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/
/* 装配层实例：遥控器解码输出、串口接收缓冲区与图传工作区 */
Remote_Pack_t  Remote_Pack;
uint8_t        DR16_Buffer[DR16_RX_LEN];
VT13_Rx_Struct VT13_rxdata;
uint8_t        VT13_Buffer[VT13_RX_LEN];

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
 * @brief		串口初始化, 开启串口接收
 * @param[out]	none
 * @param[in]	none
 * @retval		none
 * @attention  直接用HAL库函数，旧代码是自己写了一个开启中断
 */
void BSP_USART_Init(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART, DR16_Buffer, DR16_RX_LEN);
//    HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART, VT13_Buffer, VT13_RX_LEN);
//    HAL_UARTEx_ReceiveToIdle_DMA(&RD_huart, Referee_Rx_Buf1, REFEREE_RX_BUFFER_SIZE);
}

/**
 * @brief		串口接收事件回调函数
 * @param[out]	串口句柄：        huart
 * @param[in]	接收到的字节数：  Size
 * @retval		none
 * @attention  所有的串口接收空闲中断，都在这里集中处理
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->RxEventType == HAL_UART_RXEVENT_IDLE || huart->RxEventType == HAL_UART_RXEVENT_TC) // 防止DMA接收过半事件的干扰
    {
        if (huart == &DR16_HUART)
        {
            DR16_Conversion(DR16_Buffer, &Remote_Pack);
            HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART, DR16_Buffer, DR16_RX_LEN);
        }
//        else if (huart == &VT13_HUART)
//        {
//            VT13_Conversion(VT13_Buffer, &VT13_rxdata, VT13_RX_LEN, &Remote_Pack);
//            HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART, VT13_Buffer, VT13_RX_LEN);
//        }
//        else if (huart == &RD_huart)
//        {
//            SBUS_To_Referee(Referee_Rx_Buf1, &referee, REFEREE_RX_BUFFER_SIZE);
//            HAL_UARTEx_ReceiveToIdle_DMA(&RD_huart, Referee_Rx_Buf1, REFEREE_RX_BUFFER_SIZE);
//        }
//        else if(huart == &CUSTOM_HUART){
//            SBUS_TO_CUSTOM(Customization_rx_buf1,&Customization_rx,CUSTOM_RX_BUFFER_SIZE);
//            HAL_UARTEx_ReceiveToIdle_DMA(&CUSTOM_HUART, Customization_rx_buf1, CUSTOM_RX_BUFFER_SIZE);
//        }
    }
}

/**
  * @brief		串口错误中断回调函数
  * @param[out]	串口句柄  huart
  * @param[in]	none
  * @retval		none
  * @attention  这里的串口错误中断回调函数是为了应对：串口接收数据过程中出现错误（比如接口接触不良，波特率异常，有设备
  在传输数据中突然掉线等）时，防止串口在一轮接收结束后，串口空闲中断与DMA均被关闭，而使得两者无法通过在回调函数中的
  HAL_UARTEx_ReceiveToIdle_DMA()来重启（这就导致发生错误时，就无法无法接收后续的新数据）所以若发生了错误我们需要在
  HAL_UART_ErrorCallback()中再重新开启接收，不然错误一旦发生，串口就再也不会继续接收数据了。
*/
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    // 再次开启对应串口接收数据
    if (huart == &DR16_HUART)
    {
        HAL_UARTEx_ReceiveToIdle_DMA(&DR16_HUART, DR16_Buffer, DR16_RX_LEN);
    }
//    else if (huart == &VT13_HUART)
//    {
//        HAL_UARTEx_ReceiveToIdle_DMA(&VT13_HUART, VT13_Buffer, VT13_RX_LEN);
//    }
//    else if (huart == &RD_huart)
//    {
//        HAL_UARTEx_ReceiveToIdle_DMA(&RD_huart, Referee_Rx_Buf1, REFEREE_RX_BUFFER_SIZE);
//    }
    //	else if(huart==&huart)
    //  …………
}

/**
* @brief					串口通信接收数据初始化(串口空闲接收不定长连续数据)
  * @param[out]		none
  * @param[in]		uint8_t *rx_buf
                                    uint8_t  rx_buf_size
                                    uint8_t *tx1_buf
                                    uint16_t dma_buf_num_rx
                                    uint16_t dma_buf_num_tx

  * @retval				串口通用初始化
                                    启用双DMA接收缓冲
                                    DMA传输中断
*/
void USART_Init_DMA_rx(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_rx, uint8_t *rx_buf, uint8_t rx_buf_size)
{
    /* STM32H7: DMA_HandleTypeDef.Instance 是 void*，需强制转为 DMA_Stream_TypeDef* */
    DMA_Stream_TypeDef *dma = (DMA_Stream_TypeDef *)hdma_usart_rx->Instance;

    __HAL_UART_ENABLE(huart);
    // enable the DMA transfer for the receiver request
    // 使能DMA串口接收
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);

    // enalbe idle interrupt
    // 使能空闲中断
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);

    // disable DMA
    // 失效DMA
    __HAL_DMA_DISABLE(hdma_usart_rx);
    // 等待失效完成
    while (dma->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(hdma_usart_rx);
    }
    // STM32H7 接收数据寄存器为 RDR（F1/F4 是 DR），需取地址赋给 PAR
    dma->PAR = (uint32_t)&(huart->Instance->RDR);
    // memory buffer 1
    // 内存缓冲区1
    dma->M0AR = (uint32_t)(rx_buf + 0);
    // memory buffer 2
    // 内存缓冲区2
    dma->M1AR = (uint32_t)(rx_buf + rx_buf_size);
    // data length
    // 设置通道长度
    dma->NDTR = rx_buf_size;
    // enable double memory buffer
    // 使能双缓冲区
    SET_BIT(dma->CR, DMA_SxCR_DBM);

    // enable DMA
    // 使能DMA
    __HAL_DMA_ENABLE(hdma_usart_rx);
}

/**
 * @brief			串口通信发送数据初始化
 * @param[out]		none
 * @param[in]
 * @retval
 */
void USART_Init_DMA_tx(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_tx)
{
    /* STM32H7: DMA_HandleTypeDef.Instance 是 void*，需强制转为 DMA_Stream_TypeDef* */
    DMA_Stream_TypeDef *dma = (DMA_Stream_TypeDef *)hdma_usart_tx->Instance;

    __HAL_UART_ENABLE(huart);

    // 使能DMA串口发送
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAT);

    // 失效DMA
    __HAL_DMA_DISABLE(hdma_usart_tx);

    // 等待失效完成
    while (dma->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(hdma_usart_tx);
    }

    // STM32H7 发送数据寄存器为 TDR（F1/F4 是 DR），需取地址赋给 PAR
    dma->PAR = (uint32_t)&(huart->Instance->TDR);

    // 使能DMA传输完成中断
    __HAL_DMA_ENABLE_IT(hdma_usart_tx, DMA_IT_TC);
}

/**
 * @brief		串口发送
 * @param[out]
 * @param[in]
 * @retval
 * @attention  相应的串口dma要去usart.h中手动声明
 */
void DMA_USART_Tx_Data(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_tx, uint8_t *buffer, uint32_t size)
{
    if (huart->Instance == USART6)
        HAL_DMA_Start_IT(hdma_usart_tx, (uint32_t)buffer, (uint32_t)&(USART6->TDR), size);
}
