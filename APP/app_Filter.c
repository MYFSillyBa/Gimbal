#include "app_Filter.h"
//首先初始化两个参数：控制周期，加权系数
//  first_order_filter_init(结构体指针, 控制周期（咱们就填0.002）, 加权系数数组首地址（名称）);
//  first_order_filter_cali(结构体指针, 需要滤波的数据);
//*滤波效果取决于那个加权系数 ， 因此在引用是建议加入串口上位机观察滤波效果，自行调试出合适的系数，然后删掉就行了！*//
//		HAL_UART_Transmit(&huart5,(uint8_t *)fdb_msg,sizeof(fdb_msg),0x02);
//  	HAL_UART_Transmit(&huart5,fdb_tail,sizeof(fdb_tail),0x02);
//  完成使用！
/**
  * @brief          一阶低通滤波初始化
  * @author         RM
  * @param[in]      一阶低通滤波结构体
  * @param[in]      间隔的时间，单位 s
  * @param[in]      滤波参数
  * @retval         返回空
  */
void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, fp32 frame_period, const fp32 num)
{
    first_order_filter_type->frame_period = frame_period;
    first_order_filter_type->num[0] = num;
    first_order_filter_type->input = 0.0f;
    first_order_filter_type->out = 0.0f;
}

/**
  * @brief          一阶低通滤波计算
  * @author         RM
  * @param[in]      一阶低通滤波结构体
  * @param[in]      间隔的时间，单位 s
  * @retval         返回空
  */
fp32 first_order_filter_cali(first_order_filter_type_t *first_order_filter_type, fp32 input)
{
    first_order_filter_type->input = input;
    first_order_filter_type->out =
    first_order_filter_type->num[0] / (first_order_filter_type->num[0] + first_order_filter_type->frame_period) * first_order_filter_type->out + first_order_filter_type->frame_period / (first_order_filter_type->num[0] + first_order_filter_type->frame_period) * first_order_filter_type->input;
    return first_order_filter_type->out;
}
