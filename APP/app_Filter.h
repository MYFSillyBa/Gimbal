#ifndef _APP_FILTER_H_
#define _APP_FILTER_H_
#include "struct_typedef.h"

typedef struct
{
    fp32 input;        //输入数据
    fp32 out;          //滤波输出的数据
    fp32 num[1];       //滤波参数
    fp32 frame_period; //滤波的时间间隔 单位 s
} __attribute__((packed)) first_order_filter_type_t;

//一阶滤波初始化
extern void first_order_filter_init(first_order_filter_type_t *first_order_filter_type, fp32 frame_period, const fp32 num);
//一阶滤波计算
extern fp32 first_order_filter_cali(first_order_filter_type_t *first_order_filter_type, fp32 input);

#endif
