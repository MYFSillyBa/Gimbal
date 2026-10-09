#ifndef _APP_KALMAN_H_
#define _APP_KALMAN_H_

#include "struct_typedef.h"

typedef struct {
    fp32 X_last; //上一次的最优结果
    fp32 X_mid;  //当前时刻的预测值
    fp32 X_now;  //当前时刻的最优结果
    fp32 P_mid;  //当前时刻预测误差协方差
    fp32 P_now;  //当前时刻最优值误差协方差
    fp32 P_last; //上一次最优值误差协方差
    fp32 kg;     //kalman增益
    fp32 A;      //系统参数
    fp32 Q;
    fp32 R;
    fp32 H;
} kalman;

void kalmanCreate(kalman *p, fp32 T_Q, fp32 T_R);
fp32 KalmanFilter(kalman *p, fp32 dat);

#endif
