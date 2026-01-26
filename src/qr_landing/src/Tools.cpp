#include "Tools.h"

/**
 * @brief 构造函数
 * @param alpha 滤波系数(0.0-1.0)
 * alpha越大，越信任当前值（灵敏）
 * alpha越小，越信任历史数据（平滑，但有延迟）
 */
LowPassFilter::LowPassFilter(double alpha)
    :alpha_{alpha}, prev_output_(0.0),initialized_(false){}

/**
 * @brief 输出原始数据，返回滤波后的平滑数据
 */
double LowPassFilter::apply(double input){
    if(!initialized_){
        prev_output_ = input;
        initialized_ = true;
        return input;
    }

    //低通滤波公式
    prev_output_ = alpha_ * input + (1 - alpha_) * prev_output_;
    return prev_output_;
}

/**
 * @brief 重置滤波器（再丢失目标或重新切入追踪状态时调用）
 */
void LowPassFilter::reset(){
    initialized_ = false;
    prev_output_ = 0.0;
}

/**
 * 重置滤波参数
 */
void LowPassFilter::setAlpha(double new_alpha){
    if(new_alpha >= 0.0 && new_alpha <= 1.0){
        alpha_ = new_alpha;
    }
}




