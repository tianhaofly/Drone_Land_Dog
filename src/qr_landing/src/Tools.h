#ifndef __TOOLS_H
#define __TOOLS_H

/**
 * @brief 低通滤波器类
 */
class LowPassFilter{
    public:
        LowPassFilter(double alpha = 0.2);//构造函数
        double apply(double input);//处理函数
        void reset();//重置状态
        void setAlpha(double new_alpha);//动态修改滤波参数

    private:
        double alpha_;//滤波系数
        double prev_output_;//上一次的输出值
        bool initialized_;//是否已接受第一帧数据的标志
};

#endif