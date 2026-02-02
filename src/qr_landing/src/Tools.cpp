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

/**
 * @brief 卡尔曼滤波构造函数
 */
KalmanFilter::KalmanFilter(
    const Eigen::MatrixXd& _A, // System dynamics.状态转移矩阵
    const Eigen::MatrixXd& _B, // Control.控制输入矩阵
    const Eigen::MatrixXd& _C, // Output.观测矩阵
    const Eigen::MatrixXd& _P, // Estimate error covariance.估计误差协方差初始值
    const Eigen::MatrixXd& _R, // Measurement noise covariance.测量噪声协方差
    const Eigen::MatrixXd& _Q  // Process noise covariance.过程噪声协方差
):A(_A), B(_B), C(_C),P(_P),R(_R),Q(_Q),I(A.rows(), A.rows()), x_hat(A.rows()){
    I.setIdentity();
}

/**
 * @brief 卡尔曼滤波析构函数
 */
KalmanFilter::~KalmanFilter(){
    
}

/**
 * @brief 重置滤波器
 */
void KalmanFilter::init(){
    P = P0;
    x_hat.setZero();
}

/**
 * @brief 以指定状态重置滤波器
 */
void KalmanFilter::init(const Eigen::VectorXd& x){
    init();
    x_hat = x;
}

/**
 * @brief 预测步
 */
void KalmanFilter::predict(const Eigen::VectorXd& u){
    x_hat = A * x_hat + B * u;
    P = A * P * A.transpose() + Q;
}

/**
 * @brief 更新步
 */
void KalmanFilter::update(const Eigen::VectorXd& y){
    K = P * C.transpose() * (C * P * C.transpose() + R).inverse();
    x_hat += K * (y - C * x_hat);
    P = (I - K * C) * P;
} 

/**
 * @brief 获取当前状态
 */
Eigen::VectorXd KalmanFilter::get_state(){
    return x_hat;
}





