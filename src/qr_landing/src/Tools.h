#ifndef TOOLS_H
#define TOOLS_H

#include <Eigen/Dense>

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

/**
 * @brief Kalman滤波类
 */
class KalmanFilter {
    public:
    KalmanFilter(
        const Eigen::MatrixXd& A, // System dynamics.状态转移矩阵
        const Eigen::MatrixXd& B, // Control.控制输入矩阵
        const Eigen::MatrixXd& C, // Output.观测矩阵
        const Eigen::MatrixXd& P, // Estimate error covariance.估计误差协方差初始值
        const Eigen::MatrixXd& R, // Measurement noise covariance.测量噪声协方差
        const Eigen::MatrixXd& Q  // Process noise covariance.过程噪声协方差
        );
    ~KalmanFilter();//析构函数

    void init();//重置滤波器
    void init(const Eigen::VectorXd& x);//以指定状态重置滤波器
    void predict(const Eigen::VectorXd& u);//预测步
    void update(const Eigen::VectorXd& y);//更新步
    Eigen::VectorXd get_state();//获取当前状态

    private:
    Eigen::MatrixXd A, B, C, P, R, Q;
    Eigen::MatrixXd P0;   // initial P.初始协方差备份
    Eigen::MatrixXd K;    // kalman gain.卡尔曼增益
    Eigen::MatrixXd I;    // unit matrix.单位矩阵

    Eigen::VectorXd x_hat; // estimated state.估计的状态量
};

#endif