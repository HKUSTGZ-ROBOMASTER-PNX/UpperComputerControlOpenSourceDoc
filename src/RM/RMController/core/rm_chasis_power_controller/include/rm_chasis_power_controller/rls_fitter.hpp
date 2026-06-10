#pragma once

#include <Eigen/Dense>
#include <cmath>

namespace RM_hardware_interface {

/**
 * @brief RLS (Recursive Least Squares) 拟合器
 * 
 * 用于在线拟合电机功率模型: P = k1*ω² + k2*τ_state² + α
 */
class RLSFitter {
public:
    /**
     * @brief 构造函数
     * @param lambda 遗忘因子 (通常 0.99)
     * @param initial_p 初始协方差矩阵值
     */
    RLSFitter(double lambda = 0.99, double initial_p = 100.0)
        : lambda_(lambda), initial_p_(initial_p) {
        reset();
    }

    /**
     * @brief 重置拟合器到初始状态
     * @param params 初始参数向量 [k1, k2, alpha]，默认为零向量
     */
    void reset(const Eigen::Vector3d& params = Eigen::Vector3d::Zero()) {
        theta_ = params;
        P_ = Eigen::Matrix3d::Identity() * initial_p_;
    }

    /**
     * @brief RLS更新（使用特征向量和测量值）
     * @param phi 特征向量 [ω², τ_state², 1.0]
     * @param y 测量的功率值
     * @return 估计误差
     */
    double update(const Eigen::Vector3d& phi, double y) {
        // 计算预测值
        double prediction = phi.dot(theta_);
        
        // 计算误差
        double error = y - prediction;

        // RLS更新规则
        // 1. 计算增益 K = P*φ / (λ + φ'Pφ)
        double denominator = lambda_ + phi.dot(P_ * phi);
        if (std::abs(denominator) > 1e-10) {
            Eigen::Vector3d K = P_ * phi / denominator;
            
            // 2. 更新参数: θ = θ + K*error
            theta_ += K * error;
            
            // 3. 更新协方差矩阵: P = (1/λ)(P - K*φ'*P)
            P_ = (1.0 / lambda_) * (P_ - K * phi.transpose() * P_);
        }

        last_error_ = error;
        return error;
    }

    /**
     * @brief RLS更新（使用原始输入）
     * @param measurement 测量的功率值
     * @param omega 电机角速度
     * @param tau_state 电机状态力矩
     * @return 估计误差
     */
    double update(double measurement, double omega, double tau_state) {
        // 构造特征向量: φ = [ω², τ_state², 1]
        Eigen::Vector3d phi;
        phi(0) = omega * omega;
        phi(1) = tau_state * tau_state;
        phi(2) = 1.0;

        return update(phi, measurement);
    }

    // Getters
    double get_k1() const { return theta_(0); }
    double get_k2() const { return theta_(1); }
    double get_alpha() const { return theta_(2); }
    double get_last_error() const { return last_error_; }
    
    const Eigen::Vector3d& get_theta() const { return theta_; }
    const Eigen::Matrix3d& get_P() const { return P_; }

    // Setters
    void set_k1(double k1) { theta_(0) = k1; }
    void set_k2(double k2) { theta_(1) = k2; }
    void set_alpha(double alpha) { theta_(2) = alpha; }

private:
    double lambda_;        // 遗忘因子
    double initial_p_;     // 初始P矩阵对角线值
    
    Eigen::Vector3d theta_;  // 参数向量 [k1, k2, alpha]
    Eigen::Matrix3d P_;      // 协方差矩阵
    double last_error_{0.0}; // 最近的误差值
};

}  // namespace RM_hardware_interface
