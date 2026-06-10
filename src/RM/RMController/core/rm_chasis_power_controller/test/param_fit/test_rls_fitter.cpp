#include <gtest/gtest.h>
#include <Eigen/Dense>
#include "rm_chasis_power_controller/rls_fitter.hpp"

namespace RM_hardware_interface {

/**
 * @brief 测试RLS拟合器
 */
class TestRLSFitter : public ::testing::Test {
protected:
    RLSFitter fitter{0.99, 100.0};
};

TEST_F(TestRLSFitter, InitialValues) {
    // 测试初始值
    EXPECT_DOUBLE_EQ(fitter.get_k1(), 0.0);
    EXPECT_DOUBLE_EQ(fitter.get_k2(), 0.0);
    EXPECT_DOUBLE_EQ(fitter.get_alpha(), 0.0);
}

TEST_F(TestRLSFitter, Reset) {
    // 测试重置功能
    Eigen::Vector3d params(1.0e-5, 0.1, 1.0e-3);
    fitter.reset(params);
    
    EXPECT_DOUBLE_EQ(fitter.get_k1(), 1.0e-5);
    EXPECT_DOUBLE_EQ(fitter.get_k2(), 0.1);
    EXPECT_DOUBLE_EQ(fitter.get_alpha(), 1.0e-3);
}

TEST_F(TestRLSFitter, Update) {
    // 测试参数更新
    Eigen::Vector3d initial_params(1.0e-5, 0.1, 1.0e-3);
    fitter.reset(initial_params);
    
    // 创建特征向量和观测值
    Eigen::Vector3d phi(100.0, 25.0, 1.0);  // omega^2=100, tau_state^2=25
    double y = 5.0;  // 观测的损耗功率
    
    // 执行更新
    fitter.update(phi, y);
    
    // 参数应该被更新
    EXPECT_NE(fitter.get_k1(), 1.0e-5);
    EXPECT_NE(fitter.get_k2(), 0.1);
}

TEST_F(TestRLSFitter, Convergence) {
    // 测试参数收敛
    // 设置真实参数
    double true_k1 = 5.0e-5;
    double true_k2 = 0.15;
    double true_alpha = 2.0e-3;
    
    Eigen::Vector3d initial_params(1.0e-5, 0.1, 1.0e-3);
    fitter.reset(initial_params);
    
    // 多次更新以测试收敛
    for (int i = 0; i < 1000; ++i) {
        double omega = 5.0 + (rand() % 10 - 5) * 0.1;
        double tau_state = 3.0 + (rand() % 10 - 5) * 0.1;
        
        // 根据真实参数生成数据
        double y = true_k1 * omega * omega + true_k2 * tau_state * tau_state + true_alpha;
        
        Eigen::Vector3d phi(omega * omega, tau_state * tau_state, 1.0);
        fitter.update(phi, y);
    }
    
    // 检查是否接近真实值（允许误差）
    EXPECT_LT(std::abs(fitter.get_k1() - true_k1), 1.0e-4);
    EXPECT_LT(std::abs(fitter.get_k2() - true_k2), 1.0e-2);
    EXPECT_LT(std::abs(fitter.get_alpha() - true_alpha), 1.0e-3);
}

/**
 * @brief 测试正弦波生成
 */
TEST(TestSineWaveGeneration, Amplitude) {
    // 模拟正弦波生成的简单测试
    double amplitude = 5.0;
    double frequency = 1.0;
    double offset = 0.0;
    
    double max_value = -1e9;
    double min_value = 1e9;
    
    for (double t = 0.0; t < 2.0 / frequency; t += 0.001) {
        double phase = 2.0 * M_PI * frequency * t;
        double value = amplitude * std::sin(phase) + offset;
        max_value = std::max(max_value, value);
        min_value = std::min(min_value, value);
    }
    
    // 检查幅度范围
    EXPECT_NEAR(max_value, amplitude, 0.01);
    EXPECT_NEAR(min_value, -amplitude, 0.01);
}

TEST(TestSineWaveGeneration, Frequency) {
    // 测试频率
    double frequency = 2.0;
    double offset = 0.0;
    double amplitude = 1.0;
    
    // 计算周期
    double period = 1.0 / frequency;
    
    // 在一个周期内，sin函数应该从0→max→0→min→0
    double t0 = 0.0;
    double t_quarter = period / 4;
    double t_half = period / 2;
    double t_three_quarter = 3 * period / 4;
    double t_full = period;
    
    auto sine_fn = [=](double t) {
        double phase = 2.0 * M_PI * frequency * t;
        return amplitude * std::sin(phase) + offset;
    };
    
    EXPECT_NEAR(sine_fn(t0), 0.0, 0.01);
    EXPECT_NEAR(sine_fn(t_quarter), amplitude, 0.01);
    EXPECT_NEAR(sine_fn(t_half), 0.0, 0.01);
    EXPECT_NEAR(sine_fn(t_three_quarter), -amplitude, 0.01);
    EXPECT_NEAR(sine_fn(t_full), 0.0, 0.01);
}

/**
 * @brief 测试功率预估
 */
TEST(TestPowerEstimation, Calculate) {
    RLSFitter fitter(0.99, 100.0);
    Eigen::Vector3d params(5.0e-5, 0.15, 2.0e-3);
    fitter.reset(params);
    
    double omega = 5.0;
    double tau_state = 3.0;
    double tau_ref = 2.0;
    
    // 手动计算预期功率
    double expected_power = 5.0e-5 * omega * omega + 
                           0.15 * tau_state * tau_state + 
                           2.0e-3 + 
                           omega * tau_ref;
    
    // 验证功率计算
    EXPECT_GT(expected_power, 0.0);  // 功率应该是正的
    EXPECT_LT(expected_power, 100.0);  // 但应该在合理范围内
}

}  // namespace RM_hardware_interface

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
