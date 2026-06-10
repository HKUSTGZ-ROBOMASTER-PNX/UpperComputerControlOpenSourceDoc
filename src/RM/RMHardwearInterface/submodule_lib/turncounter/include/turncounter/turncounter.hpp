#ifndef RM_COMPONENT_TURNCOUNTER_HPP
#define RM_COMPONENT_TURNCOUNTER_HPP

namespace RM_TurnCounter {

class TurnCounter{

public:

    /**
     * @brief Construct a new Turn Counter object
     * 
     * @param maxposition 目标位置的最大位置
     * @param minposition 目标位置的最小位置
     * @param reduction_ratio 减速比
     * @param use_initial_pos 是否使用将初始位置计入累计位置，默认为false
     * @param initial_position 初始位置，默认为0.0
     * @param no_skip 是否允许位置反馈值跳变，如果为false，则允许跳变，默认为false，如果为ture，则会允许在跳变的时候临时超出最大最小位置范围
     */
    TurnCounter(double maxposition, double minposition, double reduction_ratio, bool use_initial_pos = false, double initial_position = 0.0, bool no_skip = false);

    /**
     * @brief 更新结果位置
     * 
     * @param position 内部电机读到的位置
     * @return double 外部达到的位置
     */
    double update(double position);

    /**
     * @brief Get the Result Position object
     * 
     * @return double 外部达到的位置
     */
    double getResultPosition() const;

    void reset();

private:

    double maxposition_;
    double minposition_;
    double position_range_ = 0.0;
    double reduction_ratio_;

    // 当前累计的电机的位置
    double accluminate_ = 0.0;
    // 上一次电机反馈的位置
    double last_position_ = 0.0;

    bool first_flag_ = true;
    bool use_initial_pos_ = false;
    bool no_skip_ = false;

    double _keep_position_in_range(double position);


};// class TurnCounter



}// namespace RM_TurnCounter

#endif // RM_COMPONENT_TURNCOUNTER_HPP