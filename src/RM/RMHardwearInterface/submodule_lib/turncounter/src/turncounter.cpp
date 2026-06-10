#include "turncounter/turncounter.hpp"
#include <stdexcept>

namespace RM_TurnCounter{

TurnCounter::TurnCounter(double maxposition, double minposition, double reduction_ratio, bool use_initial_pos, double initial_position, bool no_skip):
    maxposition_(maxposition), minposition_(minposition),position_range_(maxposition - minposition), reduction_ratio_(reduction_ratio), use_initial_pos_(use_initial_pos), no_skip_(no_skip){
        accluminate_ = initial_position;
        if(maxposition_ <= minposition_){
            throw std::invalid_argument("maxposition must be greater than minposition");
        }
        if(reduction_ratio_ <= 0){
            throw std::invalid_argument("reduction_ratio must be greater than 0");
        }
    }

void TurnCounter::reset(){
    last_position_ = 0.0;
    accluminate_ = 0.0;
    first_flag_ = true;
}

double TurnCounter::update(double position){
    if(first_flag_){
        last_position_ = position;
        accluminate_ += use_initial_pos_ ? position / reduction_ratio_ : 0.0;
        first_flag_ = false;
        return accluminate_;
    }

    double delta = position - last_position_;
    if(std::abs(delta) > position_range_ * 0.8){
        if(delta > 0){
            accluminate_ -= position_range_ / reduction_ratio_;
        }
        else{
            accluminate_ += position_range_ / reduction_ratio_;
        }
    }
    accluminate_ += delta / reduction_ratio_;

    last_position_ = position;
    if(!no_skip_) accluminate_ = _keep_position_in_range(accluminate_);

    return accluminate_;

}

double TurnCounter::getResultPosition() const{
    return accluminate_;
}

double TurnCounter::_keep_position_in_range(double position){
    if(position > maxposition_){
        position -= int((position - minposition_)/position_range_) * position_range_;
    }
    else if (position < minposition_){
        position += int((maxposition_ - position)/position_range_) * position_range_;
    }
    return position;

}

}// namespace RM_TurnCounter