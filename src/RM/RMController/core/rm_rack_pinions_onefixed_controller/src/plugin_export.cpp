#include "rm_rack_pinions_onefixed_controller/rm_rack_pinions_onefixed_controller.hpp"

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    RM_hardware_interface::RMRackPinionsOnefixedController,
    controller_interface::ChainableControllerInterface)
