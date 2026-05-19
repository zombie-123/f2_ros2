#include <rclcpp/rclcpp.hpp>

#include "waist_interface/node_drv_waist.hpp"

int main(int argc, char * argv[]){
    rclcpp::init(argc,argv);
    rclcpp::executors::MultiThreadedExecutor exec;

    rclcpp::NodeOptions nodes_option;
    nodes_option.allow_undeclared_parameters(true);
    nodes_option.automatically_declare_parameters_from_overrides(false);

    //参数eyou为namespace
    auto node_drv_eyou = std::make_shared<flexion_interface::NodeDriverWaist>("f2/body", nodes_option);
    node_drv_eyou->get_logger().set_level(rclcpp::Logger::Level::Debug);
    exec.add_node(node_drv_eyou);

    exec.spin();
    rclcpp::shutdown();
    return 0;
}
