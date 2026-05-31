#include "rclcpp/rclcpp.hpp"
#include "example_interfaces/srv/add_two_ints.hpp"

class MyNode:public rclcpp::Node
{
public:
    MyNode(const std::string &node_name):Node(node_name),counter(0)
    {
        RCLCPP_INFO(this->get_logger(),"hellorica");
        timer=this->create_wall_timer(std::chrono::seconds(1),std::bind(&MyNode::timerCallback,this));
    }
private:
    void timerCallback()
    {
        RCLCPP_INFO(this->get_logger(),"%d",counter);
        counter++;
    }
    rclcpp::TimerBase::SharedPtr timer;
    int counter;



};

int main (int argc,char **argv)
{
    rclcpp::init(argc,argv);
    auto node=std::make_shared<MyNode>("cpp_test");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}