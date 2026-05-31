#include "rclcpp/rclcpp.hpp"
#include "example_interfaces/msg/string.hpp"

class MyNode:public rclcpp::Node
{
public:
    MyNode(const std::string &node_name):Node(node_name)
    {
        publisher=this->create_publisher<example_interfaces::msg::String>("cpp_topic",10);
        timer=this->create_wall_timer(std::chrono::seconds(1),std::bind(&MyNode::PublisherNews,this));
        RCLCPP_INFO(this->get_logger(),"topic has been started");
    }
private:
    void PublisherNews()
    {
        auto msg=example_interfaces::msg::String();
        msg.data=std::string("hello");
        publisher->publish(msg);
    }
    rclcpp::Publisher<example_interfaces::msg::String>::SharedPtr publisher;
    rclcpp::TimerBase::SharedPtr timer;




};

int main (int argc,char **argv)
{
    rclcpp::init(argc,argv);
    auto node=std::make_shared<MyNode>("pub_test");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}