#include "rclcpp/rclcpp.hpp"
#include "example_interfaces/msg/string.hpp"

class MyNode:public rclcpp::Node
{
public:
    MyNode(const std::string &node_name):Node(node_name)
    {
    subscriber=this->create_subscription<example_interfaces::msg::String>("cpp_topic",10,std::bind(&MyNode::CallbackeNews,this,std::placeholders::_1));
    }
private:

    void CallbackeNews(const example_interfaces::msg::String::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(),"%s",msg->data.c_str());
    }

rclcpp::Subscription<example_interfaces::msg::String>::SharedPtr subscriber;

};

int main (int argc,char **argv)
{
    rclcpp::init(argc,argv);
    auto node=std::make_shared<MyNode>("sub_test");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}