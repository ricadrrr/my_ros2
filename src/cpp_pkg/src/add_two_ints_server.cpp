#include "rclcpp/rclcpp.hpp"
#include "example_interfaces/srv/add_two_ints.hpp"


class MyNode:public rclcpp::Node
{
public:
    MyNode(const std::string &node_name):Node(node_name)
    {
        server=this->create_service<example_interfaces::srv::AddTwoInts>(
            "service_name",std::bind(&MyNode::CallbackAddTwoInts,this,std::placeholders::_1,std::placeholders::_2));
    }
private:
    void CallbackAddTwoInts(const example_interfaces::srv::AddTwoInts::Request::SharedPtr request,
        const example_interfaces::srv::AddTwoInts::Response::SharedPtr response)
    {
        response->sum=request->a+request->b;
        RCLCPP_INFO(this->get_logger(),"%d+%d=%d",(int)request->a,(int)request->b,(int) response->sum);
    }
    rclcpp::Service<example_interfaces::srv::AddTwoInts>::SharedPtr server;
};

int main (int argc,char **argv)
{
    rclcpp::init(argc,argv);
    auto node=std::make_shared<MyNode>("add_two_ints_server");
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}