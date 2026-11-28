// Read-only TF observer. Records source GIDs unavailable in Jazzy Python metadata.
#include <iomanip>
#include <iostream>
#include <set>
#include <sstream>
#include <tuple>
#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "std_msgs/msg/string.hpp"

class TfOwnershipProbe : public rclcpp::Node
{
public:
  TfOwnershipProbe() : Node("tf_ownership_probe")
  {
    if (declare_parameter<bool>("publish_records", false)) {
      records_ = create_publisher<std_msgs::msg::String>(
        "mission/tf_ownership", rclcpp::QoS(100).transient_local());
    }
    auto callback = [this](tf2_msgs::msg::TFMessage::ConstSharedPtr message,
                          const rclcpp::MessageInfo & info) {
      std::ostringstream gid;
      for (const auto byte : info.get_rmw_message_info().publisher_gid.data) {
        gid << std::hex << std::setw(2) << std::setfill('0') << static_cast<unsigned>(byte);
      }
      for (const auto & transform : message->transforms) {
        const auto & parent = transform.header.frame_id;
        const auto & child = transform.child_frame_id;
        if (seen_.insert({parent, child, gid.str()}).second) {
          std::ostringstream record;
          record << "{\"parent\":" << std::quoted(parent)
                 << ",\"child\":" << std::quoted(child)
                 << ",\"gid\":" << std::quoted(gid.str()) << "}";
          std::cout << record.str() << std::endl;
          if (records_) {
            std_msgs::msg::String message;
            message.data = record.str();
            records_->publish(message);
          }
        }
      }
    };
    dynamic_ = create_subscription<tf2_msgs::msg::TFMessage>("/tf", 100, callback);
    static_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(1).transient_local(), callback);
  }
private:
  std::set<std::tuple<std::string, std::string, std::string>> seen_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr dynamic_, static_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr records_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfOwnershipProbe>());
  rclcpp::shutdown();
  return 0;
}
