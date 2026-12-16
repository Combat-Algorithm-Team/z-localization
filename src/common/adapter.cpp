#include <rclcpp/rclcpp.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <array>
#include <cstring>
#include <stdexcept>

class Adapter final : public rclcpp::Node {
 public:
  Adapter() : Node("livox_dual_adapter") {
    time_offset_ns_=declare_parameter<int64_t>("sensor_time_offset_ns",0);
    imu_pub_=create_publisher<sensor_msgs::msg::Imu>("/livox/imu",rclcpp::SensorDataQoS().keep_last(200));
    imu_sub_=create_subscription<sensor_msgs::msg::Imu>("/sensors/primary/imu",rclcpp::SensorDataQoS().keep_last(200),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr input){ auto out=*input;out.header.frame_id="imu";out.header.stamp=rclcpp::Time(rclcpp::Time(input->header.stamp).nanoseconds()+time_offset_ns_);imu_pub_->publish(out); });
    secondary_imu_pub_=create_publisher<sensor_msgs::msg::Imu>("/sensors/secondary/imu_utc",rclcpp::SensorDataQoS().keep_last(200));
    secondary_imu_sub_=create_subscription<sensor_msgs::msg::Imu>("/sensors/secondary/imu",rclcpp::SensorDataQoS().keep_last(200),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr input){auto out=*input;out.header.frame_id="secondary_imu";out.header.stamp=rclcpp::Time(rclcpp::Time(input->header.stamp).nanoseconds()+time_offset_ns_);secondary_imu_pub_->publish(out);});
    const std::array<std::string,2> sides{"primary","secondary"};
    for (std::size_t i=0;i<2;++i) {
      frames_[i]=declare_parameter<std::string>(sides[i]+"_frame",sides[i]+"_lidar");
      pub_[i]=create_publisher<sensor_msgs::msg::PointCloud2>("/sensors/"+sides[i]+"/points",rclcpp::SensorDataQoS().keep_last(10));
      sub_[i]=create_subscription<livox_ros_driver2::msg::CustomMsg>("/sensors/"+sides[i]+"/custom",rclcpp::SensorDataQoS().keep_last(20),
        [this,i](livox_ros_driver2::msg::CustomMsg::ConstSharedPtr input){ convert(*input,i); });
    }
  }
 private:
  void convert(const livox_ros_driver2::msg::CustomMsg &in,std::size_t sensor) {
    if (in.point_num!=in.points.size()) { RCLCPP_ERROR(get_logger(),"Invalid Livox point count"); return; }
    sensor_msgs::msg::PointCloud2 out;
    out.header=in.header;
    out.header.stamp=rclcpp::Time(static_cast<int64_t>(in.timebase)+time_offset_ns_);
    out.header.frame_id=frames_[sensor];out.height=1;out.width=in.points.size();
    using F=sensor_msgs::msg::PointField;
    const auto field=[](const char *name,uint32_t offset,uint8_t type){ F f;f.name=name;f.offset=offset;f.datatype=type;f.count=1;return f; };
    out.fields={field("x",0,F::FLOAT32),field("y",4,F::FLOAT32),field("z",8,F::FLOAT32),field("intensity",12,F::FLOAT32),field("offset_time",16,F::UINT32)};
    out.is_bigendian=false;out.is_dense=false;out.point_step=20;out.row_step=20*out.width;out.data.resize(out.row_step);
    for (std::size_t i=0;i<in.points.size();++i) {
      const auto &p=in.points[i];auto *dst=out.data.data()+20*i;const float intensity=p.reflectivity;
      std::memcpy(dst,&p.x,4);std::memcpy(dst+4,&p.y,4);std::memcpy(dst+8,&p.z,4);
      std::memcpy(dst+12,&intensity,4);std::memcpy(dst+16,&p.offset_time,4);
    }
    pub_[sensor]->publish(std::move(out));
  }
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr secondary_imu_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr secondary_imu_sub_;
  int64_t time_offset_ns_{0};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::array<std::string,2> frames_;
  std::array<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr,2> pub_;
  std::array<rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr,2> sub_;
};
int main(int argc,char **argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<Adapter>());rclcpp::shutdown();}
