#include <rclcpp/rclcpp.hpp>
#include "PinholeGeometry.hpp"
#include <std_msgs/msg/int32_multi_array.hpp>
#include <visualization_msgs/msg/marker.hpp>


namespace igvc_bag_processing {

  class PinholeGeometryExample : public rclcpp::Node {
    public:
      PinholeGeometryExample()
      : rclcpp::Node("pinhole_geometry_example")
      {
        vehicle_frame_ = this->declare_parameter<std::string>("vehicle_frame", "base_footprint");
        camera_frame_ = this->declare_parameter<std::string>("camera_frame_", "stereo_left");
        lidar_frame_ = this->declare_parameter<std::string>("lidar_frame_", "laser");
        pinhole_geometry_ = std::make_shared<igvc_bag_processing::PinholeGeometry>((rclcpp::Node*)this, vehicle_frame_, camera_frame_, lidar_frame_);
        sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
          "camera_info",
          10,
          std::bind(&PinholeGeometryExample::recv_camera_info, this, std::placeholders::_1)
        );

        //Subscribe to hough_transform_node
        sub_hough_lines_ = this->create_subscription<std_msgs::msg::Int32MultiArray>(
          "hough_lines",
          10,
          std::bind(&PinholeGeometryExample::recv_hough_lines, this, std::placeholders::_1)
        );

        pub_markers_ = create_publisher<visualization_msgs::msg::Marker>("/projected_lines", 1);



        timer_ = rclcpp::create_timer(
          this,
          this->get_clock(),
          std::chrono::milliseconds(500),
          std::bind(&PinholeGeometryExample::timerCallback, this)
        );
      }

    private:

      rclcpp::TimerBase::SharedPtr timer_;

      void timerCallback() {

        //maybe delete this entire callback? this has more or less moved to the recieve hough lines function callback, we don't need the example points anymore
        if (!pinhole_geometry_->lookup_static_transforms()) {
          RCLCPP_ERROR(this->get_logger(), "Failed to lookup static transforms");
          return;
        }

        // Projecting a point that could come from a LaserScan into the image and finding the pixel it hits
        tf2::Vector3 example_lidar_point(1.5, 0.0, 0.0);
        cv::Point output_pixel = pinhole_geometry_->lidar_to_pixel(example_lidar_point);
        RCLCPP_INFO_STREAM(get_logger(), "Lidar point: " << example_lidar_point.x() << ", " << example_lidar_point.y() << ", " << example_lidar_point.z());
        RCLCPP_INFO_STREAM(get_logger(), "Corresponding pixel: " << output_pixel.x << ", " << output_pixel.y);

        // Projecting a pixel of interest into the vehicle frame, assuming the detected pixel represents a point on the ground.
        cv::Point example_pixel_point(400, 300);
        geometry_msgs::msg::Point32 output_footprint_point = pinhole_geometry_->pixel_to_footprint(example_pixel_point);
        RCLCPP_INFO_STREAM(get_logger(), "Image pixel: " << example_pixel_point.x << ", " << example_pixel_point.y);
        RCLCPP_INFO_STREAM(get_logger(), "Corresponding point in footprint frame: " << output_footprint_point.x << ", " << output_footprint_point.y << ", " << output_footprint_point.z << "\n\n\n");
      }
      
      rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_hough_lines_;
      rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_markers_;

      bool camera_info_received_ = false;


    
      void recv_hough_lines(const std_msgs::msg::Int32MultiArray::ConstSharedPtr msg){
        //first make sure our static transform lookups work and camera info is recieved 
        if (!pinhole_geometry_->lookup_static_transforms()) {
          RCLCPP_ERROR(this->get_logger(), "Failed to lookup static transforms");
          return;
        }
        if (!camera_info_received_) {
          return;
        }
        RCLCPP_INFO_STREAM(
          this->get_logger(),
          "Number of detected lines: " << msg->data.size() / 4
        );
            //Publish line list markers, each new set of hough lines received (not individual) will replace the old one's id
        visualization_msgs::msg::Marker marker_;

        marker_.header.frame_id = "base_footprint";
        marker_.id=0;
        marker_.header.stamp = this->now();
        marker_.type = visualization_msgs::msg::Marker::LINE_LIST;
        marker_.action = visualization_msgs::msg::Marker::ADD;
        marker_.pose.orientation.w = 1.0;
        marker_.scale.x = 0.05; //I think this means 5 cm thickness for line; may have to adjust
        marker_.color.r = 1.0;
        marker_.color.g = 0.0;
        marker_.color.b = 0.0;
        marker_.color.a = 1.0;

        for (int i = 0; i + 3 < msg->data.size(); i += 4) {

          // Extract pixel coordinates
          int x1 = msg->data[i];
          int y1 = msg->data[i + 1];
          int x2 = msg->data[i + 2];
          int y2 = msg->data[i + 3];

          // Construct OpenCV points
          cv::Point endpoint1(x1, y1);
          cv::Point endpoint2(x2, y2);

          // Project points into base_footprint
          geometry_msgs::msg::Point32 projected_endpoint1 =
              pinhole_geometry_->pixel_to_footprint(endpoint1);

          geometry_msgs::msg::Point32 projected_endpoint2 =
              pinhole_geometry_->pixel_to_footprint(endpoint2);

          // Convert Point32 into Point
          geometry_msgs::msg::Point p1;
          geometry_msgs::msg::Point p2;

          p1.x = projected_endpoint1.x;
          p1.y = projected_endpoint1.y;
          p1.z = projected_endpoint1.z;

          p2.x = projected_endpoint2.x;
          p2.y = projected_endpoint2.y;
          p2.z = projected_endpoint2.z;

          // Add both endpoints to the marker
          marker_.points.push_back(p1);
          marker_.points.push_back(p2);
      }

        pub_markers_->publish(marker_);

      }

      rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
      void recv_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        // The CameraInfo message from the bag must be sent to the PinholeGeometry class for it to work
        pinhole_geometry_->set_camera_info(*msg);
        camera_info_received_ = true;
      }


      // Test instance of PinholeGeometry class
      std::shared_ptr<igvc_bag_processing::PinholeGeometry> pinhole_geometry_;

      // ROS Parameters
      std::string vehicle_frame_;
      std::string camera_frame_;
      std::string lidar_frame_;
  };
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<igvc_bag_processing::PinholeGeometryExample>());
  rclcpp::shutdown();
  return 0;
}