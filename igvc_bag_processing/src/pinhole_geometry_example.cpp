#include <rclcpp/rclcpp.hpp>
#include "PinholeGeometry.hpp"
#include <std_msgs/msg/int32_multi_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud_conversion.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>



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

        //Subscribe to LIDAR data
        sub_lidar_data_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
          "/scan",
          10,
          std::bind(&PinholeGeometryExample::recv_lidar_data, this, std::placeholders::_1)
        );

        pub_markers_ = create_publisher<visualization_msgs::msg::Marker>("/projected_lines", 1);
        // pub_lane_points_ = create_publisher<sensor_msgs::msg::PointCloud>("/lane_points", 1);
        pub_lane_points2_ = create_publisher<sensor_msgs::msg::PointCloud2>("/lane_points2", 1);
        pub_lidar_pixels_ = create_publisher<std_msgs::msg::Int32MultiArray>("/lidar_pixels", 1);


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
      }
      
      rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_hough_lines_;
      rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_markers_;
      // rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pub_lane_points_;
      rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_lane_points2_;
      rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_lidar_data_;
      rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr pub_lidar_pixels_;



      bool camera_info_received_ = false;
      std_msgs::msg::Int32MultiArray lidar_pixels_;


      void recv_lidar_data(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg){
        if(!pinhole_geometry_->lookup_static_transforms())
        {
          return;
        }

        if(!camera_info_received_)
        {
          return;
        }
        double theta_min = msg->angle_min;// Should be around -2.356194496154785
        double theta_inc = msg->angle_increment;// Should be around 0.006135923322290182
        double range_min = msg->range_min;
        double range_max = msg->range_max;
        double theta = 0;
        double x_cart = 0;
        double y_cart = 0;
        double z_cart = 0;
        lidar_pixels_.data.clear();

        for (int i = 0; i < msg->ranges.size(); i++){
          if (msg->ranges[i]<=range_max && msg->ranges[i]>=range_min){
            theta = theta_min + i * theta_inc;
            x_cart = msg->ranges[i]*cos(theta);
            y_cart = msg->ranges[i]*sin(theta);
            tf2::Vector3 lidar_point(x_cart,y_cart,z_cart);
            cv::Point lidar_pixel = pinhole_geometry_->lidar_to_pixel(lidar_point);
            lidar_pixels_.data.push_back(lidar_pixel.x);
            lidar_pixels_.data.push_back(lidar_pixel.y);
          }
        }
        pub_lidar_pixels_->publish(lidar_pixels_);
      }


    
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
        // Publish line list markers, each new set of hough lines received (not individual) will replace the old one's id
        visualization_msgs::msg::Marker marker_;
        sensor_msgs::msg::PointCloud lane_points_;
        sensor_msgs::msg::PointCloud2 lane_points2_;

        lane_points_.header.frame_id = "base_footprint";
        lane_points_.header.stamp = this->now();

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
          //clear lane_points_ and marker_.points
          lane_points_.points.clear();
          marker_.points.clear();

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

          //Make a point cloud of points between p1 and p2 to publish for lane points
          double diffx = (p2.x - p1.x);
          double diffy = (p2.y - p1.y);
          double diffz = (p2.z - p1.z);
          double length = std::sqrt(diffx * diffx + diffy * diffy + diffz * diffz);
          
          double line_space = 0.03; //3 cm between points
          int total_intervals = length/line_space;
          double diffx_space = diffx/total_intervals;
          double diffy_space = diffy/total_intervals;
          double diffz_space = diffz/total_intervals;

          for (int i = 0; i <= total_intervals; i++){
            geometry_msgs::msg::Point32 point;
            point.x = p1.x + diffx_space * i;
            point.y = p1.y + diffy_space * i;
            point.z = p1.z + diffz_space * i;
            lane_points_.points.push_back(point);
          }
        }
        sensor_msgs::convertPointCloudToPointCloud2(lane_points_, lane_points2_);


        // pub_lane_points_ -> publish(lane_points_);
        pub_markers_->publish(marker_);
        pub_lane_points2_ -> publish(lane_points2_);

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