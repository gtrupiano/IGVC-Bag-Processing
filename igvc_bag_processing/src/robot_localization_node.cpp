#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace robot_localization
{
    class RobotLocalization : public rclcpp::Node
    {
        public:
            RobotLocalization() : rclcpp::Node("robot_localization_node")
            {
                // 
                setupParameters();

                worldToBaseTfBroadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

                // Create odometry message publisher object
                pubOdom_ = create_publisher<nav_msgs::msg::Odometry>(
                    "odom",   // Topic Name
                    1         // Number of messages kept in the queue when publishing to topic
                );

                // Create command velocity subscription object with proper callback
                subCmdVel_ = create_subscription<geometry_msgs::msg::TwistStamped>(
                    "twist",    // Topic Name
                    1,          // Number of messages that are kept in a queue when reading from topic
                    std::bind(  // Binds the subscription callback to this class instance
                        &RobotLocalization::receiveCmdVelMsg,
                        this,
                        std::placeholders::_1
                    )
                );
            }
        
        private:
            /************************************
			* Parameter Declarations
            ************************************/

            // Frame Parameters
            std::string parentFrame_;
            std::string childFrame_;

            // Position Parameters
            double robotPosX_;
            double robotPosY_;
            double robotHeadingAngle_;

            /************************************
			* Object Declarations
            ************************************/

            // 
            std::shared_ptr<tf2_ros::TransformBroadcaster> worldToBaseTfBroadcaster_;

            // 
            rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdom_;
    
            // Declaration of twist message subscription object declaration
            rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subCmdVel_;


            /************************************
			* Variable Declarations
            ************************************/

            // 
            rclcpp::Time lastCmdVelMsgTime_;


            /****************************************************************
			* Class Functions
			****************************************************************/

            // Declares all needed parameters with either the value from the launch file or the default value
            void setupParameters(void)
            {
                // Frame Parameters
                parentFrame_ = declare_parameter<std::string>(
                    "parent_frame",
                    "world"
                );

                childFrame_ = declare_parameter<std::string>(
                    "child_frame",
                    "base_footprint"
                );


                // Position Parameters
                robotPosX_ = declare_parameter<double>(
                    "initial_x_position",
                    0.0
                );

                robotPosY_ = declare_parameter<double>(
                    "initial_y_position",
                    0.0
                );

                robotHeadingAngle_ = declare_parameter<double>(
                    "initial_heading_angle",
                    0.0
                );

                // Convert heading angle from degees to radians
                robotHeadingAngle_ *= M_PI / 180.0;
            }

            // Twist Subscription Callback Function
            void receiveCmdVelMsg(const geometry_msgs::msg::TwistStamped::ConstSharedPtr msg)
            {
                // Store time of when twist message was received
                rclcpp::Time currentCmdVelMsgTime = msg->header.stamp;

                // In case where this is the first message (last twist hadn't been initialized)
                if(lastCmdVelMsgTime_.nanoseconds() == 0)
                {
                    // Update last twist time with current time and return
                    lastCmdVelMsgTime_ = currentCmdVelMsgTime;
                    return;
                }


                // Calculate time since last twist message has been received
                double timeSinceLastMsg = (currentCmdVelMsgTime - lastCmdVelMsgTime_).seconds();
            
                // Update time since last twist message
                lastCmdVelMsgTime_ = currentCmdVelMsgTime;


                // Integrate the discrete vehicle state space equations by using Forward Euler Integration which is just adding the change that occured over the time between messages
                robotPosX_ += timeSinceLastMsg * (msg->twist.linear.x * cos(robotHeadingAngle_));
                robotPosY_ += timeSinceLastMsg * (msg->twist.linear.x * sin(robotHeadingAngle_));
                robotHeadingAngle_ += timeSinceLastMsg * msg->twist.angular.z;

                // Convert rotation estimation into quaternion (this is needed to be properly publish the transform)
                tf2::Quaternion robotRotationQuat;
                robotRotationQuat.setRPY(0,0,robotHeadingAngle_);


                // Create a transform stamped message to send using the broadcaster using the estimated position and orientation from the Forward Euler Integration step
                geometry_msgs::msg::TransformStamped worldToBaseTransformMsg;
                
                // Populate the transform message with the proper timing and frame info
                worldToBaseTransformMsg.header.stamp = currentCmdVelMsgTime;
                worldToBaseTransformMsg.header.frame_id = parentFrame_;
                worldToBaseTransformMsg.child_frame_id = childFrame_;
                
                // Populate the transform message with the robot x,y position
                worldToBaseTransformMsg.transform.translation.x = robotPosX_;
                worldToBaseTransformMsg.transform.translation.y = robotPosY_;

                // Populate the transform message with the robot rotation (quaternion which was converted previously)
                worldToBaseTransformMsg.transform.rotation.w = robotRotationQuat.w();
                worldToBaseTransformMsg.transform.rotation.x = robotRotationQuat.x();
                worldToBaseTransformMsg.transform.rotation.y = robotRotationQuat.y();
                worldToBaseTransformMsg.transform.rotation.z = robotRotationQuat.z();

                // Broadcast transform from would to base footprint
                worldToBaseTfBroadcaster_->sendTransform(worldToBaseTransformMsg);
            
            
                // Create an odometry message with the latest position and orientation estimates
                nav_msgs::msg::Odometry odomMsg;

                // Populate the odometry message with the proper timing and frame info
                odomMsg.header.stamp = currentCmdVelMsgTime;
                odomMsg.header.frame_id = parentFrame_;
                odomMsg.child_frame_id = childFrame_;
                
                // Populate the odometry message with the robot x,y position
                odomMsg.pose.pose.position.x = robotPosX_;
                odomMsg.pose.pose.position.y = robotPosY_;

                // Populate the transform message with the robot rotation (using the transform message created previously)
                odomMsg.pose.pose.orientation =  worldToBaseTransformMsg.transform.rotation;

                // Populate odometry message with twist message that this callback already received
                odomMsg.twist.twist = msg->twist;

                // Publish odometry message
                pubOdom_->publish(odomMsg);
            }
    };
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node_instance = std::make_shared<robot_localization::RobotLocalization>();
    rclcpp::spin(node_instance);
    rclcpp::shutdown();
    return 0;
}