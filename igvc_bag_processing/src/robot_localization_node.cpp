// Library Includes
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// File Includes
#include "enu.hpp"

namespace robot_localization
{
    typedef Eigen::Matrix<double, 5, 1> StateVector;
    typedef Eigen::Matrix<double, 5, 5> StateMatrix;
    
    // Logical representation of indicies in state space
    enum
    {
        POS_X = 0,
        POS_Y,
        HEADING,
        SPEED,
        YAW_RATE
    };
    
    class RobotLocalization : public rclcpp::Node
    {
        public:
            RobotLocalization() : rclcpp::Node("robot_localization_node")
            {
                // 
                setupParameters();

                // Calculate reference ECEF position and ECEF to ENU rotation matrix 
                ecefRefPosition_ = llh_to_ecef(refLat_, refLon_, refAlt_);
                ecefToEnuRotMatrix_ = ecef_to_enu_rot_mat(refLat_, refLon_);

                // Use Kalman filter parameters to initialize process (Q) state matrix
                updateProcessNoiseCovariance();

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

                // Create navigation subscription object with proper callback
                subGeoPosition_ = create_subscription<sensor_msgs::msg::NavSatFix>(
                    "gps_fix",       // Topic Name
                    1,               // Number of messages that are kept in a queue when reading from topic
                    std::bind(       // Binds the subscription callback to this class instance
                        &RobotLocalization::receiveGeoPosition,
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

            // GPS Parameters
            double refLat_;
            double refLon_;
            double refAlt_;

            // Kalman Filter Parameters

            // Process Parameters (Q: process noise covariance)
            double positionProcess_;
            double headingProcess_;
            double linearSpeedProcess_;
            double angularSpeedProcess_;

            // Measurement Parameters (R: Sensor measurement noise covariance)
            double gpsMeasurement_;
            double linearSpeedMeasurement_;
            double angularSpeedMeasurement_;

            /************************************
			* Object Declarations
            ************************************/

            // 
            std::shared_ptr<tf2_ros::TransformBroadcaster> worldToBaseTfBroadcaster_;

            // 
            rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdom_;
    
            // Declaration of twist message subscription object declaration
            rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subCmdVel_;

            rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr subGeoPosition_;

            // Declaration of parameter callback object
            rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameterCallback_;


            /************************************
			* Variable Declarations
            ************************************/

            // Constant values for holding the reference position and rotation matrix
            Eigen::Vector3d ecefRefPosition_;
            Eigen::Matrix3d ecefToEnuRotMatrix_;

            // 
            rclcpp::Time lastCmdVelMsgTime_;

            // 
            StateVector stateVector_; // X
            StateMatrix stateCovariance_; // P
            StateMatrix processNoiseCovariance_; // Q

            
            rclcpp::Time estimateStateTime_;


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


                // GPS Parameters
                refLat_ = declare_parameter<double>("ref_lat", INFINITY);
                refLon_ = declare_parameter<double>("ref_lon", INFINITY);
                refAlt_ = declare_parameter<double>("ref_alt", INFINITY);

                // Verifying geodetic parameters are valid
                if (!std::isfinite(refLat_) || !std::isfinite(refLon_) || !std::isfinite(refAlt_))
                {
                    RCLCPP_ERROR(get_logger(), "Reference coordinate parameters are not set!");
                    rclcpp::shutdown();
                    return;
                }
                

                // Kalman Filter Parameters
                
                // Model Parameters (Q: process noise)
                positionProcess_ = declare_parameter<double>("q_pos", 0.1);
                headingProcess_ = declare_parameter<double>("q_heading", 0.1);
                linearSpeedProcess_ = declare_parameter<double>("q_speed", 0.1);
                angularSpeedProcess_ = declare_parameter<double>("q_yaw_rate", 0.1);
                
                // Measurement Parameters (R: Sensor measurement noise)
                gpsMeasurement_ = declare_parameter<double>("r_gnss", 1.0);
                linearSpeedMeasurement_ = declare_parameter<double>("r_speed", 0.01);
                angularSpeedMeasurement_ = declare_parameter<double>("r_yaw_rate", 0.01);


                // Creating parameter callback object
                parameterCallback_ = add_on_set_parameters_callback(
                    std::bind(  // Binds parameter update callback to this function
                        &RobotLocalization::updateParameters, 
                        this,
                        std::placeholders::_1
                    )
                );
            }

            void updateProcessNoiseCovariance(void)
            {
                // Use Kalman filter parameters to initialize process (Q) state matrix
                processNoiseCovariance_.setZero();
                processNoiseCovariance_(POS_X, POS_X) = positionProcess_ * positionProcess_;
                processNoiseCovariance_(POS_Y, POS_Y) = positionProcess_ * positionProcess_;
                processNoiseCovariance_(HEADING, HEADING) = headingProcess_ * headingProcess_;
                processNoiseCovariance_(SPEED, SPEED) = linearSpeedProcess_ * linearSpeedProcess_;
                processNoiseCovariance_(YAW_RATE, YAW_RATE) = angularSpeedProcess_ * angularSpeedProcess_;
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

                // Publish odometry message
                pubOdom_->publish(odomMsg);

                // 
                updateCmdVelFilter(msg->header.stamp, msg->twist);
            }

            // 
            void updateCmdVelFilter(const rclcpp::Time& msgStamp, const geometry_msgs::msg::Twist& twist)
            {
                // 
                if(estimateStateTime_.get_clock_type() != msgStamp.get_clock_type())
                {
                    return;
                }


                // Compute the amount of time to advance state prediction
                double stateTime = (msgStamp - estimateStateTime_).seconds();
                estimateStateTime_ = msgStamp;


                // 
                StateMatrix twistStateJacobian = calculateStateJacobian(stateVector_, stateTime);
                StateVector twistPredictedStateVector = predictStateVector(stateVector_, stateTime);
                StateMatrix twistPredictedCovariance = predictStateCovariance(twistStateJacobian, processNoiseCovariance_, stateCovariance_);

                // 
                Eigen::Matrix<double, 2, 5> C;
                C.row(0) << 0, 0, 0, 1, 0;
                C.row(1) << 0, 0, 0, 0, 1;

                // Use C and predicted state to compute expected measurement
                Eigen::Matrix<double, 2, 1> expectedTwistMeasurement;
                expectedTwistMeasurement << twistPredictedStateVector(SPEED), twistPredictedStateVector(YAW_RATE);
            
                // Put measurements in an Eigen object
                Eigen::Matrix<double, 2, 1> actualGpsMeasurement;
                actualGpsMeasurement << twist.linear.x, twist.angular.z;

                // Construct measurement covariance matrix
                Eigen::Matrix<double, 2, 2> R;
                R.row(0) << linearSpeedMeasurement_ * linearSpeedMeasurement_ , 0;
                R.row(1) << 0, angularSpeedMeasurement_ * angularSpeedMeasurement_;

                // Compute Kalman gain
                Eigen::Matrix<double, 2, 2> S;
                Eigen::Matrix<double, 5, 2> K;

                S = C * twistPredictedCovariance * C.transpose() + R;
                K = twistPredictedCovariance * C.transpose() * S.inverse();

                // Update filter estimate based on difference between actual and expected measurements
                stateVector_ = twistPredictedStateVector + K * (actualGpsMeasurement - expectedTwistMeasurement);

                // Wrap heading estimate between -pi and +pi
                if(stateVector_(HEADING) > M_PI)
                {
                    stateVector_(HEADING) -= 2 * M_PI;
                } 
                else if(stateVector_(HEADING) < -M_PI)
                {
                    stateVector_(HEADING) += 2 * M_PI;
                }

                // Update estimate error covariance using Kalman gain matrix
                stateCovariance_ = (StateMatrix::Identity() - K * C) * twistPredictedCovariance;
            }

            // Subscription callback to obtain current position in geodetic coordinates and update Kalman filter
            void receiveGeoPosition(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg)
            {
                double altitude;

                // 
                if(!std::isfinite(msg->altitude))
                {
                    altitude = refAlt_;
                }
                else
                {
                    altitude = msg->altitude;
                }

                // Convert LLH to ECEF coordinates
                Eigen::Vector3d ecefCurrPosition = llh_to_ecef(msg->latitude, msg->longitude, altitude);

                // Transform ECEF coordinates to ENU coordinates using rotation matrix with respect to reference point in ECEF coordinates
                Eigen::Vector3d enuCurrPosition = ecefToEnuRotMatrix_ * (ecefCurrPosition - ecefRefPosition_);
            
                updateGpsFilter(msg->header.stamp, enuCurrPosition);

                // NOTE: Not sure if this should be kept or not

                // Update TF transform with new ENU position
                geometry_msgs::msg::TransformStamped enuTransformMsg;
                enuTransformMsg.header.stamp = msg->header.stamp;
                enuTransformMsg.header.frame_id = "world";
                enuTransformMsg.child_frame_id = "gnss";
                enuTransformMsg.transform.rotation.w = 1.0;
                enuTransformMsg.transform.translation.x = enuCurrPosition.x();
                enuTransformMsg.transform.translation.y = enuCurrPosition.y();
                enuTransformMsg.transform.translation.z = 0;

                worldToBaseTfBroadcaster_->sendTransform(enuTransformMsg);
            }

            // 
            void updateGpsFilter(const rclcpp::Time& msgStamp, const Eigen::Vector3d& enuPosition)
            {
                if(estimateStateTime_.get_clock_type() != msgStamp.get_clock_type())
                {
                    stateVector_ = {enuPosition.x(), enuPosition.y(), 0, 0, 0};

                    stateCovariance_ = StateMatrix::Identity();

                    estimateStateTime_ = msgStamp;
                    
                    return;
                }


                // Compute the amount of time to advance state prediction
                double stateTime = (msgStamp - estimateStateTime_).seconds();
                estimateStateTime_ = msgStamp;


                // 
                StateMatrix gpsStateJacobian = calculateStateJacobian(stateVector_, stateTime);
                StateVector gpsPredictedStateVector = predictStateVector(stateVector_, stateTime);
                StateMatrix gpsPredictedCovariance = predictStateCovariance(gpsStateJacobian, processNoiseCovariance_, stateCovariance_);

                // 
                Eigen::Matrix<double, 2, 5> C;
                C.row(0) << 1, 0, 0, 0, 0;
                C.row(1) << 0, 1, 0, 0, 0;

                // Use C and predicted state to compute expected measurement
                Eigen::Matrix<double, 2, 1> expectedGpsMeasurement;
                expectedGpsMeasurement << gpsPredictedStateVector(POS_X), gpsPredictedStateVector(POS_Y);
            
                // Put measurements in an Eigen object
                Eigen::Matrix<double, 2, 1> actualGpsMeasurement;
                actualGpsMeasurement << enuPosition.x(), enuPosition.y();

                // Construct measurement covariance matrix
                Eigen::Matrix<double, 2, 2> R;
                R.row(0) << gpsMeasurement_ * gpsMeasurement_ , 0;
                R.row(1) << 0, gpsMeasurement_ * gpsMeasurement_;

                // Compute Kalman gain
                Eigen::Matrix<double, 2, 2> S;
                Eigen::Matrix<double, 5, 2> K;

                S = C * gpsPredictedCovariance * C.transpose() + R;
                K = gpsPredictedCovariance * C.transpose() * S.inverse();

                // Update filter estimate based on difference between actual and expected measurements
                stateVector_ = gpsPredictedStateVector + K * (actualGpsMeasurement - expectedGpsMeasurement);

                // Wrap heading estimate between -pi and +pi
                if(stateVector_(HEADING) > M_PI)
                {
                    stateVector_(HEADING) -= 2 * M_PI;
                } 
                else if(stateVector_(HEADING) < -M_PI)
                {
                    stateVector_(HEADING) += 2 * M_PI;
                }

                // Update estimate error covariance using Kalman gain matrix
                stateCovariance_ = (StateMatrix::Identity() - K * C) * gpsPredictedCovariance;
            }

            // Partial derivative of state space equations with respect to each state (each row is a different state space equation and each column is a different partial derivative of that equation)
            StateMatrix calculateStateJacobian(const StateVector &currentState, double timeInterval)
            {
                StateMatrix newStateMatrix;

                // Lecture 22 slide 5
                newStateMatrix.row(POS_X) << 1, 0, (-timeInterval * currentState(SPEED) * sin(currentState(HEADING))), timeInterval * cos(currentState(HEADING)), 0;
                newStateMatrix.row(POS_Y) <<  0, 1,  (timeInterval * currentState(SPEED) * cos(currentState(HEADING))), timeInterval * sin(currentState(HEADING)), 0;
                newStateMatrix.row(HEADING) << 0, 0, 1, 0, timeInterval;
                newStateMatrix.row(SPEED) << 0, 0, 0, 1, 0;
                newStateMatrix.row(YAW_RATE) << 0, 0, 0, 0, 1;

                return newStateMatrix;
            }

            // 
            StateVector predictStateVector(const StateVector &currentState, double timeInterval)
            {
                StateVector newState;

                // Discrete State Equations (Lecture 22 slide 4)
                newState(POS_X) = currentState(POS_X) + (timeInterval * currentState(SPEED) * cos(currentState(HEADING)));
                newState(POS_Y) = currentState(POS_Y) + (timeInterval * currentState(SPEED) * sin(currentState(HEADING)));
                newState(HEADING) = currentState(HEADING) + (timeInterval * currentState(YAW_RATE));
                newState(SPEED) = currentState(SPEED);
                newState(YAW_RATE) = currentState(YAW_RATE);

                return newState;
            }

            // 
            StateMatrix predictStateCovariance(const StateMatrix& currentStateMatrix, const StateMatrix& processNoiseCovariance, const StateMatrix& currentStateCovariance)
            {
                StateMatrix newCovariance;

                newCovariance =  (currentStateMatrix * currentStateCovariance * currentStateMatrix.transpose()) + processNoiseCovariance;
                
                return newCovariance;
            }

            // Callback function for when a parameter is updated
            rcl_interfaces::msg::SetParametersResult updateParameters(const std::vector<rclcpp::Parameter> &parameters)
            {
                for (const rclcpp::Parameter& p : parameters)
                {
                    if(p.get_name() == "q_pos")
                    {
                        positionProcess_ = p.as_double();
                    }
                    else if(p.get_name() == "q_heading") 
                    {
                        headingProcess_ = p.as_double();
                    } 
                    else if(p.get_name() == "q_speed") {
                        linearSpeedProcess_ = p.as_double();
                    } 
                    else if(p.get_name() == "q_yaw_rate") {
                        angularSpeedProcess_= p.as_double();
                    } 
                    else if(p.get_name() == "r_gnss") {
                        gpsMeasurement_ = p.as_double();
                    } 
                    else if(p.get_name() == "r_speed") {
                        linearSpeedMeasurement_ = p.as_double();
                    } 
                    else if(p.get_name() == "r_yaw_rate") 
                    {
                        angularSpeedMeasurement_= p.as_double();
                    }
                }
              
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;
                return result;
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