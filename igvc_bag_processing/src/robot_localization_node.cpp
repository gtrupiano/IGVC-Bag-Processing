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
                // Delcare and initialize ROS parameters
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

            // Used to track whether the deadreckoning approach is wanted or Kalman filter approach
            bool useKalmanFilter_;

            // Process Parameters (Q: process noise covariance)
            double positionProcessNoiseStdDev_;
            double headingProcessNoiseStdDev_;
            double linearSpeedProcessNoiseStdDev_;
            double angularSpeedProcessNoiseStdDev_;

            // Measurement Parameters (R: Sensor measurement noise covariance)
            double gpsMeasurementNoiseStdDev_;
            double linearSpeedMeasurementNoiseStdDev_;
            double angularSpeedMeasurementNoiseStdDev_;

            /************************************
			* Object Declarations
            ************************************/

            // Declaration of TF broadcaster object (handles publishing world to base coordinate frame transformations)
            std::shared_ptr<tf2_ros::TransformBroadcaster> worldToBaseTfBroadcaster_;

            // Declaration of Odometry publisher object
            rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdom_;
    
            // Declaration of twist message subscription object
            rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr subCmdVel_;

            // Declaration of GPS message subscription object
            rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr subGeoPosition_;

            // Declaration of parameter callback object
            rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameterCallback_;


            /************************************
			* Variable Declarations
            ************************************/

            // Constant values for holding the reference position and rotation matrix
            Eigen::Vector3d ecefRefPosition_;
            Eigen::Matrix3d ecefToEnuRotMatrix_;

            // Timestamp of the previous Command Velocity message (Twist)
            rclcpp::Time lastCmdVelMsgTime_;

            // Kalman filter state estimate and state error covariance
            StateVector stateEstimate_; // X^
            StateMatrix stateErrorCovariance_; // P

            // Process noise covariance matrix representing uncertainty in the state model
            StateMatrix processNoiseCovariance_; // Q

            // Timestamp relating to the latest Kalman filter state estimate
            rclcpp::Time stateEstimateTime_;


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
                positionProcessNoiseStdDev_ = declare_parameter<double>("q_pos", 0.1);
                headingProcessNoiseStdDev_ = declare_parameter<double>("q_heading", 0.1);
                linearSpeedProcessNoiseStdDev_ = declare_parameter<double>("q_speed", 0.1);
                angularSpeedProcessNoiseStdDev_ = declare_parameter<double>("q_yaw_rate", 0.1);
                
                // Measurement Parameters (R: Sensor measurement noise)
                gpsMeasurementNoiseStdDev_ = declare_parameter<double>("r_gnss", 1.0);
                linearSpeedMeasurementNoiseStdDev_ = declare_parameter<double>("r_speed", 0.01);
                angularSpeedMeasurementNoiseStdDev_ = declare_parameter<double>("r_yaw_rate", 0.01);

                useKalmanFilter_ = declare_parameter<bool>("use_kalman_filter", true);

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
                processNoiseCovariance_(POS_X, POS_X) = positionProcessNoiseStdDev_ * positionProcessNoiseStdDev_;
                processNoiseCovariance_(POS_Y, POS_Y) = positionProcessNoiseStdDev_ * positionProcessNoiseStdDev_;
                processNoiseCovariance_(HEADING, HEADING) = headingProcessNoiseStdDev_ * headingProcessNoiseStdDev_;
                processNoiseCovariance_(SPEED, SPEED) = linearSpeedProcessNoiseStdDev_ * linearSpeedProcessNoiseStdDev_;
                processNoiseCovariance_(YAW_RATE, YAW_RATE) = angularSpeedProcessNoiseStdDev_ * angularSpeedProcessNoiseStdDev_;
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

                
                // Update the Kalman filter using the latest wheel encoder measurements
                updateFilterWithCmdVel(msg->header.stamp, msg->twist);


                // Values for estimated robot localization parameter (will change whether using deadreckoning or Kalman filter)
                double estimatedPosX = 0.0; 
                double estimatedPosY = 0.0;
                double estimatedHeading = 0.0;

                // Change how position is estimated (using deadreckoning or Kalman filter)
                if(useKalmanFilter_)
                {
                    // Verify the Kalman filter has been initialized before accessing the state estimate
                    if(stateEstimateTime_.get_clock_type() != currentCmdVelMsgTime.get_clock_type())
                    {
                        return;
                    }

                    // Uses state vector for estimated position and heading
                    estimatedPosX = stateEstimate_(POS_X);
                    estimatedPosY = stateEstimate_(POS_Y);
                    estimatedHeading = stateEstimate_(HEADING);
                }
                else
                {
                    // Uses deadreckoning for estimated position and heading
                    estimatedPosX = robotPosX_;
                    estimatedPosY = robotPosY_;
                    estimatedHeading = robotHeadingAngle_;
                }

                // Convert rotation estimation into quaternion (this is needed to be properly publish the transform)
                tf2::Quaternion robotRotationQuat;
                robotRotationQuat.setRPY(0,0,estimatedHeading);


                // Create a transform stamped message to send using the broadcaster using the estimated position and orientation from the Forward Euler Integration step
                geometry_msgs::msg::TransformStamped worldToBaseTransformMsg;
                
                // Populate the transform message with the proper timing and frame info
                worldToBaseTransformMsg.header.stamp = currentCmdVelMsgTime;
                worldToBaseTransformMsg.header.frame_id = parentFrame_;
                worldToBaseTransformMsg.child_frame_id = childFrame_;
                
                // Populate the transform message with the robot x,y position
                worldToBaseTransformMsg.transform.translation.x = estimatedPosX;
                worldToBaseTransformMsg.transform.translation.y = estimatedPosY;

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
                odomMsg.pose.pose.position.x = estimatedPosX;
                odomMsg.pose.pose.position.y = estimatedPosY;

                // Populate the transform message with the robot rotation (using the transform message created previously)
                odomMsg.pose.pose.orientation =  worldToBaseTransformMsg.transform.rotation;

                // Publish odometry message
                pubOdom_->publish(odomMsg);
            }

            void updateFilterWithCmdVel(const rclcpp::Time& msgStamp, const geometry_msgs::msg::Twist& twist)
            {
                // Determine whether the first Command Velocity message has been received so proper initialization of Kalman states can be set before adjusting output
                if(stateEstimateTime_.get_clock_type() != msgStamp.get_clock_type())
                {
                    return;
                }


                // Compute the amount of time to advance state prediction
                double deltaTime = (msgStamp - stateEstimateTime_).seconds();
                stateEstimateTime_ = msgStamp;


                // Calculate the state Jacobian and predict the next state and error covariance
                StateMatrix cmdVelStateJacobian = calculateStateJacobian(stateEstimate_, deltaTime); // A
                StateVector cmdVelPredictedState = predictStateVector(stateEstimate_, deltaTime); // X^predicted
                StateMatrix cmdVelPredictedStateCovariance = predictStateCovariance(cmdVelStateJacobian, processNoiseCovariance_, stateErrorCovariance_); // P

                // Create the wheel encoder measurement Jacobian
                Eigen::Matrix<double, 2, 5> cmdVelMeasurementJacobian; // C
                cmdVelMeasurementJacobian.row(0) << 0, 0, 0, 1, 0;
                cmdVelMeasurementJacobian.row(1) << 0, 0, 0, 0, 1;

                // Use C and predicted state to compute expected measurement
                Eigen::Matrix<double, 2, 1> expectedCmdVelMeasurement; // Y^
                expectedCmdVelMeasurement << cmdVelPredictedState(SPEED), cmdVelPredictedState(YAW_RATE);
            
                // Put measurements in an Eigen object
                Eigen::Matrix<double, 2, 1> actualCmdVelMeasurement; // Y
                actualCmdVelMeasurement << twist.linear.x, twist.angular.z;

                // Construct measurement covariance matrix
                Eigen::Matrix<double, 2, 2> cmdVelMeasurementNoiseCovariance; // R
                cmdVelMeasurementNoiseCovariance.row(0) << linearSpeedMeasurementNoiseStdDev_ * linearSpeedMeasurementNoiseStdDev_ , 0;
                cmdVelMeasurementNoiseCovariance.row(1) << 0, angularSpeedMeasurementNoiseStdDev_ * angularSpeedMeasurementNoiseStdDev_;

                // Compute Kalman gain
                Eigen::Matrix<double, 2, 2> cmdVelResidualCovariance; // S
                Eigen::Matrix<double, 5, 2> cmdVelKalmanGain; // K

                cmdVelResidualCovariance = cmdVelMeasurementJacobian * cmdVelPredictedStateCovariance * cmdVelMeasurementJacobian.transpose() + cmdVelMeasurementNoiseCovariance;
                cmdVelKalmanGain = cmdVelPredictedStateCovariance * cmdVelMeasurementJacobian.transpose() * cmdVelResidualCovariance.inverse();

                // Update filter estimate based on difference between actual and expected measurements
                stateEstimate_ = cmdVelPredictedState + cmdVelKalmanGain * (actualCmdVelMeasurement - expectedCmdVelMeasurement);

                // Wrap heading estimate between -pi and +pi
                if(stateEstimate_(HEADING) > M_PI)
                {
                    stateEstimate_(HEADING) -= 2 * M_PI;
                } 
                else if(stateEstimate_(HEADING) < -M_PI)
                {
                    stateEstimate_(HEADING) += 2 * M_PI;
                }

                // Update estimate error covariance using Kalman gain matrix
                stateErrorCovariance_ = (StateMatrix::Identity() - cmdVelKalmanGain * cmdVelMeasurementJacobian) * cmdVelPredictedStateCovariance;
            }

            // Subscription callback to obtain current position in geodetic coordinates and update Kalman filter
            void receiveGeoPosition(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg)
            {
                double altitude;

                // Determine whether the received altitude values is real. If it is then use it else use the reference altitude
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
                
                // Update the Kalman filter using the latest GPS measurements
                updateFilterWithGps(msg->header.stamp, enuCurrPosition);

                // NOTE: Not sure if this should be kept or not (TODO)

                // // Update TF transform with new ENU position
                // geometry_msgs::msg::TransformStamped enuTransformMsg;
                // enuTransformMsg.header.stamp = msg->header.stamp;
                // enuTransformMsg.header.frame_id = "world";
                // enuTransformMsg.child_frame_id = "gnss";
                // enuTransformMsg.transform.rotation.w = 1.0;
                // enuTransformMsg.transform.translation.x = enuCurrPosition.x();
                // enuTransformMsg.transform.translation.y = enuCurrPosition.y();
                // enuTransformMsg.transform.translation.z = 0;

                // worldToBaseTfBroadcaster_->sendTransform(enuTransformMsg);
            }

            void updateFilterWithGps(const rclcpp::Time& msgStamp, const Eigen::Vector3d& enuPosition)
            {
                // Determine whether the first GPS message has been received so proper initialization of Kalman states can be set before adjusting output
                if(stateEstimateTime_.get_clock_type() != msgStamp.get_clock_type())
                {
                    // Update state vector with base ENU position since this is the first GPS message received
                    stateEstimate_ = 
                    {
                        enuPosition.x(), 
                        enuPosition.y(), 
                        robotHeadingAngle_, 
                        0, 
                        0
                    };

                    // Start with a identity covariance state matrix since it is uninitialized
                    stateErrorCovariance_ = StateMatrix::Identity();

                    // Updates the uninitialized state time to the current time
                    stateEstimateTime_ = msgStamp;
                    
                    return;
                }


                // Compute the amount of time to advance state prediction
                double deltaTime = (msgStamp - stateEstimateTime_).seconds();
                stateEstimateTime_ = msgStamp;


                // Calculate the state Jacobian and predict the next state and error covariance
                StateMatrix gpsStateJacobian = calculateStateJacobian(stateEstimate_, deltaTime);
                StateVector gpsPredictedState = predictStateVector(stateEstimate_, deltaTime);
                StateMatrix gpsPredictedStateCovariance = predictStateCovariance(gpsStateJacobian, processNoiseCovariance_, stateErrorCovariance_);

                // Create the GPS measurement Jacobian
                Eigen::Matrix<double, 2, 5> gpsMeasurementJacobian; // C
                gpsMeasurementJacobian.row(0) << 1, 0, 0, 0, 0;
                gpsMeasurementJacobian.row(1) << 0, 1, 0, 0, 0;

                // Use C and predicted state to compute expected measurement
                Eigen::Matrix<double, 2, 1> expectedGpsMeasurement; // Y^
                expectedGpsMeasurement << gpsPredictedState(POS_X), gpsPredictedState(POS_Y);
            
                // Put measurements in an Eigen object
                Eigen::Matrix<double, 2, 1> actualGpsMeasurement; // y
                actualGpsMeasurement << enuPosition.x(), enuPosition.y();

                // Create measurement covariance matrix
                Eigen::Matrix<double, 2, 2> gpsMeasurementNoiseCovariance; // R
                gpsMeasurementNoiseCovariance.row(0) << gpsMeasurementNoiseStdDev_ * gpsMeasurementNoiseStdDev_ , 0;
                gpsMeasurementNoiseCovariance.row(1) << 0, gpsMeasurementNoiseStdDev_ * gpsMeasurementNoiseStdDev_;

                // Compute Kalman gain
                Eigen::Matrix<double, 2, 2> gpsResidualCovariance; // S
                Eigen::Matrix<double, 5, 2> gpsKalmanGain; // K

                gpsResidualCovariance = gpsMeasurementJacobian * gpsPredictedStateCovariance * gpsMeasurementJacobian.transpose() + gpsMeasurementNoiseCovariance;
                gpsKalmanGain = gpsPredictedStateCovariance * gpsMeasurementJacobian.transpose() * gpsResidualCovariance.inverse();

                // Update filter estimate based on difference between actual and expected measurements
                stateEstimate_ = gpsPredictedState + gpsKalmanGain * (actualGpsMeasurement - expectedGpsMeasurement);

                // Wrap heading estimate between -pi and +pi
                if(stateEstimate_(HEADING) > M_PI)
                {
                    stateEstimate_(HEADING) -= 2 * M_PI;
                } 
                else if(stateEstimate_(HEADING) < -M_PI)
                {
                    stateEstimate_(HEADING) += 2 * M_PI;
                }

                // Update estimate error covariance using Kalman gain matrix
                stateErrorCovariance_ = (StateMatrix::Identity() - gpsKalmanGain * gpsMeasurementJacobian) * gpsPredictedStateCovariance;
            }

            // Partial derivative of state space equations with respect to each state (each row is a different state space equation and each column is a different partial derivative of that equation)
            StateMatrix calculateStateJacobian(const StateVector &currentState, double timeInterval)
            {
                StateMatrix stateJacobian;

                // Lecture 22 slide 5
                stateJacobian.row(POS_X) << 1, 0, (-timeInterval * currentState(SPEED) * sin(currentState(HEADING))), timeInterval * cos(currentState(HEADING)), 0;
                stateJacobian.row(POS_Y) <<  0, 1,  (timeInterval * currentState(SPEED) * cos(currentState(HEADING))), timeInterval * sin(currentState(HEADING)), 0;
                stateJacobian.row(HEADING) << 0, 0, 1, 0, timeInterval;
                stateJacobian.row(SPEED) << 0, 0, 0, 1, 0;
                stateJacobian.row(YAW_RATE) << 0, 0, 0, 0, 1;

                return stateJacobian;
            }

            // This uses the same calculations as the deadreckoning approach but this is only a portion of the Kalman filter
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

            StateMatrix predictStateCovariance(const StateMatrix& stateJacobian, const StateMatrix& processNoiseCovariance, const StateMatrix& stateErrorCovariance)
            {
                StateMatrix predictedStateCovariance;

                predictedStateCovariance =  (stateJacobian * stateErrorCovariance * stateJacobian.transpose()) + processNoiseCovariance;
                
                return predictedStateCovariance;
            }

            // Callback function for when a parameter is updated
            rcl_interfaces::msg::SetParametersResult updateParameters(const std::vector<rclcpp::Parameter> &parameters)
            {
                for (const rclcpp::Parameter& p : parameters)
                {
                    if(p.get_name() == "q_pos")
                    {
                        positionProcessNoiseStdDev_ = p.as_double();
                    }
                    else if(p.get_name() == "q_heading") 
                    {
                        headingProcessNoiseStdDev_ = p.as_double();
                    } 
                    else if(p.get_name() == "q_speed") {
                        linearSpeedProcessNoiseStdDev_ = p.as_double();
                    } 
                    else if(p.get_name() == "q_yaw_rate") {
                        angularSpeedProcessNoiseStdDev_= p.as_double();
                    } 
                    else if(p.get_name() == "r_gnss") {
                        gpsMeasurementNoiseStdDev_ = p.as_double();
                    } 
                    else if(p.get_name() == "r_speed") {
                        linearSpeedMeasurementNoiseStdDev_ = p.as_double();
                    } 
                    else if(p.get_name() == "r_yaw_rate") 
                    {
                        angularSpeedMeasurementNoiseStdDev_= p.as_double();
                    }
                    else if(p.get_name() == "use_kalman_filter")
                    {
                        useKalmanFilter_ = p.as_bool();
                    }
                    else
                    {
                        RCLCPP_INFO_STREAM(
                            this->get_logger(),
                            "Parameter Name Not Detected: " << p.get_name()
                        );
                    }
                }

                // Recalculate the process noise covariance using the updated parameters
                updateProcessNoiseCovariance();
              
                // Indicate that the parameter update was successful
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