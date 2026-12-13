#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from rcl_interfaces.msg import SetParametersResult
import cv2
import cv_bridge
import numpy as np
from std_msgs.msg import Int32MultiArray


class HoughTransformNode(Node):
    def __init__(self):
        super().__init__('hough_transform_node')

        self.lidar_roi_above_ = self.declare_parameter('lidar_roi_above', 80).value
        self.lidar_roi_below_ = self.declare_parameter('lidar_roi_below', 200).value
        self.lidar_roi_width_ = self.declare_parameter('lidar_roi_width', 25).value


        self.blue_thres_ = self.declare_parameter('blue_thres', 130).value
        self.erode_size_ = self.declare_parameter('erode_size', 1).value
        self.dilate_size_ = self.declare_parameter('dilate_size', 1).value
        self.hough_rho_res_ = self.declare_parameter('hough_rho_res', 10).value
        self.hough_theta_res_ = self.declare_parameter('hough_theta_res', 0.05).value
        self.hough_threshold_ = self.declare_parameter('hough_threshold', 10).value
        self.hough_min_length_ = self.declare_parameter('hough_min_length', 20).value
        self.hough_max_gap_ = self.declare_parameter('hough_max_gap', 50).value
        self.add_on_set_parameters_callback(self.param_update)

        self.bridge_ = cv_bridge.CvBridge()
        self.sub_image_ = self.create_subscription(Image, 'image', self.recv_image, 1)

        #publish hough line message
        self.pub_hough_lines_ = self.create_publisher(Int32MultiArray, 'hough_lines', 1)
        #subscribe to lidar pixels 
        self.sub_lidar_pixels = self.create_subscription(Int32MultiArray, 'lidar_pixels', self.recv_lidar_pixels, 1)
    
        # Creating timer object for applying ROI, calculating hough lines, and drawing them
        self.process_image_timer = self.create_timer(
            timer_period_sec=0.1, # Determined by looking at the frequency of image topic (around 10hz)
            callback=self.apply_ROI_and_lines_timer_callback
        )            

        cv2.namedWindow('Raw Image', cv2.WINDOW_AUTOSIZE)
        cv2.namedWindow('ROI Mask', cv2.WINDOW_AUTOSIZE)
        cv2.namedWindow('Blue Image', cv2.WINDOW_AUTOSIZE)
        cv2.namedWindow('Thres Image', cv2.WINDOW_AUTOSIZE)
        cv2.namedWindow('Erode Image', cv2.WINDOW_AUTOSIZE)
        cv2.namedWindow('Dilate Image', cv2.WINDOW_AUTOSIZE)
        cv2.namedWindow('Canny Image', cv2.WINDOW_AUTOSIZE)
        cv2.namedWindow('Lines Image', cv2.WINDOW_AUTOSIZE)

        self.lidar_pixels = []

        self.raw_img = None

        self.initial_lidar_data_present = False
        self.initial_image_data_present = False


    def recv_lidar_pixels(self, msg):
        # Needed to tell rest of the system that at least one lidar message has been received
        if(self.initial_lidar_data_present == False):
            self.initial_lidar_data_present = True
        
        self.lidar_pixels = list(msg.data)
  

    def recv_image(self, msg):
        # Needed to tell rest of the system that at least one image has been received
        if(self.initial_image_data_present == False):
            self.initial_image_data_present = True

        # Convert raw image from ROS image message into a numpy array
        self.raw_img = self.bridge_.imgmsg_to_cv2(msg, msg.encoding)

    # 
    def apply_ROI_and_lines_timer_callback(self):
        # Needed to make sure timer callback doesn't try to do data processing without data being present
        if self.initial_lidar_data_present and self.initial_image_data_present:
            roi_image = self.remove_conflicting_points()
            self.calculate_and_draw_lines(roi_image)

    # Removes part of the image that has LIDAR points in addition to a tunable area around each point before doing hough algorithm
    def remove_conflicting_points(self):
        lidar_mask = np.zeros((self.raw_img.shape[0], self.raw_img.shape[1]), dtype=np.uint8)

        # Looping through each lidar point (x,y)
        # Needs to be +2 incrementation since lidar_pixels is a 1D array of x and y
        for i in range(0, len(self.lidar_pixels) - 1, 2):
            # Getting X and Y points from LIDAR point
            x = self.lidar_pixels[i]
            y = self.lidar_pixels[i+1]

            # Setting that point in the lidar mask (based on the raw img, to 0)
            # 
            if 0 <=  x < self.raw_img.shape[1] and 0 <= y < self.raw_img.shape[0]:
                cv2.rectangle(
                    lidar_mask,
                    ((x - self.lidar_roi_width_), (y - self.lidar_roi_above_)),
                    ((x + self.lidar_roi_width_), (y + self.lidar_roi_below_)),
                    255,
                    thickness=-1
                )

        # Inverting it to make it so placse where lidar points were detected are 0 and rest is 1
        remove_lidar_mask = cv2.bitwise_not(lidar_mask)

        # Combine the original image with the remove lidar mask to have the new raw image without the lidar obstacles
        removed_objects_image = cv2.bitwise_and(
            self.raw_img,
            self.raw_img,
            mask=remove_lidar_mask
        )

        cv2.imshow('ROI Mask', removed_objects_image)
        cv2.waitKey(1)

        return removed_objects_image

    def calculate_and_draw_lines(self, roi_image):
        cv2.imshow('Raw Image', self.raw_img)
        cv2.waitKey(1)

        # Split RGB image into its three separate channels
        split_images = cv2.split(roi_image)

        # Extract the blue channel into its own grayscale image
        blue_image = split_images[0]

        cv2.imshow('Blue Image', blue_image)
        cv2.waitKey(1)

        # Apply binary threshold to create a binary image where white pixels correspond to high blue values
        _, thres_img = cv2.threshold(blue_image, self.blue_thres_, 255, cv2.THRESH_BINARY)

        cv2.imshow('Thres Image', thres_img)
        cv2.waitKey(1)

        # Apply erosion to clean up noise
        erode_kernel = np.ones(shape=(self.erode_size_, self.erode_size_), dtype=np.uint8)
        erode_img = cv2.erode(thres_img, erode_kernel)

        cv2.imshow('Erode Image', erode_img)
        cv2.waitKey(1)

        # Apply dilation to expand regions that passed the erosion filter
        dilate_kernel = np.ones(shape=(self.dilate_size_, self.dilate_size_), dtype=np.uint8)
        dilate_img = cv2.dilate(erode_img, dilate_kernel)

        cv2.imshow('Dilate Image', dilate_img)
        cv2.waitKey(1)

        # Apply Canny edge detection to reduce the number of points passed to Hough Transform
        canny_img = cv2.Canny(dilate_img, 1, 2)
        cv2.imshow('Canny Image', canny_img)
        cv2.waitKey(1)

        # Run Probabilistic Hough Transform algorithm to detect line segments
        line_segments = cv2.HoughLinesP(image=canny_img,
                                        rho=self.hough_rho_res_,
                                        theta=self.hough_theta_res_,
                                        threshold=self.hough_threshold_,
                                        minLineLength=self.hough_min_length_,
                                        maxLineGap=self.hough_max_gap_)

        # Draw detected Hough lines onto the raw image for visualization

        hough_lines_msg = Int32MultiArray()

        if line_segments is not None:
            for seg in line_segments:
                x1, y1, x2, y2 = seg[0]
                cv2.line(self.raw_img, (x1, y1), (x2, y2), (0, 0, 255))

                hough_lines_msg.data.extend(
                    [int(x1), int(y1), int(x2), int(y2)]
                )
        for i in range(0, len(self.lidar_pixels), 2):
            x = self.lidar_pixels[i]
            y = self.lidar_pixels[i+1]
            if 0 <= x < self.raw_img.shape[1] and 0 <= y < self.raw_img.shape[0]:
                cv2.circle(self.raw_img, (x,y), 1, (255,0,0), thickness = 1)

        self.pub_hough_lines_.publish(hough_lines_msg)

        cv2.imshow('Lines Image', self.raw_img)
        cv2.waitKey(1)

    def param_update(self, parameters):
        for p in parameters:
            if p.name == "lidar_roi_above":
                self.lidar_roi_above_ = p.value
            elif p.name == "lidar_roi_below":
                self.lidar_roi_below_ = p.value
            elif p.name == "lidar_roi_width":
                self.lidar_roi_width_ = p.value
            elif p.name == 'blue_thres':
                self.blue_thres_ = p.value
            elif p.name == 'erode_size':
                self.erode_size_ = p.value
            elif p.name == 'dilate_size':
                self.dilate_size_ = p.value
            elif p.name == 'hough_rho_res':
                self.hough_rho_res_ = p.value
            elif p.name == 'hough_theta_res':
                self.hough_theta_res_ = p.value
            elif p.name == 'hough_threshold':
                self.hough_threshold_ = p.value
            elif p.name == 'hough_min_length':
                self.hough_min_length_ = p.value
            elif p.name == 'hough_max_gap':
                self.hough_max_gap_ = p.value

        result = SetParametersResult()
        result.successful = True
        return result


if __name__ == '__main__':
    rclpy.init()
    node_instance = HoughTransformNode()
    rclpy.spin(node_instance)
