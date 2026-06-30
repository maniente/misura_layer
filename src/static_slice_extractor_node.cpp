#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <cv_bridge/cv_bridge.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Transform.h>
#include <opencv2/opencv.hpp>
#include <vector>
#include <limits>
#include <chrono>

class StaticSliceExtractorNode : public rclcpp::Node
{
public:
    StaticSliceExtractorNode() : Node("static_slice_extractor")
    {
        // Declare Parameters
        this->declare_parameter("slice_center_x", 0.03);
        this->declare_parameter("slice_center_y", 0.0);
        this->declare_parameter("slice_center_z", 0.0);
        this->declare_parameter("slice_roll", 0.0);
        this->declare_parameter("slice_pitch", 0.0);
        this->declare_parameter("slice_yaw", 0.0);

        this->declare_parameter("slice_thickness_m", 0.005);
        this->declare_parameter("slice_width_m", 0.035);
        this->declare_parameter("slice_height_m", 0.04);

        rclcpp::QoS qos = rclcpp::SensorDataQoS();

        camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/camera/depth/camera_info", qos,
            std::bind(&StaticSliceExtractorNode::camera_info_callback, this, std::placeholders::_1)
        );

        depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/camera/depth/image_rect_raw", qos,
            std::bind(&StaticSliceExtractorNode::depth_callback, this, std::placeholders::_1)
        );

        roi_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/misura/flattened_roi", 10);
        debug_point_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/debug/static_slice_center", 10);
        debug_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/debug/static_slice_image", 1);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        RCLCPP_INFO(this->get_logger(), "Static Slice Extractor Node started.");
    }

private:
    void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
    {
        fx_ = msg->k[0];
        cx_ = msg->k[2];
        fy_ = msg->k[4];
        cy_ = msg->k[5];
        has_camera_info_ = true;
    }

    void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        if (!has_camera_info_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Waiting for CameraInfo...");
            return;
        }

        auto t_start = std::chrono::high_resolution_clock::now();
        rclcpp::Time t_start_ros = this->now();

        double slice_center_x = this->get_parameter("slice_center_x").as_double();
        double slice_center_y = this->get_parameter("slice_center_y").as_double();
        double slice_center_z = this->get_parameter("slice_center_z").as_double();
        double slice_roll = this->get_parameter("slice_roll").as_double();
        double slice_pitch = this->get_parameter("slice_pitch").as_double();
        double slice_yaw = this->get_parameter("slice_yaw").as_double();

        double slice_thickness_m = this->get_parameter("slice_thickness_m").as_double();
        double slice_width_m = this->get_parameter("slice_width_m").as_double();
        double slice_height_m = this->get_parameter("slice_height_m").as_double();

        geometry_msgs::msg::TransformStamped tf_cam_to_ugello;
        geometry_msgs::msg::TransformStamped tf_ugello_to_cam;
        try {
            // Transform FROM ugello_link TO camera
            tf_ugello_to_cam = tf_buffer_->lookupTransform(
                msg->header.frame_id, "ugello_link", tf2::TimePointZero);
            
            // Transform FROM camera TO ugello_link
            tf_cam_to_ugello = tf_buffer_->lookupTransform(
                "ugello_link", msg->header.frame_id, tf2::TimePointZero);
        } catch (tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                "Waiting for TF between %s and ugello_link: %s", msg->header.frame_id.c_str(), ex.what());
            return;
        }

        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_32FC1);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }

        cv::Mat depth_img = cv_ptr->image;
        if (msg->encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
            depth_img *= 0.001f;
        }

        // Define bounding box limits in slice local frame
        double x_min = -slice_thickness_m / 2.0;
        double x_max = slice_thickness_m / 2.0;
        double y_min = -slice_width_m / 2.0;
        double y_max = slice_width_m / 2.0;
        double z_min = -slice_height_m / 2.0;
        double z_max = slice_height_m / 2.0;

        // Bounding box corners in slice local frame
        std::vector<tf2::Vector3> corners_slice = {
            tf2::Vector3(x_min, y_min, z_min), tf2::Vector3(x_max, y_min, z_min),
            tf2::Vector3(x_min, y_max, z_min), tf2::Vector3(x_max, y_max, z_min),
            tf2::Vector3(x_min, y_min, z_max), tf2::Vector3(x_max, y_min, z_max),
            tf2::Vector3(x_min, y_max, z_max), tf2::Vector3(x_max, y_max, z_max)
        };

        tf2::Transform t_ugello_to_cam_tf2;
        tf2::fromMsg(tf_ugello_to_cam.transform, t_ugello_to_cam_tf2);

        // Transform from slice frame to ugello_link frame
        tf2::Transform t_slice_to_ugello;
        t_slice_to_ugello.setOrigin(tf2::Vector3(slice_center_x, slice_center_y, slice_center_z));
        tf2::Quaternion q;
        q.setRPY(slice_roll, slice_pitch, slice_yaw);
        t_slice_to_ugello.setRotation(q);

        double u_min = std::numeric_limits<double>::max();
        double u_max = -std::numeric_limits<double>::max();
        double v_min = std::numeric_limits<double>::max();
        double v_max = -std::numeric_limits<double>::max();

        // Project corners to image plane
        for (const auto& corner : corners_slice) {
            tf2::Vector3 corner_cam = t_ugello_to_cam_tf2 * (t_slice_to_ugello * corner);
            if (corner_cam.z() > 0.0) {
                double u = (corner_cam.x() * fx_ / corner_cam.z()) + cx_;
                double v = (corner_cam.y() * fy_ / corner_cam.z()) + cy_;
                if (u < u_min) u_min = u;
                if (u > u_max) u_max = u;
                if (v < v_min) v_min = v;
                if (v > v_max) v_max = v;
            }
        }

        std::vector<cv::Point3f> slice_points;
        std::vector<cv::Point> extracted_pixels;

        if (u_min < u_max && v_min < v_max) {
            int u_start = std::max(0, (int)std::floor(u_min));
            int u_end = std::min(depth_img.cols - 1, (int)std::ceil(u_max));
            int v_start = std::max(0, (int)std::floor(v_min));
            int v_end = std::min(depth_img.rows - 1, (int)std::ceil(v_max));

            tf2::Transform t_cam_to_ugello_tf2;
            tf2::fromMsg(tf_cam_to_ugello.transform, t_cam_to_ugello_tf2);

            tf2::Transform t_ugello_to_slice = t_slice_to_ugello.inverse();

            for (int v = v_start; v <= v_end; ++v) {
                for (int u = u_start; u <= u_end; ++u) {
                    float z_val = depth_img.at<float>(v, u);
                    if (z_val <= 0.0f || std::isnan(z_val)) continue;

                    // 3D point in camera frame
                    double X_cam = (u - cx_) * z_val / fx_;
                    double Y_cam = (v - cy_) * z_val / fy_;
                    double Z_cam = z_val;

                    tf2::Vector3 p_cam(X_cam, Y_cam, Z_cam);
                    tf2::Vector3 p_ugello = t_cam_to_ugello_tf2 * p_cam;
                    tf2::Vector3 p_slice = t_ugello_to_slice * p_ugello;

                    if (p_slice.x() >= x_min && p_slice.x() <= x_max &&
                        p_slice.y() >= y_min && p_slice.y() <= y_max &&
                        p_slice.z() >= z_min && p_slice.z() <= z_max) {
                        
                        // Flatten point: cross-section is slice local YZ plane.
                        slice_points.push_back(cv::Point3f(0.0f, p_slice.y(), p_slice.z()));
                        extracted_pixels.push_back(cv::Point(u, v));
                    }
                }
            }
        }

        if (!slice_points.empty()) {
            // Broadcast the transform from ugello_link to layer_target_frame
            geometry_msgs::msg::TransformStamped t_layer;
            t_layer.header.stamp = t_start_ros;
            t_layer.header.frame_id = "ugello_link";
            t_layer.child_frame_id = "layer_target_frame";
            
            t_layer.transform.translation.x = slice_center_x;
            t_layer.transform.translation.y = slice_center_y;
            t_layer.transform.translation.z = slice_center_z;
            
            tf2::Quaternion q_layer;
            q_layer.setRPY(slice_roll, slice_pitch, slice_yaw);
            t_layer.transform.rotation.x = q_layer.x();
            t_layer.transform.rotation.y = q_layer.y();
            t_layer.transform.rotation.z = q_layer.z();
            t_layer.transform.rotation.w = q_layer.w();
            
            tf_broadcaster_->sendTransform(t_layer);

            sensor_msgs::msg::PointCloud2 roi_msg;
            roi_msg.header.frame_id = "layer_target_frame"; // standard name used by other nodes
            roi_msg.header.stamp = t_start_ros;

            sensor_msgs::PointCloud2Modifier modifier(roi_msg);
            modifier.setPointCloud2Fields(3,
                "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                "z", 1, sensor_msgs::msg::PointField::FLOAT32);

            modifier.resize(slice_points.size());

            sensor_msgs::PointCloud2Iterator<float> iter_x(roi_msg, "x");
            sensor_msgs::PointCloud2Iterator<float> iter_y(roi_msg, "y");
            sensor_msgs::PointCloud2Iterator<float> iter_z(roi_msg, "z");

            for (const auto& pt : slice_points) {
                *iter_x = pt.x;
                *iter_y = pt.y;
                *iter_z = pt.z;
                ++iter_x; ++iter_y; ++iter_z;
            }
            roi_pub_->publish(roi_msg);
        }

        // --- DEBUG IMAGE ---
        if (debug_img_pub_->get_subscription_count() > 0) {
            cv::Mat debug_img_8u;
            double min_d, max_d;
            cv::minMaxLoc(depth_img, &min_d, &max_d);
            cv::convertScaleAbs(depth_img, debug_img_8u, 255.0 / (max_d > 0.001 ? max_d : 1.0));
            
            cv::Mat debug_img_bgr;
            cv::cvtColor(debug_img_8u, debug_img_bgr, cv::COLOR_GRAY2BGR);

            // Color extracted pixels green
            for (const auto& pt : extracted_pixels) {
                if (pt.x >= 0 && pt.x < debug_img_bgr.cols && pt.y >= 0 && pt.y < debug_img_bgr.rows) {
                    debug_img_bgr.at<cv::Vec3b>(pt.y, pt.x) = cv::Vec3b(0, 255, 0);
                }
            }

            // Draw center
            tf2::Vector3 center_slice(0.0, 0.0, 0.0);
            tf2::Vector3 center_cam = t_ugello_to_cam_tf2 * (t_slice_to_ugello * center_slice);
            if (center_cam.z() > 0.0) {
                int u_c = std::round((center_cam.x() * fx_ / center_cam.z()) + cx_);
                int v_c = std::round((center_cam.y() * fy_ / center_cam.z()) + cy_);
                cv::circle(debug_img_bgr, cv::Point(u_c, v_c), 5, cv::Scalar(0, 0, 255), -1);
            }

            sensor_msgs::msg::Image::SharedPtr debug_msg = cv_bridge::CvImage(msg->header, "bgr8", debug_img_bgr).toImageMsg();
            debug_img_pub_->publish(*debug_msg);
        }

        // Publish debug point
        geometry_msgs::msg::PointStamped center_msg;
        center_msg.header.stamp = t_start_ros;
        center_msg.header.frame_id = "ugello_link";
        tf2::Vector3 origin_in_ugello = t_slice_to_ugello * tf2::Vector3(0,0,0);
        center_msg.point.x = origin_in_ugello.x();
        center_msg.point.y = origin_in_ugello.y();
        center_msg.point.z = origin_in_ugello.z();
        debug_point_pub_->publish(center_msg);

        auto t_end = std::chrono::high_resolution_clock::now();
        double ms_total = std::chrono::duration<double, std::milli>(t_end - t_start).count();
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[Static Slice Extractor] Extracted %zu points in %.2f ms", slice_points.size(), ms_total);
    }

    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr roi_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr debug_point_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_img_pub_;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    bool has_camera_info_ = false;
    double fx_, fy_, cx_, cy_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<StaticSliceExtractorNode>());
    rclcpp::shutdown();
    return 0;
}
