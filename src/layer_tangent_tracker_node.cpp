#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <chrono>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/ximgproc.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

struct Point2D {
    double u;
    double v;
};

// Fit a 2D line to points[start...end] (inclusive). Returns the fit error.
double fit_line_2d(const std::vector<Point2D>& points, int start, int end, Point2D& dir, Point2D& centroid) {
    int n = end - start + 1;
    if (n < 2) {
        dir = {1.0, 0.0};
        centroid = points[start];
        return 0.0;
    }
    double sum_u = 0.0, sum_v = 0.0;
    for (int i = start; i <= end; ++i) {
        sum_u += points[i].u;
        sum_v += points[i].v;
    }
    centroid.u = sum_u / n;
    centroid.v = sum_v / n;

    double cov_uu = 0.0, cov_uv = 0.0, cov_vv = 0.0;
    for (int i = start; i <= end; ++i) {
        double du = points[i].u - centroid.u;
        double dv = points[i].v - centroid.v;
        cov_uu += du * du;
        cov_uv += du * dv;
        cov_vv += dv * dv;
    }
    cov_uu /= n;
    cov_uv /= n;
    cov_vv /= n;

    double trace = cov_uu + cov_vv;
    double det = cov_uu * cov_vv - cov_uv * cov_uv;
    double gap = std::sqrt(std::max(0.0, trace * trace - 4.0 * det));
    double lambda1 = (trace + gap) / 2.0;
    double lambda2 = (trace - gap) / 2.0;

    if (std::abs(cov_uv) > 1e-9) {
        dir.u = cov_uv;
        dir.v = lambda1 - cov_uu;
        double len = std::sqrt(dir.u * dir.u + dir.v * dir.v);
        if (len > 1e-9) {
            dir.u /= len;
            dir.v /= len;
        } else {
            dir = {1.0, 0.0};
        }
    } else {
        if (cov_uu > cov_vv) {
            dir = {1.0, 0.0};
        } else {
            dir = {0.0, 1.0};
        }
    }

    return n * lambda2;
}

// Fit a 2D circle to points[start...end] (inclusive). Returns the fit error.
double fit_circle_2d(const std::vector<Point2D>& points, int start, int end, Point2D& center, double& radius) {
    int n = end - start + 1;
    if (n < 3) {
        center = points[start];
        radius = 0.0;
        return 1e9;
    }

    cv::Mat A(n, 3, CV_64FC1);
    cv::Mat B(n, 1, CV_64FC1);

    for (int i = start; i <= end; ++i) {
        int idx = i - start;
        double u = points[i].u;
        double v = points[i].v;
        A.at<double>(idx, 0) = u;
        A.at<double>(idx, 1) = v;
        A.at<double>(idx, 2) = 1.0;
        B.at<double>(idx, 0) = u * u + v * v;
    }

    cv::Mat X;
    bool solved = cv::solve(A, B, X, cv::DECOMP_SVD);
    if (!solved) {
        center = points[start];
        radius = 0.0;
        return 1e9;
    }

    double x1 = X.at<double>(0, 0);
    double x2 = X.at<double>(1, 0);
    double x3 = X.at<double>(2, 0);

    center.u = x1 / 2.0;
    center.v = x2 / 2.0;
    double rad_sq = x3 + center.u * center.u + center.v * center.v;
    if (rad_sq <= 0.0) {
        center = points[start];
        radius = 0.0;
        return 1e9;
    }
    radius = std::sqrt(rad_sq);

    if (radius < 0.005 || radius > 5.0) {
        return 1e9;
    }

    double sum_err = 0.0;
    for (int i = start; i <= end; ++i) {
        double du = points[i].u - center.u;
        double dv = points[i].v - center.v;
        double dist = std::sqrt(du * du + dv * dv);
        double diff = dist - radius;
        sum_err += diff * diff;
    }

    return sum_err;
}

class LayerTangentTrackerNode : public rclcpp::Node
{
public:
    LayerTangentTrackerNode() : Node("layer_tangent_tracker")
    {
        // 1. Declare Parameters
        
        this->declare_parameter("target_distance_m", 0.03);
        this->declare_parameter("min_path_length_m", 0.08);
        this->declare_parameter("depth_tolerance_m", 0.003);
        this->declare_parameter("use_asymmetric_tolerance", false);
        this->declare_parameter("depth_tolerance_low_m", 0.004);
        this->declare_parameter("depth_tolerance_up_m", 0.003);
        this->declare_parameter("use_morphology", false);
        this->declare_parameter("morphology_kernel_size", 3);
        
        // Seed Point search parameters
        this->declare_parameter("nozzle_radius_m", 0.012);
        this->declare_parameter("seed_search_margin_m", 0.002);
        this->declare_parameter("num_search_rings", 3);
        this->declare_parameter("search_ring_step_m", 0.001);
        this->declare_parameter("search_half_y", 1); // 1 = top half (y<0), -1 = bottom half (y>0), 0 = full circle
        this->declare_parameter("fixed_seed_angle_deg",-1.0);
        this->declare_parameter("seed_max_depth_offset_m", 0.01); // 2cm deeper than nozzle (under)
        this->declare_parameter("seed_min_depth_offset_m", 0.02); // 2cm closer than nozzle (upper)

        // Slice extraction parameters
        this->declare_parameter("slice_thickness_m", 0.005);
        this->declare_parameter("slice_width_m", 0.035);
        this->declare_parameter("slice_height_m", 0.04);

        // 2. Setup Subscriptions & Publishers
        rclcpp::QoS qos = rclcpp::SensorDataQoS();
        
        camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            "/camera/camera/depth/camera_info", qos,
            std::bind(&LayerTangentTrackerNode::camera_info_callback, this, std::placeholders::_1)
        );

        depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/camera/depth/image_rect_raw", qos,
            std::bind(&LayerTangentTrackerNode::depth_callback, this, std::placeholders::_1)
        );

        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/printer/layer_target_pose", 10);
        nozzle_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/printer/nozzle_point", 10);
        centerline_pub_ = this->create_publisher<nav_msgs::msg::Path>("/printer/centerline", 10);
        approx_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/printer/approximated_path", 10);
        
        real_nozzle_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/debug/real_nozzle_center", 10);
        search_area_pub_ = this->create_publisher<nav_msgs::msg::Path>("/debug/search_area", 10);
        
        debug_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>("/debug/tracking_image", 1);
        
        roi_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/misura/flattened_roi", 10);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        RCLCPP_INFO(this->get_logger(), "Layer Tangent Tracker Node started with Unified Slice Extraction.");
    }

private:
    void depth_callback(const sensor_msgs::msg::Image::SharedPtr msg)
    {
        if (!has_camera_info_) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Waiting for CameraInfo...");
            return;
        }

        auto t_start = std::chrono::high_resolution_clock::now();
        rclcpp::Time t_start_ros = this->now();

        callback_count_++;

        // RAII helper to reset memory on early returns (e.g. tracking failure)
        struct RAII_Cleanup {
            bool& success;
            bool& has_last_t;
            bool& has_last_s;
            RAII_Cleanup(bool& s, bool& ht, bool& hs) : success(s), has_last_t(ht), has_last_s(hs) {}
            ~RAII_Cleanup() {
                if (!success) {
                    has_last_t = false;
                    has_last_s = false;
                }
            }
        };
        bool tracking_success = false;
        RAII_Cleanup cleanup(tracking_success, has_last_tangent_, has_last_seed_angle_);

        // Retrieve dynamic parameters
        double fx = fx_;
        double fy = fy_;
        double cx = cx_;
        double cy = cy_;
        double target_distance_m = this->get_parameter("target_distance_m").as_double();
        double min_path_length_m = this->get_parameter("min_path_length_m").as_double();
        double depth_tolerance_m = this->get_parameter("depth_tolerance_m").as_double();
        bool use_asymmetric_tolerance = this->get_parameter("use_asymmetric_tolerance").as_bool();
        double depth_tolerance_low_m = this->get_parameter("depth_tolerance_low_m").as_double();
        double depth_tolerance_up_m = this->get_parameter("depth_tolerance_up_m").as_double();
        bool use_morphology = this->get_parameter("use_morphology").as_bool();
        int morphology_kernel_size = this->get_parameter("morphology_kernel_size").as_int();

        if (!has_nozzle_tf_) {
            try {
                geometry_msgs::msg::TransformStamped transformStamped = tf_buffer_->lookupTransform(
                    msg->header.frame_id, "ugello_link", tf2::TimePointZero);
                nozzle_x_ = transformStamped.transform.translation.x;
                nozzle_y_ = transformStamped.transform.translation.y;
                nozzle_z_ = transformStamped.transform.translation.z;
                has_nozzle_tf_ = true;
            } catch (tf2::TransformException & ex) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                    "Waiting for TF from %s to ugello_link...", msg->header.frame_id.c_str());
                return;
            }
        }
        
        double nozzle_x = nozzle_x_;
        double nozzle_y = nozzle_y_;
        double nozzle_z = nozzle_z_;
        
        double nozzle_radius_m = this->get_parameter("nozzle_radius_m").as_double();
        double seed_search_margin_m = this->get_parameter("seed_search_margin_m").as_double();
        int num_search_rings = this->get_parameter("num_search_rings").as_int();
        double search_ring_step_m = this->get_parameter("search_ring_step_m").as_double();
        int search_half_y = this->get_parameter("search_half_y").as_int();
        double fixed_seed_angle_deg = this->get_parameter("fixed_seed_angle_deg").as_double();
        double seed_max_depth_offset_m = this->get_parameter("seed_max_depth_offset_m").as_double();
        double seed_min_depth_offset_m = this->get_parameter("seed_min_depth_offset_m").as_double();

        double slice_thickness_m = this->get_parameter("slice_thickness_m").as_double();
        double slice_width_m = this->get_parameter("slice_width_m").as_double();
        double slice_height_m = this->get_parameter("slice_height_m").as_double();

        cv_bridge::CvImagePtr cv_ptr;
        try {
            // Use toCvCopy because we might modify the image in-place to scale units
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::TYPE_32FC1);
        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
            return;
        }

        cv::Mat depth_img = cv_ptr->image;
        
        // REP-118 Standard: 16UC1 is in millimeters, 32FC1 is in meters.
        // If the original image was 16UC1, convert the float values from mm to m.
        if (msg->encoding == sensor_msgs::image_encodings::TYPE_16UC1) {
            depth_img *= 0.001f;
        }

        auto t_bridge = std::chrono::high_resolution_clock::now();

        // ==============================================================================
        // Step 1: Seed Point Projection & Refinement (3D to 2D)
        // ==============================================================================
        if (nozzle_z <= 0) {
            early_return_step1_++;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Invalid nozzle_z depth: nozzle_z = %.4f", nozzle_z);
            check_print_diagnostics();
            return;
        }

        int u_n = std::round((nozzle_x * fx / nozzle_z) + cx);
        int v_n = std::round((nozzle_y * fy / nozzle_z) + cy);

        if (u_n < 0 || u_n >= depth_img.cols || v_n < 0 || v_n >= depth_img.rows) {
            early_return_step1_++;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Projected nozzle out of image bounds: nozzle = (%d, %d), img = %dx%d, nozzle_3d = (%.3f, %.3f, %.3f)", 
                u_n, v_n, depth_img.cols, depth_img.rows, nozzle_x, nozzle_y, nozzle_z);
            check_print_diagnostics();
            return;
        }

        
        // Publish search area for debugging
        nav_msgs::msg::Path search_area_msg;
        search_area_msg.header = msg->header;

        double r_in = nozzle_radius_m;
        double r_out = nozzle_radius_m + seed_search_margin_m;
        double start_angle = 0.0;
        double end_angle = 2.0 * M_PI;

        if (search_half_y == 1) { // top half (negative y)
            start_angle = M_PI;
            end_angle = 2.0 * M_PI;
        } else if (search_half_y == -1) { // bottom half (positive y)
            start_angle = 0.0;
            end_angle = M_PI;
        }

        int num_pts = 30;
        for (int i = 0; i <= num_pts; ++i) {
            double theta = start_angle + (end_angle - start_angle) * (double)i / num_pts;
            geometry_msgs::msg::PoseStamped p;
            p.header = msg->header;
            p.pose.position.x = nozzle_x + r_in * std::cos(theta);
            p.pose.position.y = nozzle_y + r_in * std::sin(theta);
            p.pose.position.z = nozzle_z;
            p.pose.orientation.w = 1.0;
            search_area_msg.poses.push_back(p);
        }
        for (int i = num_pts; i >= 0; --i) {
            double theta = start_angle + (end_angle - start_angle) * (double)i / num_pts;
            geometry_msgs::msg::PoseStamped p;
            p.header = msg->header;
            p.pose.position.x = nozzle_x + r_out * std::cos(theta);
            p.pose.position.y = nozzle_y + r_out * std::sin(theta);
            p.pose.position.z = nozzle_z;
            p.pose.orientation.w = 1.0;
            search_area_msg.poses.push_back(p);
        }
        if (!search_area_msg.poses.empty()) {
            search_area_msg.poses.push_back(search_area_msg.poses.front());
        }
        search_area_pub_->publish(search_area_msg);


        cv::Point seed_point(u_n, v_n);
         
        int r_inner_px = std::round((nozzle_radius_m * fx) / nozzle_z);
        int r_outer_px = std::round(((nozzle_radius_m + (num_search_rings - 1) * search_ring_step_m) * fx) / nozzle_z);
        
        if (fixed_seed_angle_deg >= 0.0) {
            double theta = fixed_seed_angle_deg * M_PI / 180.0;
            double r_mid_px = (r_inner_px + r_outer_px) / 2.0;
            int u = std::round(u_n + r_mid_px * std::cos(theta));
            int v = std::round(v_n + r_mid_px * std::sin(theta));
            
            if (u >= 0 && u < depth_img.cols && v >= 0 && v < depth_img.rows) {
                seed_point = cv::Point(u, v);
            } else {
                early_return_step2_++;
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "Fixed seed angle (%.1f deg) falls outside image bounds: projected = (%d, %d)", 
                    fixed_seed_angle_deg, u, v);
                check_print_diagnostics();
                return;
            }
        } else {
            float max_valid_depth = nozzle_z + seed_max_depth_offset_m;
            float min_valid_depth = nozzle_z - seed_min_depth_offset_m;
            
            // Proposal 1: 1D Angular Profile Analysis (Strict Search Range constraint with N discrete rings)
            std::vector<double> profile(360, -1.0);
            std::vector<bool> valid(360, false);
            int num_valid = 0;
            
            int count_total = 0;
            int count_out_of_bounds = 0;
            int count_nan_or_zero = 0;
            int count_out_of_range = 0;

            for (int theta = 0; theta < 360; ++theta) {
                double theta_rad = theta * M_PI / 180.0;
                double sum_d = 0.0;
                int count_d = 0;
                
                for (int j = 0; j < num_search_rings; ++j) {
                    double r_m = nozzle_radius_m + j * search_ring_step_m;
                    int r_px = std::round((r_m * fx) / nozzle_z);
                    int u = std::round(u_n + r_px * std::cos(theta_rad));
                    int v = std::round(v_n + r_px * std::sin(theta_rad));
                    count_total++;
                    if (u >= 0 && u < depth_img.cols && v >= 0 && v < depth_img.rows) {
                        float d = depth_img.at<float>(v, u);
                        if (d <= 0.0f || std::isnan(d)) {
                            count_nan_or_zero++;
                            continue;
                        }
                        // Strictly enforce search range. Pixels outside the range are NOT used.
                        if (d < min_valid_depth || d > max_valid_depth) {
                            count_out_of_range++;
                            continue;
                        }
                        sum_d += d;
                        count_d++;
                    } else {
                        count_out_of_bounds++;
                    }
                }
                
                if (count_d > 0) {
                    profile[theta] = sum_d / count_d;
                    valid[theta] = true;
                    num_valid++;
                }
            }
            
            if (num_valid == 0) {
                early_return_step2_++;
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "1D Angular Profile: No valid depth pixels found. Checked %d points: out-of-bounds=%d, NaN/zero=%d, out-of-range [%.3f, %.3f]=%d",
                    count_total, count_out_of_bounds, count_nan_or_zero, min_valid_depth, max_valid_depth, count_out_of_range);
                check_print_diagnostics();
                return;
            }
            
            // Smooth the 1D profile using moving average, only averaging valid angles
            std::vector<double> smoothed_profile(360, -1.0);
            std::vector<bool> smoothed_valid(360, false);
            int W = 5; // window size in degrees
            int half_W = W / 2;
            for (int i = 0; i < 360; ++i) {
                double sum = 0.0;
                int count = 0;
                for (int dw = -half_W; dw <= half_W; ++dw) {
                    int idx = (i + dw + 360) % 360;
                    if (valid[idx]) {
                        sum += profile[idx];
                        count++;
                    }
                }
                if (count > 0) {
                    smoothed_profile[i] = sum / count;
                    smoothed_valid[i] = true;
                }
            }
            
            // Determine allowed search sector
            bool use_guided_seed = false;
            int prev_deg = 0;
            if (has_last_seed_angle_ && (this->now() - last_tangent_time_).seconds() < 0.5) {
                use_guided_seed = true;
                prev_deg = std::round(last_seed_angle_ * 180.0 / M_PI);
                prev_deg = (prev_deg % 360 + 360) % 360;
            }
            
            int best_theta = -1;
            double min_val = std::numeric_limits<double>::max();
            
            auto is_angle_allowed = [&](int theta) {
                if (use_guided_seed) {
                    int diff = std::abs(theta - prev_deg);
                    if (diff > 180) diff = 360 - diff;
                    return diff <= 10; // 20 degree total window (matching user modification)
                } else {
                    if (search_half_y == 1) { // top half (negative y)
                        return theta >= 180 && theta <= 359;
                    } else if (search_half_y == -1) { // bottom half (positive y)
                        return theta >= 0 && theta <= 180;
                    } else { // full circle
                        return true;
                    }
                }
            };
            
            int count_allowed = 0;
            int count_allowed_valid = 0;

            for (int theta = 0; theta < 360; ++theta) {
                if (is_angle_allowed(theta)) {
                    count_allowed++;
                    if (smoothed_valid[theta] && valid[theta]) {
                        count_allowed_valid++;
                        if (smoothed_profile[theta] < min_val) {
                            min_val = smoothed_profile[theta];
                            best_theta = theta;
                        }
                    }
                }
            }
            
            if (best_theta == -1) {
                early_return_step2_++;
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "1D Angular Profile: Failed to find valid seed valley. Guided: %d, prev_deg: %d. Allowed sectors: %d, Valid in sector: %d (out of 360)",
                    use_guided_seed ? 1 : 0, prev_deg, count_allowed, count_allowed_valid);
                check_print_diagnostics();
                return;
            }
            
            // Find the exact pixel along the best angle's ray that is closest/highest (min depth) within valid range
            double best_theta_rad = best_theta * M_PI / 180.0;
            float min_d_ray = std::numeric_limits<float>::max();
            cv::Point best_pt_ray(0, 0);
            bool found_valid_pt = false;
            
            for (int j = 0; j < num_search_rings; ++j) {
                double r_m = nozzle_radius_m + j * search_ring_step_m;
                int r_px = std::round((r_m * fx) / nozzle_z);
                int u = std::round(u_n + r_px * std::cos(best_theta_rad));
                int v = std::round(v_n + r_px * std::sin(best_theta_rad));
                if (u >= 0 && u < depth_img.cols && v >= 0 && v < depth_img.rows) {
                    float d = depth_img.at<float>(v, u);
                    if (d > 0.0f && !std::isnan(d) && d >= min_valid_depth && d <= max_valid_depth) {
                        if (d < min_d_ray) {
                            min_d_ray = d;
                            best_pt_ray = cv::Point(u, v);
                            found_valid_pt = true;
                        }
                    }
                }
            }
            
            if (!found_valid_pt) {
                early_return_step2_++;
                std::string ray_depths_str = "";
                for (int j = 0; j < num_search_rings; ++j) {
                    double r_m = nozzle_radius_m + j * search_ring_step_m;
                    int r_px = std::round((r_m * fx) / nozzle_z);
                    int u = std::round(u_n + r_px * std::cos(best_theta_rad));
                    int v = std::round(v_n + r_px * std::sin(best_theta_rad));
                    if (u >= 0 && u < depth_img.cols && v >= 0 && v < depth_img.rows) {
                        float d = depth_img.at<float>(v, u);
                        ray_depths_str += std::to_string(d) + " ";
                    } else {
                        ray_depths_str += "OOB ";
                    }
                }
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "1D Angular Profile: Selected best ray (%d deg) has no valid point. Depth range [%.3f, %.3f], values: %s",
                    best_theta, min_valid_depth, max_valid_depth, ray_depths_str.c_str());
                check_print_diagnostics();
                return;
            }
            
            seed_point = best_pt_ray;
            
            // Save seed state
            last_seed_angle_ = best_theta_rad;
            has_last_seed_angle_ = true;
            last_tangent_time_ = this->now();
        }


        auto t_step1 = std::chrono::high_resolution_clock::now();

        // ==============================================================================
        // Step 2: ROI Cropping & Layer Segmentation (Flood Fill)
        // ==============================================================================
        int roi_radius = 100; // ~200x200 box to see more of the layer
        int roi_x = std::max(0, seed_point.x - roi_radius);
        int roi_y = std::max(0, seed_point.y - roi_radius);
        int roi_w = std::min(depth_img.cols - roi_x, 2 * roi_radius + 1);
        int roi_h = std::min(depth_img.rows - roi_y, 2 * roi_radius + 1);
        
        cv::Rect roi(roi_x, roi_y, roi_w, roi_h);
        cv::Mat depth_roi = depth_img(roi);
        cv::Point seed_roi(seed_point.x - roi_x, seed_point.y - roi_y);

        // mask size needs to be +2 for floodfill
        cv::Mat mask = cv::Mat::zeros(roi_h + 2, roi_w + 2, CV_8UC1);
        int flags = 4 | (255 << 8) | cv::FLOODFILL_MASK_ONLY | cv::FLOODFILL_FIXED_RANGE;
        
        double lo_diff = use_asymmetric_tolerance ? depth_tolerance_low_m : depth_tolerance_m;
        double up_diff = use_asymmetric_tolerance ? depth_tolerance_up_m : depth_tolerance_m;

        cv::floodFill(depth_roi, mask, seed_roi, cv::Scalar(255), 0, 
                      cv::Scalar(lo_diff), cv::Scalar(up_diff), flags);

        // Crop mask to actual ROI size
        cv::Mat mask_roi = mask(cv::Rect(1, 1, roi_w, roi_h));

        if (use_morphology && morphology_kernel_size > 0) {
            cv::Mat element = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(morphology_kernel_size, morphology_kernel_size));
            cv::morphologyEx(mask_roi, mask_roi, cv::MORPH_OPEN, element);
        }

        auto t_step2 = std::chrono::high_resolution_clock::now();

        // ==============================================================================
        // Step 3: Skeletonization & BFS Longest Path
        // ==============================================================================
        cv::Mat skeleton_img;
        cv::ximgproc::thinning(mask_roi, skeleton_img, cv::ximgproc::THINNING_ZHANGSUEN);

        // Find skeleton pixel closest to seed_roi
        std::vector<cv::Point> skel_pts;
        cv::findNonZero(skeleton_img, skel_pts);

        int mask_count = cv::countNonZero(mask_roi);
        if (skel_pts.empty()) {
            early_return_step3_++;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Skeletonization yielded no points. Mask ROI count: %d, Size: %dx%d",
                mask_count, mask_roi.cols, mask_roi.rows);
            check_print_diagnostics();
            return;
        }

        cv::Point start_skel_pt = skel_pts[0];
        float min_dist_sq = std::numeric_limits<float>::max();
        for (const auto& pt : skel_pts) {
            float dist_sq = (pt.x - seed_roi.x)*(pt.x - seed_roi.x) + (pt.y - seed_roi.y)*(pt.y - seed_roi.y);
            if (dist_sq < min_dist_sq) {
                min_dist_sq = dist_sq;
                start_skel_pt = pt;
            }
        }

        // BFS to find longest path and avoid spurs
        int cols = skeleton_img.cols;
        int total_pixels = skeleton_img.rows * cols;
        std::vector<int> distance(total_pixels, -1);
        std::vector<int> parent(total_pixels, -1);
        std::queue<int> bfs_queue;
        
        int start_idx = start_skel_pt.y * cols + start_skel_pt.x;
        
        bfs_queue.push(start_idx);
        distance[start_idx] = 0;
        
        int farthest_node = start_idx;
        int max_dist = 0;
        
        while (!bfs_queue.empty()) {
            int curr_idx = bfs_queue.front();
            bfs_queue.pop();
            
            int cx_pt = curr_idx % cols;
            int cy_pt = curr_idx / cols;
            
            // 8-connected neighbors
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    if (dx == 0 && dy == 0) continue;
                    int nx = cx_pt + dx;
                    int ny = cy_pt + dy;
                    if (nx >= 0 && nx < skeleton_img.cols && ny >= 0 && ny < skeleton_img.rows) {
                        if (skeleton_img.at<uchar>(ny, nx) > 0) {
                            int n_idx = ny * cols + nx;
                            if (distance[n_idx] == -1) { // not visited
                                distance[n_idx] = distance[curr_idx] + 1;
                                parent[n_idx] = curr_idx;
                                bfs_queue.push(n_idx);
                                
                                if (distance[n_idx] > max_dist) {
                                    max_dist = distance[n_idx];
                                    farthest_node = n_idx;
                                }
                            }
                        }
                    }
                }
            }
        }
        
        // Backtrace from farthest_node to start_idx
        std::vector<cv::Point> ordered_skel;
        int curr = farthest_node;
        while (curr != -1) {
            ordered_skel.push_back(cv::Point(curr % cols, curr / cols));
            curr = parent[curr];
        }
        std::reverse(ordered_skel.begin(), ordered_skel.end());

        // Convert to 3D points
        std::vector<cv::Point3f> centerline_pts;
        
        // Reconstruct the 3D seed point
        cv::Point3f seed_pt_3d(0.0f, 0.0f, 0.0f);
        float seed_z = depth_img.at<float>(seed_point.y, seed_point.x);
        if (seed_z > 0.0f && !std::isnan(seed_z)) {
            seed_pt_3d = cv::Point3f(
                (seed_point.x - cx) * seed_z / fx,
                (seed_point.y - cy) * seed_z / fy,
                seed_z
            );
        }

        for (const auto& pt : ordered_skel) {
            cv::Point pt_global(pt.x + roi_x, pt.y + roi_y);
            float z = depth_img.at<float>(pt_global.y, pt_global.x);
            if (z > 0.0f && !std::isnan(z)) {
                cv::Point3f p3d(
                    (pt_global.x - cx) * z / fx,
                    (pt_global.y - cy) * z / fy,
                    z
                );
                centerline_pts.push_back(p3d);
            }
        }

        auto t_step3 = std::chrono::high_resolution_clock::now();

        if (centerline_pts.size() < 3) {
            early_return_step4_++;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                "Skeleton extraction failed to produce enough 3D points. ordered_skel size: %zu, centerline_pts size: %zu",
                ordered_skel.size(), centerline_pts.size());
            check_print_diagnostics();
            return;
        }

        // Publish the actual 3D refined nozzle point for debugging
        geometry_msgs::msg::PointStamped nozzle_msg;
        nozzle_msg.header = msg->header;
        nozzle_msg.point.x = seed_pt_3d.x;
        nozzle_msg.point.y = seed_pt_3d.y;
        nozzle_msg.point.z = seed_pt_3d.z;
        nozzle_pub_->publish(nozzle_msg);


        // ==============================================================================
        // Step 4: True Arc Length & Target Point Evaluation
        // ==============================================================================
        cv::Point3f nozzle_pt(nozzle_x, nozzle_y, nozzle_z);
        float dist_nozzle_to_start = (seed_z > 0.0f && !std::isnan(seed_z)) ? std::abs(seed_pt_3d.y - nozzle_y) : cv::norm(centerline_pts.front() - nozzle_pt);

        std::vector<float> path_lengths(centerline_pts.size(), 0.0f);
        path_lengths[0] = dist_nozzle_to_start;
        for (size_t i = 1; i < centerline_pts.size(); ++i) {
            path_lengths[i] = path_lengths[i-1] + cv::norm(centerline_pts[i] - centerline_pts[i-1]);
        }

        double required_len = std::max(min_path_length_m, target_distance_m);
        if (path_lengths.back() < required_len) {
            early_return_step5_++;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                "Centerline length (%.3f m) is less than required minimum length (%.3f m).", path_lengths.back(), required_len);
            check_print_diagnostics();
            return;
        }

        cv::Point3f target_pt;
        int target_idx = -1;

        if (target_distance_m < dist_nozzle_to_start) {
            // Target is on the segment between nozzle and the first skeleton point
            float ratio = (dist_nozzle_to_start > 0.0f) ? (float)target_distance_m / dist_nozzle_to_start : 0.0f;
            target_pt = nozzle_pt + (centerline_pts.front() - nozzle_pt) * ratio;
            target_idx = 0;
        } else {
            for (size_t i = 0; i < centerline_pts.size() - 1; ++i) {
                if (path_lengths[i] <= target_distance_m && path_lengths[i+1] >= target_distance_m) {
                    target_idx = i;
                    break;
                }
            }

            if (target_idx != -1) {
                float segment_len = path_lengths[target_idx+1] - path_lengths[target_idx];
                float ratio = (segment_len > 0) ? (target_distance_m - path_lengths[target_idx]) / segment_len : 0.0f;
                target_pt = centerline_pts[target_idx] + (centerline_pts[target_idx+1] - centerline_pts[target_idx]) * ratio;
            } else {
                target_pt = centerline_pts.back();
                target_idx = centerline_pts.size() - 2;
            }
        }

        int window_pts_half = 15; // Larger window (~31 points, i.e., 3cm total path) to resist local roughness
        std::vector<cv::Point3f> win_pts;
        bool target_on_nozzle_seg = (target_distance_m < dist_nozzle_to_start);

        if (target_on_nozzle_seg) {
            win_pts.push_back(nozzle_pt);
        }

        int start_w = std::max(0, target_idx - window_pts_half);
        int end_w = std::min((int)centerline_pts.size() - 1, target_idx + window_pts_half);
        int target_local_idx = target_on_nozzle_seg ? 0 : (target_idx - start_w);

        for (int i = start_w; i <= end_w; ++i) {
            win_pts.push_back(centerline_pts[i]);
        }

        cv::Point3f target_tangent;
        std::vector<cv::Point3f> approx_centerline_pts = centerline_pts;

        if (win_pts.size() >= 5) {
            // 1. Fit Plane to the 3D window points using SVD
            cv::Point3d centroid3d(0.0, 0.0, 0.0);
            for (const auto& p : win_pts) {
                centroid3d.x += p.x;
                centroid3d.y += p.y;
                centroid3d.z += p.z;
            }
            centroid3d.x /= win_pts.size();
            centroid3d.y /= win_pts.size();
            centroid3d.z /= win_pts.size();

            cv::Mat cov = cv::Mat::zeros(3, 3, CV_64FC1);
            for (const auto& p : win_pts) {
                double dx = p.x - centroid3d.x;
                double dy = p.y - centroid3d.y;
                double dz = p.z - centroid3d.z;
                cov.at<double>(0, 0) += dx * dx;
                cov.at<double>(0, 1) += dx * dy;
                cov.at<double>(0, 2) += dx * dz;
                cov.at<double>(1, 0) += dy * dx;
                cov.at<double>(1, 1) += dy * dy;
                cov.at<double>(1, 2) += dy * dz;
                cov.at<double>(2, 0) += dz * dx;
                cov.at<double>(2, 1) += dz * dy;
                cov.at<double>(2, 2) += dz * dz;
            }
            cov /= win_pts.size();

            cv::Mat W, U, Vt;
            cv::SVD::compute(cov, W, U, Vt);
            cv::Point3d normal(Vt.at<double>(2, 0), Vt.at<double>(2, 1), Vt.at<double>(2, 2));
            double n_len = cv::norm(normal);
            if (n_len > 1e-9) {
                normal.x /= n_len;
                normal.y /= n_len;
                normal.z /= n_len;
            } else {
                normal = cv::Point3d(0.0, 0.0, 1.0);
            }

            // 2. Project 3D points onto a 2D plane coordinate system
            cv::Point3d u_axis;
            if (std::abs(normal.z) < 0.9) {
                u_axis = cv::Point3d(normal.y, -normal.x, 0.0);
            } else {
                u_axis = cv::Point3d(0.0, normal.z, -normal.y);
            }
            double u_len = cv::norm(u_axis);
            u_axis.x /= u_len;
            u_axis.y /= u_len;
            u_axis.z /= u_len;

            cv::Point3d v_axis(
                normal.y * u_axis.z - normal.z * u_axis.y,
                normal.z * u_axis.x - normal.x * u_axis.z,
                normal.x * u_axis.y - normal.y * u_axis.x
            );

            std::vector<Point2D> pts_2d(win_pts.size());
            for (size_t i = 0; i < win_pts.size(); ++i) {
                double dx = win_pts[i].x - centroid3d.x;
                double dy = win_pts[i].y - centroid3d.y;
                double dz = win_pts[i].z - centroid3d.z;
                pts_2d[i].u = dx * u_axis.x + dy * u_axis.y + dz * u_axis.z;
                pts_2d[i].v = dx * v_axis.x + dy * v_axis.y + dz * v_axis.z;
            }

            // 3. Segment the window into Lines and Arcs and find the best fit configuration
            int M = pts_2d.size();
            const double SPLIT_PENALTY = 1.0e-5;  // Penalty in m^2 to prefer single models unless split is clearly better
            const double CIRCLE_PENALTY = 5.0e-7; // Penalty in m^2 for using circle (higher complexity) over line

            // Fit single models
            Point2D single_line_dir, single_line_centroid;
            double err_single_line = fit_line_2d(pts_2d, 0, M - 1, single_line_dir, single_line_centroid);

            Point2D single_circle_center;
            double single_circle_radius = 0.0;
            double err_single_circle = fit_circle_2d(pts_2d, 0, M - 1, single_circle_center, single_circle_radius) + CIRCLE_PENALTY;

            double min_total_err = std::min(err_single_line, err_single_circle);
            std::string best_config = (err_single_line <= err_single_circle) ? "L" : "A";
            int best_split = -1;

            // Search over all split indices S
            for (int S = 4; S <= M - 5; ++S) {
                Point2D l1_dir, l1_centroid, l2_dir, l2_centroid;
                Point2D c1_center, c2_center;
                double r1 = 0.0, r2 = 0.0;

                double e_L1 = fit_line_2d(pts_2d, 0, S, l1_dir, l1_centroid);
                double e_A1 = fit_circle_2d(pts_2d, 0, S, c1_center, r1) + CIRCLE_PENALTY;

                double e_L2 = fit_line_2d(pts_2d, S, M - 1, l2_dir, l2_centroid);
                double e_A2 = fit_circle_2d(pts_2d, S, M - 1, c2_center, r2) + CIRCLE_PENALTY;

                // LL (Line-Line)
                double err_LL = e_L1 + e_L2 + SPLIT_PENALTY;
                if (err_LL < min_total_err) {
                    min_total_err = err_LL;
                    best_config = "LL";
                    best_split = S;
                }

                // LA (Line-Arc)
                double err_LA = e_L1 + e_A2 + SPLIT_PENALTY;
                if (err_LA < min_total_err) {
                    min_total_err = err_LA;
                    best_config = "LA";
                    best_split = S;
                }

                // AL (Arc-Line)
                double err_AL = e_A1 + e_L2 + SPLIT_PENALTY;
                if (err_AL < min_total_err) {
                    min_total_err = err_AL;
                    best_config = "AL";
                    best_split = S;
                }

                // AA (Arc-Arc)
                double err_AA = e_A1 + e_A2 + SPLIT_PENALTY;
                if (err_AA < min_total_err) {
                    min_total_err = err_AA;
                    best_config = "AA";
                    best_split = S;
                }
            }

            // 4. Calculate the 2D tangent direction based on the best fitting model at target_local_idx
            Point2D tangent_2d = {0.0, 0.0};

            if (best_config == "L") {
                tangent_2d = single_line_dir;
            } else if (best_config == "A") {
                double u_t = pts_2d[target_local_idx].u;
                double v_t = pts_2d[target_local_idx].v;
                double du = u_t - single_circle_center.u;
                double dv = v_t - single_circle_center.v;
                tangent_2d = {-dv, du};
                double len = std::sqrt(tangent_2d.u * tangent_2d.u + tangent_2d.v * tangent_2d.v);
                if (len > 1e-9) {
                    tangent_2d.u /= len;
                    tangent_2d.v /= len;
                } else {
                    tangent_2d = {1.0, 0.0};
                }
            } else {
                bool is_part1 = (target_local_idx <= best_split);
                char model_char = is_part1 ? best_config[0] : best_config[1];
                int start_idx = is_part1 ? 0 : best_split;
                int end_idx = is_part1 ? best_split : M - 1;

                if (model_char == 'L') {
                    Point2D l_dir, l_centroid;
                    fit_line_2d(pts_2d, start_idx, end_idx, l_dir, l_centroid);
                    tangent_2d = l_dir;
                } else {
                    Point2D c_center;
                    double r = 0.0;
                    fit_circle_2d(pts_2d, start_idx, end_idx, c_center, r);
                    double u_t = pts_2d[target_local_idx].u;
                    double v_t = pts_2d[target_local_idx].v;
                    double du = u_t - c_center.u;
                    double dv = v_t - c_center.v;
                    tangent_2d = {-dv, du};
                    double len = std::sqrt(tangent_2d.u * tangent_2d.u + tangent_2d.v * tangent_2d.v);
                    if (len > 1e-9) {
                        tangent_2d.u /= len;
                        tangent_2d.v /= len;
                    } else {
                        tangent_2d = {1.0, 0.0};
                    }
                }
            }

            // 5. Ensure the tangent points forward along the path direction
            double path_du = pts_2d.back().u - pts_2d.front().u;
            double path_dv = pts_2d.back().v - pts_2d.front().v;
            if (tangent_2d.u * path_du + tangent_2d.v * path_dv < 0) {
                tangent_2d.u = -tangent_2d.u;
                tangent_2d.v = -tangent_2d.v;
            }

            // 6. Transform the 2D tangent direction back to 3D camera frame
            target_tangent = cv::Point3f(
                tangent_2d.u * u_axis.x + tangent_2d.v * v_axis.x,
                tangent_2d.u * u_axis.y + tangent_2d.v * v_axis.y,
                tangent_2d.u * u_axis.z + tangent_2d.v * v_axis.z
            );

            // 7. Generate approximated path points for the window
            for (int i = 0; i < M; ++i) {
                char m_char;
                Point2D m_line_dir, m_line_centroid, m_circle_center;
                double m_circle_radius = 0.0;

                if (best_config == "L") {
                    m_char = 'L';
                    m_line_dir = single_line_dir;
                    m_line_centroid = single_line_centroid;
                } else if (best_config == "A") {
                    m_char = 'A';
                    m_circle_center = single_circle_center;
                    m_circle_radius = single_circle_radius;
                } else {
                    bool is_p1 = (i <= best_split);
                    m_char = is_p1 ? best_config[0] : best_config[1];
                    int s_idx = is_p1 ? 0 : best_split;
                    int e_idx = is_p1 ? best_split : M - 1;

                    if (m_char == 'L') {
                        fit_line_2d(pts_2d, s_idx, e_idx, m_line_dir, m_line_centroid);
                    } else {
                        fit_circle_2d(pts_2d, s_idx, e_idx, m_circle_center, m_circle_radius);
                    }
                }

                Point2D Q;
                if (m_char == 'L') {
                    double du = pts_2d[i].u - m_line_centroid.u;
                    double dv = pts_2d[i].v - m_line_centroid.v;
                    double proj = du * m_line_dir.u + dv * m_line_dir.v;
                    Q.u = m_line_centroid.u + proj * m_line_dir.u;
                    Q.v = m_line_centroid.v + proj * m_line_dir.v;
                } else {
                    double du = pts_2d[i].u - m_circle_center.u;
                    double dv = pts_2d[i].v - m_circle_center.v;
                    double dist = std::sqrt(du * du + dv * dv);
                    if (dist > 1e-9) {
                        Q.u = m_circle_center.u + m_circle_radius * (du / dist);
                        Q.v = m_circle_center.v + m_circle_radius * (dv / dist);
                    } else {
                        Q = pts_2d[i];
                    }
                }

                approx_centerline_pts[start_w + i] = cv::Point3f(
                    centroid3d.x + Q.u * u_axis.x + Q.v * v_axis.x,
                    centroid3d.y + Q.u * u_axis.y + Q.v * v_axis.y,
                    centroid3d.z + Q.u * u_axis.z + Q.v * v_axis.z
                );
            }
        } else {
            // Fallback for very short segment
            if (target_distance_m < dist_nozzle_to_start) {
                target_tangent = centerline_pts.front() - nozzle_pt;
            } else {
                target_tangent = centerline_pts[target_idx+1] - centerline_pts[target_idx];
            }
        }

        float t_norm = cv::norm(target_tangent);
        if (t_norm > 0) target_tangent /= t_norm;

        // Temporal filtering (memory) of the tangent vector
        if (has_last_tangent_ && (this->now() - last_tangent_time_).seconds() < 0.5) {
            // Check orientation alignment to avoid 180-degree flips
            if (target_tangent.dot(last_tangent_) < 0.0f) {
                target_tangent = -target_tangent;
            }
            double alpha = 0.3; // EMA factor (30% current frame, 70% memory)
            target_tangent = target_tangent * alpha + last_tangent_ * (1.0f - alpha);
            float norm_val = cv::norm(target_tangent);
            if (norm_val > 1e-6) {
                target_tangent /= norm_val;
            }
        }
        
        // Update memory
        last_tangent_ = target_tangent;
        has_last_tangent_ = true;
        last_tangent_time_ = this->now();
        
        last_centerline_pts_ = centerline_pts;
        has_last_seed_angle_ = true;
        
        tracking_success = true;

        // Visualizing the path
        nav_msgs::msg::Path path_msg;
        path_msg.header = msg->header;
        for (const auto& p : centerline_pts) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = msg->header;
            pose.pose.position.x = p.x; pose.pose.position.y = p.y; pose.pose.position.z = p.z;
            pose.pose.orientation.w = 1.0;
            path_msg.poses.push_back(pose);
        }
        centerline_pub_->publish(path_msg);

        // Visualizing the approximated path
        nav_msgs::msg::Path approx_path_msg;
        approx_path_msg.header = msg->header;
        for (const auto& p : approx_centerline_pts) {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = msg->header;
            pose.pose.position.x = p.x; pose.pose.position.y = p.y; pose.pose.position.z = p.z;
            pose.pose.orientation.w = 1.0;
            approx_path_msg.poses.push_back(pose);
        }
        approx_path_pub_->publish(approx_path_msg);

        auto t_step4 = std::chrono::high_resolution_clock::now();

        // ==============================================================================
        // Step 6: Construct and Publish Pose
        // ==============================================================================
        geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header = msg->header;
        pose_msg.pose.position.x = target_pt.x;
        pose_msg.pose.position.y = target_pt.y;
        pose_msg.pose.position.z = target_pt.z;

        tf2::Vector3 tangent(target_tangent.x, target_tangent.y, target_tangent.z);
        tangent.normalize();
        tf2::Vector3 x_axis(1, 0, 0); 
        tf2::Vector3 axis = x_axis.cross(tangent);
        tf2::Quaternion q;
        
        if (axis.length() < 1e-6) { 
            if (x_axis.dot(tangent) > 0) q.setRPY(0, 0, 0);
            else q.setRPY(0, M_PI, 0);
        } else {
            axis.normalize();
            double angle = std::acos(x_axis.dot(tangent));
            q.setRotation(axis, angle);
        }

        pose_msg.pose.orientation.x = q.x();
        pose_msg.pose.orientation.y = q.y();
        pose_msg.pose.orientation.z = q.z();
        pose_msg.pose.orientation.w = q.w();

        pose_pub_->publish(pose_msg);

        // --- Broadcast TF ---
        geometry_msgs::msg::TransformStamped t_camera_to_ugello;
        try {
            t_camera_to_ugello = tf_buffer_->lookupTransform(
                "ugello_link", msg->header.frame_id, 
                msg->header.stamp, rclcpp::Duration::from_seconds(0.1));
                
            geometry_msgs::msg::PoseStamped pose_in_ugello;
            tf2::doTransform(pose_msg, pose_in_ugello, t_camera_to_ugello);

            geometry_msgs::msg::TransformStamped t_layer;
            t_layer.header.stamp = msg->header.stamp;
            t_layer.header.frame_id = "ugello_link";
            t_layer.child_frame_id = "layer_target_frame";
            t_layer.transform.translation.x = pose_in_ugello.pose.position.x;
            t_layer.transform.translation.y = pose_in_ugello.pose.position.y;
            t_layer.transform.translation.z = pose_in_ugello.pose.position.z;
            t_layer.transform.rotation = pose_in_ugello.pose.orientation;

            tf_broadcaster_->sendTransform(t_layer);
        } catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Could not transform target pose to ugello_link: %s", ex.what());
        }

        auto t_step56 = std::chrono::high_resolution_clock::now();

        // ==============================================================================
        // Step 7: Slice Extraction from Depth Image
        // ==============================================================================
        tf2::Matrix3x3 R_tf(q);
        tf2::Vector3 x_loc = R_tf.getColumn(0); // local x (tangent vector)
        tf2::Vector3 y_loc = R_tf.getColumn(1); // local y
        tf2::Vector3 z_loc = R_tf.getColumn(2); // local z

        double x_half = slice_thickness_m / 2.0;
        double y_half = slice_width_m;
        double z_half = slice_height_m;

        // Compute 2D bounding box of the 3D crop box projected onto the image plane
        double x_vals[2] = {-x_half, x_half};
        double y_vals[2] = {-y_half, y_half};
        double z_vals[2] = {-z_half, z_half};

        double u_min = std::numeric_limits<double>::max();
        double u_max = -std::numeric_limits<double>::max();
        double v_min = std::numeric_limits<double>::max();
        double v_max = -std::numeric_limits<double>::max();

        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 2; ++j) {
                for (int k = 0; k < 2; ++k) {
                    double X_c = target_pt.x + x_vals[i] * x_loc.x() + y_vals[j] * y_loc.x() + z_vals[k] * z_loc.x();
                    double Y_c = target_pt.y + x_vals[i] * x_loc.y() + y_vals[j] * y_loc.y() + z_vals[k] * z_loc.y();
                    double Z_c = target_pt.z + x_vals[i] * x_loc.z() + y_vals[j] * y_loc.z() + z_vals[k] * z_loc.z();

                    if (Z_c <= 0.0) continue;

                    double u = (X_c * fx / Z_c) + cx;
                    double v = (Y_c * fy / Z_c) + cy;

                    if (u < u_min) u_min = u;
                    if (u > u_max) u_max = u;
                    if (v < v_min) v_min = v;
                    if (v > v_max) v_max = v;
                }
            }
        }

        std::vector<cv::Point3f> slice_points;

        if (u_min < u_max && v_min < v_max) {
            int u_start = std::max(0, (int)std::floor(u_min));
            int u_end = std::min(depth_img.cols - 1, (int)std::ceil(u_max));
            int v_start = std::max(0, (int)std::floor(v_min));
            int v_end = std::min(depth_img.rows - 1, (int)std::ceil(v_max));

            for (int v = v_start; v <= v_end; ++v) {
                for (int u = u_start; u <= u_end; ++u) {
                    float z_val = depth_img.at<float>(v, u);
                    if (z_val <= 0.0f || std::isnan(z_val)) continue;

                    // Reconstruct 3D point in camera frame
                    double X_p = (u - cx) * z_val / fx;
                    double Y_p = (v - cy) * z_val / fy;
                    double Z_p = z_val;

                    // Transform to local frame
                    tf2::Vector3 diff(X_p - target_pt.x, Y_p - target_pt.y, Z_p - target_pt.z);
                    double x_l = diff.dot(x_loc);
                    double y_l = diff.dot(y_loc);
                    double z_l = diff.dot(z_loc);

                    // Check crop box limits
                    if (x_l >= -x_half && x_l <= x_half &&
                        y_l >= -y_half && y_l <= y_half &&
                        z_l >= -z_half && z_l <= z_half) {
                        
                        // Flatten point (x = 0) and store in local frame coordinates
                        slice_points.push_back(cv::Point3f(0.0f, y_l, z_l));
                    }
                }
            }
        }

        // Publish PointCloud2
        if (!slice_points.empty()) {
            sensor_msgs::msg::PointCloud2 roi_msg;
            roi_msg.header.frame_id = "layer_target_frame";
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


        // ==============================================================================
        // Step 8: Image-Based Debug Visualization (Simplified for Test Phase)
        // ==============================================================================
        if (debug_image_pub_->get_subscription_count() > 0) {
            cv::Mat debug_img_8u;
            cv::normalize(depth_img, debug_img_8u, 0, 255, cv::NORM_MINMAX, CV_8U);
            
            cv::Mat debug_img_bgr;
            cv::cvtColor(debug_img_8u, debug_img_bgr, cv::COLOR_GRAY2BGR);

            // Draw floodfill area (semi-transparent red overlay)
            if (!mask_roi.empty()) {
                for (int r = 0; r < mask_roi.rows; ++r) {
                    for (int c = 0; c < mask_roi.cols; ++c) {
                        if (mask_roi.at<uchar>(r, c) > 0) {
                            int py = roi_y + r;
                            int px = roi_x + c;
                            if (px >= 0 && px < debug_img_bgr.cols && py >= 0 && py < debug_img_bgr.rows) {
                                cv::Vec3b& color = debug_img_bgr.at<cv::Vec3b>(py, px);
                                color[0] = color[0] * 0.7;
                                color[1] = color[1] * 0.7;
                                color[2] = color[2] * 0.7 + 255 * 0.3;
                            }
                        }
                    }
                }
            }

            // Draw search ring boundaries (all N concentric rings)
            for (int j = 0; j < num_search_rings; ++j) {
                double r_m = nozzle_radius_m + j * search_ring_step_m;
                int r_px = std::round((r_m * fx) / nozzle_z);
                cv::circle(debug_img_bgr, cv::Point(u_n, v_n), r_px, cv::Scalar(0, 255, 255), 1);
            }

            // Draw nozzle center (Blue)
            cv::circle(debug_img_bgr, cv::Point(u_n, v_n), 4, cv::Scalar(255, 0, 0), -1);
            // Draw seed point (Magenta)
            cv::circle(debug_img_bgr, seed_point, 4, cv::Scalar(255, 0, 255), -1);

            // Draw skeleton points (Green)
            for (const auto& pt : ordered_skel) {
                cv::Point pt_global(pt.x + roi_x, pt.y + roi_y);
                if (pt_global.x >= 0 && pt_global.x < debug_img_bgr.cols &&
                    pt_global.y >= 0 && pt_global.y < debug_img_bgr.rows) {
                    debug_img_bgr.at<cv::Vec3b>(pt_global.y, pt_global.x) = cv::Vec3b(0, 255, 0);
                }
            }

            // Draw target point (Red circle) and tangent arrow (Orange)
            if (target_pt.z > 0.0f) {
                int u_t = std::round((target_pt.x * fx) / target_pt.z + cx);
                int v_t = std::round((target_pt.y * fy) / target_pt.z + cy);
                
                // Draw target point
                if (u_t >= 0 && u_t < debug_img_bgr.cols && v_t >= 0 && v_t < debug_img_bgr.rows) {
                    cv::circle(debug_img_bgr, cv::Point(u_t, v_t), 5, cv::Scalar(0, 0, 255), -1);
                }
                
                // Project end of tangent vector (3 cm length)
                cv::Point3f tangent_end_3d = target_pt + target_tangent * 0.03f;
                if (tangent_end_3d.z > 0.0f) {
                    int u_te = std::round((tangent_end_3d.x * fx) / tangent_end_3d.z + cx);
                    int v_te = std::round((tangent_end_3d.y * fy) / tangent_end_3d.z + cy);
                    
                    if (u_t >= 0 && u_t < debug_img_bgr.cols && v_t >= 0 && v_t < debug_img_bgr.rows &&
                        u_te >= 0 && u_te < debug_img_bgr.cols && v_te >= 0 && v_te < debug_img_bgr.rows) {
                        cv::arrowedLine(debug_img_bgr, cv::Point(u_t, v_t), cv::Point(u_te, v_te), cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
                    }
                }

                // Project cutting line (perpendicular to tangent, along y_loc, 2 cm each side)
                cv::Point3f cutting_left_3d = target_pt - cv::Point3f(y_loc.x(), y_loc.y(), y_loc.z()) * 0.02f;
                cv::Point3f cutting_right_3d = target_pt + cv::Point3f(y_loc.x(), y_loc.y(), y_loc.z()) * 0.02f;
                
                if (cutting_left_3d.z > 0.0f && cutting_right_3d.z > 0.0f) {
                    int u_cl = std::round((cutting_left_3d.x * fx) / cutting_left_3d.z + cx);
                    int v_cl = std::round((cutting_left_3d.y * fy) / cutting_left_3d.z + cy);
                    int u_cr = std::round((cutting_right_3d.x * fx) / cutting_right_3d.z + cx);
                    int v_cr = std::round((cutting_right_3d.y * fy) / cutting_right_3d.z + cy);
                    
                    if (u_cl >= 0 && u_cl < debug_img_bgr.cols && v_cl >= 0 && v_cl < debug_img_bgr.rows &&
                        u_cr >= 0 && u_cr < debug_img_bgr.cols && v_cr >= 0 && v_cr < debug_img_bgr.rows) {
                        cv::line(debug_img_bgr, cv::Point(u_cl, v_cl), cv::Point(u_cr, v_cr), cv::Scalar(0, 255, 0), 2, cv::LINE_AA);
                    }
                }
            }

            sensor_msgs::msg::Image::SharedPtr debug_msg = cv_bridge::CvImage(msg->header, "bgr8", debug_img_bgr).toImageMsg();
            debug_image_pub_->publish(*debug_msg);
        }

        // nozzle_msg publishing has been moved to Step 3.

        auto t_end = std::chrono::high_resolution_clock::now();
        double ms_bridge = std::chrono::duration<double, std::milli>(t_bridge - t_start).count();
        double ms_step1  = std::chrono::duration<double, std::milli>(t_step1 - t_bridge).count();
        double ms_step2  = std::chrono::duration<double, std::milli>(t_step2 - t_step1).count();
        double ms_step3  = std::chrono::duration<double, std::milli>(t_step3 - t_step2).count();
        double ms_step4  = std::chrono::duration<double, std::milli>(t_step4 - t_step3).count();
        double ms_step56 = std::chrono::duration<double, std::milli>(t_step56 - t_step4).count();
        double ms_step7  = std::chrono::duration<double, std::milli>(t_end - t_step56).count();
        double ms_total  = std::chrono::duration<double, std::milli>(t_end - t_start).count();

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "Profiling (ms) | Total: %.2f | Bridge: %.2f | S1 (1D Seed): %.2f | S2 (Flood): %.2f | S3 (Skel): %.2f | S4 (Tangent): %.2f | S5-6 (TF): %.2f | S7 (Slice): %.2f",
            ms_total, ms_bridge, ms_step1, ms_step2, ms_step3, ms_step4, ms_step56, ms_step7);

        publish_count_++;
        tracking_success = true;
        check_print_diagnostics();
    }

    void camera_info_callback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        fx_ = msg->k[0];
        cx_ = msg->k[2];
        fy_ = msg->k[4];
        cy_ = msg->k[5];
        has_camera_info_ = true;
    }

    double fx_, fy_, cx_, cy_;
    bool has_camera_info_ = false;

    double nozzle_x_ = 0.0;
    double nozzle_y_ = 0.0;
    double nozzle_z_ = 0.0;
    bool has_nozzle_tf_ = false;

    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr nozzle_pub_; // Detected seed point
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr centerline_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr approx_path_pub_;
    
    // Debug publishers
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr real_nozzle_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr search_area_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;
    
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr roi_pub_;

    cv::Point3f last_tangent_;
    bool has_last_tangent_ = false;
    rclcpp::Time last_tangent_time_;

    std::vector<cv::Point3f> last_centerline_pts_;
    bool has_last_seed_angle_ = false;
    double last_seed_angle_ = 0.0;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    int callback_count_ = 0;
    int publish_count_ = 0;
    int early_return_step1_ = 0;
    int early_return_step2_ = 0;
    int early_return_step3_ = 0;
    int early_return_step4_ = 0;
    int early_return_step5_ = 0;

    void check_print_diagnostics() {
        if (callback_count_ >= 15) {
            RCLCPP_INFO(this->get_logger(),
                "[FPS DIAGNOSTIC] Received: %d | Published: %d | Early Returns: Step1(Nozzle): %d, Step2(Seed): %d, Step3(SkelEmpty): %d, Step4(SkelShort): %d, Step5(Length): %d",
                callback_count_, publish_count_, early_return_step1_, early_return_step2_, early_return_step3_, early_return_step4_, early_return_step5_);
            callback_count_ = 0;
            publish_count_ = 0;
            early_return_step1_ = 0;
            early_return_step2_ = 0;
            early_return_step3_ = 0;
            early_return_step4_ = 0;
            early_return_step5_ = 0;
        }
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LayerTangentTrackerNode>());
    rclcpp::shutdown();
    return 0;
}
