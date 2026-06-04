#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>
#include <pcl/common/transforms.h>
#include <chrono> 

class DataAcquisitionNode : public rclcpp::Node
{
public:
    DataAcquisitionNode() : Node("data_acquisition_node")
    {
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // Topic in uscita con la ROI pulita e appiattita
        roi_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/misura/flattened_roi", 10);

        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/camera/camera/depth/color/points", 10, 
            std::bind(&DataAcquisitionNode::pointcloud_callback, this, std::placeholders::_1));
            
        RCLCPP_INFO(this->get_logger(), "[Acquisizione] Nodo Avviato: Estrazione e Appiattimento ROI veloce (frame ugello_link)");
    }

private:
    void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) 
    {
        auto start_time = std::chrono::high_resolution_clock::now();

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_raw(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*msg, *cloud_raw);

        geometry_msgs::msg::TransformStamped transform_stamped;
        try {
            transform_stamped = tf_buffer_->lookupTransform(
                "ugello_link", msg->header.frame_id, 
                msg->header.stamp, rclcpp::Duration::from_seconds(0.1));
        } 
        catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Attesa TF ugello_link...");
            return; 
        }

        // Trasformazione Eigen
        Eigen::Affine3f transform = Eigen::Affine3f::Identity();
        transform.translate(Eigen::Vector3f(
            transform_stamped.transform.translation.x, 
            transform_stamped.transform.translation.y, 
            transform_stamped.transform.translation.z));
        transform.rotate(Eigen::Quaternionf(
            transform_stamped.transform.rotation.w, transform_stamped.transform.rotation.x, 
            transform_stamped.transform.rotation.y, transform_stamped.transform.rotation.z));

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_transformed(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::transformPointCloud(*cloud_raw, *cloud_transformed, transform);

        // Ritaglio CropBox
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cropped(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::CropBox<pcl::PointXYZ> crop_filter;
        crop_filter.setInputCloud(cloud_transformed);
        
        float d0 = 0.05; 
        float delta =  0.01; 
        float rsezione = 0.05;
        crop_filter.setMin(Eigen::Vector4f( d0 - delta/2, - rsezione, -0.05, 1.0)); 
        crop_filter.setMax(Eigen::Vector4f( d0 + delta/2, rsezione ,  0.05, 1.0));
        crop_filter.filter(*cloud_cropped);

        if (cloud_cropped->points.empty()) return; 

        // Scudo Anti-NaN sui punti rimasti
        cloud_cropped->points.erase(
            std::remove_if(cloud_cropped->points.begin(), cloud_cropped->points.end(),
                [](const pcl::PointXYZ& p) {
                    return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z);
                }),
            cloud_cropped->points.end()
        );
        
        if (cloud_cropped->points.empty()) return;

        // APPIATTIMENTO (Asse x = 0)
        for (auto& point : cloud_cropped->points) {
            point.x = d0; 
        }

        cloud_cropped->width = cloud_cropped->points.size();
        cloud_cropped->height = 1;
        cloud_cropped->is_dense = true;

        // Pubblicazione
        sensor_msgs::msg::PointCloud2 roi_msg;
        pcl::toROSMsg(*cloud_cropped, roi_msg);
        roi_msg.header.frame_id = "ugello_link";
        roi_msg.header.stamp = msg->header.stamp;
        roi_publisher_->publish(roi_msg);

        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
            "[Acquisizione] Punti: %zu | Tempo: %ld ms", cloud_cropped->points.size(), duration_ms);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr roi_publisher_; 
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DataAcquisitionNode>());
    rclcpp::shutdown();
    return 0;
}