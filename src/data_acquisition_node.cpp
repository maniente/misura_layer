#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/passthrough.h>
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
            "/camera/camera/depth/color/points", rclcpp::SensorDataQoS(), 
            std::bind(&DataAcquisitionNode::pointcloud_callback, this, std::placeholders::_1));
            
        RCLCPP_INFO(this->get_logger(), "[Acquisizione] Nodo Avviato: Estrazione e Appiattimento ROI orientata");
    }

private:

    void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) 
    {
        // RCLCPP_INFO(this->get_logger(), 
        //     "[Acquisizione] Punti ricevuti: %zu", static_cast<size_t>(msg->width * msg->height));

        auto start_time = std::chrono::high_resolution_clock::now();

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_raw(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*msg, *cloud_raw);

        // --- PRE-FILTERING (Ottimizzazione per raggiungere >15 fps) ---
        // PassThrough su Y: taglia la metà inferiore dell'immagine, tiene da -inf a 0.0
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_pt_y(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::PassThrough<pcl::PointXYZ> pass_y;
        pass_y.setInputCloud(cloud_raw);
        pass_y.setFilterFieldName("y");
        pass_y.setFilterLimits(0.0, 1.0);
        pass_y.filter(*cloud_pt_y);

        // PassThrough su Z (Profondità): tiene solo i punti vicini (es. fino a 0.5m di distanza)
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_pt_z(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::PassThrough<pcl::PointXYZ> pass_z;
        pass_z.setInputCloud(cloud_pt_y);
        pass_z.setFilterFieldName("z");
        pass_z.setFilterLimits(0, 0.33);
        pass_z.filter(*cloud_pt_z);

        // PassThrough su X (Larghezza): stringe il campo orizzontale
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_pt_x(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::PassThrough<pcl::PointXYZ> pass_x;
        pass_x.setInputCloud(cloud_pt_z);
        pass_x.setFilterFieldName("x");
        pass_x.setFilterLimits(-0.2, 0.2);
        pass_x.filter(*cloud_pt_x);

        // RCLCPP_INFO(this->get_logger(), 
        //     "[Acquisizione] Punti dopo pre-filtering: %zu", cloud_pt_x->points.size());

        if (cloud_pt_x->points.empty()) return;

        geometry_msgs::msg::TransformStamped cloud_to_target_tf;

        try {
            // Get transform from point cloud frame to layer_target_frame
            cloud_to_target_tf = tf_buffer_->lookupTransform(
                "layer_target_frame", msg->header.frame_id, 
                msg->header.stamp, rclcpp::Duration::from_seconds(0.1));
        } 
        catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Attesa TF per layer_target_frame: %s", ex.what());
            return; 
        }

        // Transform from cloud frame directly to local target pose frame
        Eigen::Affine3d cloud_to_target = tf2::transformToEigen(cloud_to_target_tf);

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_local(new pcl::PointCloud<pcl::PointXYZ>());
        // Applica la trasformazione ORA sui punti filtrati (riducendo il calcolo da 300,000+ punti a poche migliaia)
        pcl::transformPointCloud(*cloud_pt_x, *cloud_local, cloud_to_target.cast<float>());

        // Ritaglio CropBox in local frame (layer_target_frame)
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cropped(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::CropBox<pcl::PointXYZ> crop_filter;
        crop_filter.setInputCloud(cloud_local);
        
        float d0 = 0.0; 
        float delta =  0.001; 
        float rsezione = 0.035;
        crop_filter.setMin(Eigen::Vector4f( d0 - delta/2, - rsezione, -0.05, 1.0)); 
        crop_filter.setMax(Eigen::Vector4f( d0 + delta/2, rsezione ,  0.05, 1.0));
        crop_filter.filter(*cloud_cropped);

        // RCLCPP_INFO(this->get_logger(), 
        //     "[Acquisizione] Punti dopo crop: %zu", cloud_cropped->points.size());

        if (cloud_cropped->points.empty()) return; 

        // APPIATTIMENTO in local frame (Asse x = 0)
        for (auto& point : cloud_cropped->points) {
            point.x = d0; 
        }

        // The cloud is already in layer_target_frame, so we publish it directly!
        cloud_cropped->width = cloud_cropped->points.size();
        cloud_cropped->height = 1;
        cloud_cropped->is_dense = true;

        // Pubblicazione
        sensor_msgs::msg::PointCloud2 roi_msg;
        pcl::toROSMsg(*cloud_cropped, roi_msg);
        roi_msg.header.frame_id = "layer_target_frame";
        roi_msg.header.stamp = msg->header.stamp;
        roi_publisher_->publish(roi_msg);

        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();
        (void)duration_ms;

        // RCLCPP_INFO(this->get_logger(), 
        //     "[Acquisizione] Punti: %zu | Tempo: %ld ms", cloud_cropped->points.size(), duration_ms);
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