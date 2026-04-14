#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/float64.hpp> // [NUOVO] Necessario per pubblicare il singolo numero per rqt_plot

// Librerie TF2
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

// Librerie PCL
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <cmath> 

class MisuraPcNode : public rclcpp::Node
{
public:
    MisuraPcNode() : Node("misura_pc_node")
    {
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        debug_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/cropped_area", 10);
            
        cluster_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/biggest_cluster", 10);

        // [NUOVO] Publisher per il dato numerico da mandare a rqt_plot
        measure_publisher_ = this->create_publisher<std_msgs::msg::Float64>(
            "/misura/larghezza", 10);

        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/camera/cam_1/depth_image/points", 10, 
            std::bind(&MisuraPcNode::pointcloud_callback, this, std::placeholders::_1));
            
        RCLCPP_INFO(this->get_logger(), "Nodo avviato: Misuratore Point Cloud (Stand Link Frame)");
    }

private:
    void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) 
    {
        geometry_msgs::msg::TransformStamped transform_stamped;
        try {
            // [MODIFICATO] Ora trasformiamo dalla camera allo stand_link
            transform_stamped = tf_buffer_->lookupTransform(
                "stand_link", msg->header.frame_id, 
                msg->header.stamp, rclcpp::Duration::from_seconds(0.1));
        } 
        catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                "Attesa albero TF... %s", ex.what());
            return; 
        }

        sensor_msgs::msg::PointCloud2 transformed_msg;
        tf2::doTransform(*msg, transformed_msg, transform_stamped);

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(transformed_msg, *cloud);

        // Scudo Anti-NaN
        cloud->points.erase(
            std::remove_if(cloud->points.begin(), cloud->points.end(),
                [](const pcl::PointXYZ& p) {
                    return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z);
                }),
            cloud->points.end()
        );
        cloud->width = cloud->points.size();
        cloud->height = 1;
        cloud->is_dense = true;

        if (cloud->points.empty()) return;

        // ==========================================
        // RITAGLIO (CROPBOX) AGGIORNATO
        // ==========================================
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cropped(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::CropBox<pcl::PointXYZ> crop_filter;
        crop_filter.setInputCloud(cloud);
        
        // Imposta qui la distanza nominale d0 lungo l'asse X
        float d0 = 0.50; // Esempio: 50 cm
        float delta = 0.005; // 5 mm di strato
        
        // Limiti X (d0 +- delta/2), Y (+- 0.05), Z (+- 0.05)
        crop_filter.setMin(Eigen::Vector4f(d0 - delta/2, -0.05, -0.05, 1.0)); 
        crop_filter.setMax(Eigen::Vector4f(d0 + delta/2,  0.05,  0.05, 1.0));
        crop_filter.filter(*cloud_cropped);

        if (cloud_cropped->points.empty()) return; 

        // ==========================================
        // APPIATTIMENTO (Adattato allo stand_link)
        // ==========================================
        for (auto& point : cloud_cropped->points) {
            // Appiattiamo la profondità X per avere un profilo piatto sulle assi Y e Z
            point.x = d0; 
        }

        sensor_msgs::msg::PointCloud2 debug_msg;
        pcl::toROSMsg(*cloud_cropped, debug_msg);
        debug_msg.header = transformed_msg.header;
        debug_publisher_->publish(debug_msg);

        // ==========================================
        // CLUSTERING (Mantenuto invariato)
        // ==========================================
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
        tree->setInputCloud(cloud_cropped);

        std::vector<pcl::PointIndices> cluster_indices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        
        ec.setClusterTolerance(0.002); 
        ec.setMinClusterSize(10);      
        ec.setMaxClusterSize(100000);
        ec.setSearchMethod(tree);
        ec.setInputCloud(cloud_cropped);
        ec.extract(cluster_indices);

        if (cluster_indices.empty()) return;

        size_t max_size = 0;
        pcl::PointIndices biggest_cluster;
        
        for (const auto& cluster : cluster_indices) {
            if (cluster.indices.size() > max_size) {
                max_size = cluster.indices.size();
                biggest_cluster = cluster;
            }
        }

        // ==========================================
        // CALCOLO MISURE (Su Y e Z) E PUBBLICAZIONE
        // ==========================================
        float min_y = std::numeric_limits<float>::max();
        float max_y = -std::numeric_limits<float>::max();
        float min_z = std::numeric_limits<float>::max();
        float max_z = -std::numeric_limits<float>::max();

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_biggest_cluster(new pcl::PointCloud<pcl::PointXYZ>());

        for (int index : biggest_cluster.indices) {
            float y = cloud_cropped->points[index].y;
            float z = cloud_cropped->points[index].z;
            
            cloud_biggest_cluster->points.push_back(cloud_cropped->points[index]);
            
            if (y < min_y) min_y = y;
            if (y > max_y) max_y = y;
            if (z < min_z) min_z = z;
            if (z > max_z) max_z = z;
        }

        float width = max_y - min_y;  // Larghezza lungo asse Y
        // float height = max_z - min_z; // Altezza (non richiesta ma disponibile)

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
            "Layer Trovato! Punti: %zu | Larghezza (Y): %.3f m", max_size, width);

        // [NUOVO] Pubblichiamo il dato float per rqt_plot
        std_msgs::msg::Float64 width_msg;
        width_msg.data = width;
        measure_publisher_->publish(width_msg);

        // Publish cluster pointcloud per RVIZ
        cloud_biggest_cluster->width = cloud_biggest_cluster->points.size();
        cloud_biggest_cluster->height = 1;
        cloud_biggest_cluster->is_dense = true;

        sensor_msgs::msg::PointCloud2 cluster_msg;
        pcl::toROSMsg(*cloud_biggest_cluster, cluster_msg);
        cluster_msg.header = transformed_msg.header; 
        cluster_publisher_->publish(cluster_msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr debug_publisher_; 
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cluster_publisher_; 
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr measure_publisher_; // [NUOVO]
    
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MisuraPcNode>());
    rclcpp::shutdown();
    return 0;
}