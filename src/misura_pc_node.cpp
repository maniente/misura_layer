#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/float64.hpp> 

// Librerie TF2
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

// Librerie PCL
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h> 
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <pcl/common/transforms.h>
#include <cmath> 
#include <chrono> 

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

        measure_publisher_ = this->create_publisher<std_msgs::msg::Float64>(
            "/misura/larghezza", 10);

        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/cubeeye_camera_node/points", 10, 
            std::bind(&MisuraPcNode::pointcloud_callback, this, std::placeholders::_1));
            
        RCLCPP_INFO(this->get_logger(), "Nodo avviato: Misuratore Point Cloud (Pipeline Completa)");
    }

private:
    void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) 
    {
        // Avviamo il cronometro ad alta risoluzione
        auto start_time = std::chrono::high_resolution_clock::now();

        // 1. CONVERSIONE IMMEDIATA IN PCL
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_raw(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*msg, *cloud_raw);

        // 2. LETTURA TRASFORMAZIONE
        geometry_msgs::msg::TransformStamped transform_stamped;
        try {
            transform_stamped = tf_buffer_->lookupTransform(
                "stand_link", msg->header.frame_id, 
                msg->header.stamp, rclcpp::Duration::from_seconds(0.1));
        } 
        catch (const tf2::TransformException & ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                "Attesa albero TF... %s", ex.what());
            return; 
        }

        // 3. TRASFORMAZIONE MATEMATICA EIGEN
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


        // ==========================================
        // 4. RITAGLIO (CROPBOX) AL MILLIMETRO
        // ==========================================
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cropped(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::CropBox<pcl::PointXYZ> crop_filter;
        crop_filter.setInputCloud(cloud_transformed);
        
        float d0 = 0.1; //devono divertare parametri poi
        float delta = 0.005; // 5 mm di strato
        
        crop_filter.setMin(Eigen::Vector4f(d0 - 0.05 , - delta/2, -0.05, 1.0)); 
        crop_filter.setMax(Eigen::Vector4f(d0 + 0.05 ,  delta/2,  0.05, 1.0));
        crop_filter.filter(*cloud_cropped);

        if (cloud_cropped->points.empty()) return; 

        // ==========================================
        // 5. SCUDO ANTI-NAN
        // ==========================================
        cloud_cropped->points.erase(
            std::remove_if(cloud_cropped->points.begin(), cloud_cropped->points.end(),
                [](const pcl::PointXYZ& p) {
                    return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z);
                }),
            cloud_cropped->points.end()
        );
        cloud_cropped->width = cloud_cropped->points.size();
        cloud_cropped->height = 1;
        cloud_cropped->is_dense = true;

        if (cloud_cropped->points.empty()) return;


        // ==========================================
        // 6. [TECNICA AVANZATA] SALVATAGGIO HIGH-RES
        // ==========================================
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_high_res(new pcl::PointCloud<pcl::PointXYZ>(*cloud_cropped));

        // ==========================================
        // 7. DOWNSAMPLING (Voxel Grid)
        // ==========================================
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_downsampled(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
        voxel_filter.setInputCloud(cloud_cropped);
        
        // Cubetti da 1 millimetro
        voxel_filter.setLeafSize(0.001f, 0.001f, 0.001f);
        voxel_filter.filter(*cloud_downsampled);

        if (cloud_downsampled->points.empty()) return;
        
        cloud_cropped = cloud_downsampled;

        // ==========================================
        // 8. APPIATTIMENTO
        // ==========================================
        for (auto& point : cloud_cropped->points) {
            point.y = 0; 
        }
        for (auto& point : cloud_high_res->points) {
            point.y = 0; 
        }

        // ==========================================
        // 9. CLUSTERING SULLA NUVOLA SFOLTITA
        // ==========================================
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
        tree->setInputCloud(cloud_cropped);

        std::vector<pcl::PointIndices> cluster_indices;
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
        
        ec.setClusterTolerance(0.003); 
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
        // 10. [TECNICA AVANZATA] RECUPERO PIXEL ORIGINALI
        // ==========================================
        float min_x = std::numeric_limits<float>::max();
        float max_x = -std::numeric_limits<float>::max();
        float min_z = std::numeric_limits<float>::max();
        float max_z = -std::numeric_limits<float>::max();

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_biggest_cluster_high_res(new pcl::PointCloud<pcl::PointXYZ>());

        pcl::search::KdTree<pcl::PointXYZ>::Ptr hr_tree(new pcl::search::KdTree<pcl::PointXYZ>());
        hr_tree->setInputCloud(cloud_high_res);

        std::vector<bool> point_added(cloud_high_res->points.size(), false);
        float search_radius = 0.0015f; 

        for (int index : biggest_cluster.indices) {
            pcl::PointXYZ searchPoint = cloud_cropped->points[index];
            std::vector<int> pointIdxRadiusSearch;
            std::vector<float> pointRadiusSquaredDistance;

            if (hr_tree->radiusSearch(searchPoint, search_radius, pointIdxRadiusSearch, pointRadiusSquaredDistance) > 0) {
                for (size_t i = 0; i < pointIdxRadiusSearch.size(); ++i) {
                    int hr_index = pointIdxRadiusSearch[i];
                    
                    if (!point_added[hr_index]) {
                        point_added[hr_index] = true; 
                        
                        float x = cloud_high_res->points[hr_index].x;
                        float z = cloud_high_res->points[hr_index].z;
                        
                        cloud_biggest_cluster_high_res->points.push_back(cloud_high_res->points[hr_index]);
                        
                        if (x < min_x) min_x = x;
                        if (x > max_x) max_x = x;
                        if (z < min_z) min_z = z;
                        if (z > max_z) max_z = z;
                    }
                }
            }
        }

        size_t high_res_size = cloud_biggest_cluster_high_res->points.size();

        // ==========================================
        // 11. CALCOLO MISURE E PUBBLICAZIONE (Millimetri)
        // ==========================================
        float width_m = max_x - min_x;  
        float width_mm = width_m * 1000.0f;
        float rounded_width_mm = std::round(width_mm * 10.0f) / 10.0f;

        // Pubblicazione singola misura (per rqt_plot)
        std_msgs::msg::Float64 width_msg;
        width_msg.data = rounded_width_mm;
        measure_publisher_->publish(width_msg);

        // Pubblicazione Nuvole per RViz (Area Sfoltita e Oggetto High-Res)
        sensor_msgs::msg::PointCloud2 debug_msg;
        pcl::toROSMsg(*cloud_cropped, debug_msg);
        debug_msg.header.frame_id = "stand_link";
        debug_msg.header.stamp = msg->header.stamp;
        debug_publisher_->publish(debug_msg);

        cloud_biggest_cluster_high_res->width = cloud_biggest_cluster_high_res->points.size();
        cloud_biggest_cluster_high_res->height = 1;
        cloud_biggest_cluster_high_res->is_dense = true;

        sensor_msgs::msg::PointCloud2 cluster_msg;
        pcl::toROSMsg(*cloud_biggest_cluster_high_res, cluster_msg);
        cluster_msg.header.frame_id = "stand_link";
        cluster_msg.header.stamp = msg->header.stamp;
        cluster_publisher_->publish(cluster_msg);

        // ==========================================
        // PROFILAZIONE DEI TEMPI (Test 3: Pipeline Completa)
        // ==========================================
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time).count();

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
            "PIPELINE COMPLETA | Punti ROI: %zu | Punti Oggetto: %zu | Larghezza: %.1f mm | Tempo Totale: %ld ms", 
            cloud_cropped->points.size(), high_res_size, rounded_width_mm, duration_ms);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr debug_publisher_; 
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cluster_publisher_; 
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr measure_publisher_; 
    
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