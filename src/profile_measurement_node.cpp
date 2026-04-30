#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <chrono>
#include <cmath>
#include <vector>
#include <algorithm>

class ProfileMeasurementNode : public rclcpp::Node
{
public:
    ProfileMeasurementNode() : Node("profile_measurement_node")
    {
        // Mantenuto per non far fallire eventuali parametri nel launch file, anche se non più usato
        this->declare_parameter<double>("c", 0.015);
        
        // Parametro per la soglia di pendenza aggiornato a 3.5 (come da analisi grafico)
        this->declare_parameter<double>("deriv_threshold", 2.0);

        // Stabilizzazione: pesatura e soglia salto massimo
        this->declare_parameter<double>("ema_alpha", 0.5);
        this->declare_parameter<double>("max_jump_mm", 5.0);

        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/misura/flattened_roi", 10, 
            std::bind(&ProfileMeasurementNode::roi_callback, this, std::placeholders::_1));
            
        measure_publisher_ = this->create_publisher<std_msgs::msg::Float64>(
            "/misura/larghezza", 10);
            
        voxel_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/voxelized_roi", 10);

        curve_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/fitted_curve", 10);

        slice_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/measurement_slice", 10);

        density_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/debug/density", 10);
        derivative_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/debug/derivative", 10);

        // <-- PUBLISHER PER I FEATURE POINTS (I Bordi trovati)
        feature_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/feature_points", 10);

        RCLCPP_INFO(this->get_logger(), "[Elaborazione] Nodo Avviato: Ricerca Feature Points e Misura tra Punti");
    }

private:
    void roi_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) 
    {
        auto start_time = std::chrono::high_resolution_clock::now();

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_in(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*msg, *cloud_in);

        if (cloud_in->points.size() < 3) return;

        // 1. FILTRO VOXEL GRID
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
        voxel_filter.setInputCloud(cloud_in);
        voxel_filter.setLeafSize(0.0005f, 0.0005f, 0.0005f);
        voxel_filter.filter(*cloud);

        if (cloud->points.size() < 3) return;

        sensor_msgs::msg::PointCloud2 voxel_msg;
        pcl::toROSMsg(*cloud, voxel_msg);
        voxel_msg.header = msg->header;
        voxel_publisher_->publish(voxel_msg);

        // 2. RICOSTRUZIONE DEL PROFILO
        float min_y = std::numeric_limits<float>::max();
        float max_y = -std::numeric_limits<float>::max();
        double avg_x = 0.0;

        for (const auto& p : cloud->points) {
            if (p.y < min_y) min_y = p.y;
            if (p.y > max_y) max_y = p.y;
            avg_x += p.x;
        }
        avg_x /= cloud->points.size();

        double step_y = 0.0005;
        int num_bins = std::ceil((max_y - min_y) / step_y) + 1;
        std::vector<double> profile_z(num_bins, -1000.0);
        std::vector<double> sum_z(num_bins, 0.0);
        std::vector<int> count_z(num_bins, 0);

        for (const auto& p : cloud->points) {
            int idx = std::round((p.y - min_y) / step_y);
            if (idx >= 0 && idx < num_bins) {
                sum_z[idx] += p.z;
                count_z[idx]++;
            }
        }

        for (int i = 0; i < num_bins; ++i) {
            if (count_z[i] > 0) profile_z[i] = sum_z[i] / count_z[i];
        }

        int last_valid = -1;
        for (int i = 0; i < num_bins; ++i) {
            if (profile_z[i] != -1000.0) {
                if (last_valid != -1 && (i - last_valid) > 1) {
                    double z_start = profile_z[last_valid];
                    double z_end = profile_z[i];
                    int steps = i - last_valid;
                    for (int j = 1; j < steps; ++j) {
                        profile_z[last_valid + j] = z_start + (z_end - z_start) * ((double)j / steps);
                    }
                }
                last_valid = i;
            }
        }

        // SMOOTHING
        std::vector<double> smooth_z = profile_z;
        for (int i = 1; i < num_bins - 1; ++i) {
            smooth_z[i] = (profile_z[i-1] + profile_z[i] + profile_z[i+1]) / 3.0;
        }

        // ==========================================
        // 3. ESTRAZIONE FEATURE POINTS E MISURAZIONE
        // ==========================================
        std_msgs::msg::Float64MultiArray density_msg;
        std_msgs::msg::Float64MultiArray deriv_msg;
        std::vector<double> diffs(num_bins, 0.0);

        // Calcolo derivata STABILE (Differenza centrale su base di 2 bin per lato = 1 mm fisico)
        int d_step = 2; // Guarda 1 mm a destra e 1 mm a sinistra

        for (int i = 0; i < num_bins; ++i) {
            density_msg.data.push_back(static_cast<double>(count_z[i]));
            
            // Verifichiamo di avere spazio ai lati e che non ci siano buchi
            if (i >= d_step && i < num_bins - d_step && 
                smooth_z[i+d_step] != -1000.0 && smooth_z[i-d_step] != -1000.0) {
                
                // Derivata = dZ / dY
                diffs[i] = (smooth_z[i+d_step] - smooth_z[i-d_step]) / (2.0 * d_step * step_y); 
            }
            deriv_msg.data.push_back(diffs[i]);
        }

        // SMOOTHING DERIVATA (Filtro a Media Mobile)
        std::vector<double> smooth_diffs = diffs;
        int filter_w = 1; // Finestra di smoothing ridotta (1 bin a dx e sx) per non appiattire troppo i picchi
        for (int i = filter_w; i < num_bins - filter_w; ++i) {
            double sum = 0.0;
            for (int j = -filter_w; j <= filter_w; ++j) {
                sum += diffs[i + j];
            }
            smooth_diffs[i] = sum / (2.0 * filter_w + 1.0);
            deriv_msg.data[i] = smooth_diffs[i]; // Aggiorniamo per il plotter
        }
        diffs = smooth_diffs; // Usiamo la derivata filtrata per la ricerca dei picchi


        // Troviamo l'indice che corrisponde esattamente al centro fisico (Y = 0.0)
        int center_idx = std::round((0.0 - min_y) / step_y);
        if (center_idx < 0) center_idx = 0;
        if (center_idx >= num_bins) center_idx = num_bins - 1;

        double threshold = this->get_parameter("deriv_threshold").as_double(); 
        
        int max_deriv_idx = -1;
        int min_deriv_idx = -1;

        // Ricerca verso DESTRA (Y positivi): Cerchiamo il primo picco che supera la soglia in discesa
        for (int i = center_idx; i < num_bins - 1; ++i) {
            if (diffs[i] < -threshold) {
                // Controlla se è un minimo locale (inizio della risalita)
                if (diffs[i] < diffs[i+1]) {
                    min_deriv_idx = i;
                    break;
                }
            }
        }

        // Controllo Densità per il picco DESTRO
        int density_thresh = 0; // Soglia per definire un'area 'vuota' o a bassissima densità nel cono d'ombra
        if (min_deriv_idx != -1 && count_z[min_deriv_idx] <= density_thresh) {
            // Il picco è nel cono d'ombra: arretriamo verso il centro per trovare l'ultimo punto valido
            for (int j = min_deriv_idx; j >= center_idx; --j) {
                if (count_z[j] > density_thresh) {
                    min_deriv_idx = j;
                    break;
                }
            }
        }

        // Ricerca verso SINISTRA (Y negativi): Cerchiamo il primo picco che supera la soglia in salita
        for (int i = center_idx; i > 0; --i) {
            if (diffs[i] > threshold) {
                // Controlla se è un massimo locale (inizio della discesa verso sinistra)
                if (diffs[i] > diffs[i-1]) {
                    max_deriv_idx = i;
                    break;
                }
            }
        }

        // Controllo Densità per il picco SINISTRO
        if (max_deriv_idx != -1 && count_z[max_deriv_idx] <= density_thresh) {
            // Il picco è nel cono d'ombra: avanziamo verso il centro per trovare l'ultimo punto valido
            for (int j = max_deriv_idx; j <= center_idx; ++j) {
                if (count_z[j] > density_thresh) {
                    max_deriv_idx = j;
                    break;
                }
            }
        }

        // Creazione Nuvola dei Feature Points e Calcolo Larghezza
        pcl::PointCloud<pcl::PointXYZ>::Ptr feature_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        
        double y_left = 0.0, y_right = 0.0;
        double z_left = 0.0, z_right = 0.0;
        bool valid_measurement = false;
        double final_width_mm = 0.0;

        if (max_deriv_idx != -1 && min_deriv_idx != -1) {
            double raw_y_left = min_y + max_deriv_idx * step_y;
            double raw_y_right = min_y + min_deriv_idx * step_y;
            double raw_z_left = smooth_z[max_deriv_idx];
            double raw_z_right = smooth_z[min_deriv_idx];

            if (raw_y_right > raw_y_left) {
                double max_jump_m = this->get_parameter("max_jump_mm").as_double() / 1000.0;
                double ema_alpha = this->get_parameter("ema_alpha").as_double();

                if (first_measurement_) {
                    prev_y_left_ = raw_y_left;
                    prev_y_right_ = raw_y_right;
                    prev_z_left_ = raw_z_left;
                    prev_z_right_ = raw_z_right;
                    first_measurement_ = false;
                    rejected_frames_ = 0;
                }

                // Outlier Rejection (Validation Gate)
                bool jump_too_large = false;
                if (std::abs(raw_y_left - prev_y_left_) > max_jump_m) {
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                        "Bordo SX salto eccessivo: %.1f mm. Misura rifiutata.", std::abs(raw_y_left - prev_y_left_) * 1000.0);
                    jump_too_large = true;
                }
                if (std::abs(raw_y_right - prev_y_right_) > max_jump_m) {
                    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                        "Bordo DX salto eccessivo: %.1f mm. Misura rifiutata.", std::abs(raw_y_right - prev_y_right_) * 1000.0);
                    jump_too_large = true;
                }

                if (jump_too_large) {
                    rejected_frames_++;
                    if (rejected_frames_ > 15) { // Reset tracker if tracking is lost completely (~1 sec)
                        RCLCPP_WARN(this->get_logger(), "Troppi frame rifiutati consecutivamente. Reset del tracker in corso.");
                        first_measurement_ = true;
                    }
                } else {
                    rejected_frames_ = 0; // Reset consecutive glitch counter
                    
                    // EMA Smoothing
                    y_left = (ema_alpha * raw_y_left) + ((1.0 - ema_alpha) * prev_y_left_);
                    y_right = (ema_alpha * raw_y_right) + ((1.0 - ema_alpha) * prev_y_right_);
                    z_left = (ema_alpha * raw_z_left) + ((1.0 - ema_alpha) * prev_z_left_);
                    z_right = (ema_alpha * raw_z_right) + ((1.0 - ema_alpha) * prev_z_right_);

                    // Aggiornamento Stato
                    prev_y_left_ = y_left;
                    prev_y_right_ = y_right;
                    prev_z_left_ = z_left;
                    prev_z_right_ = z_right;

                    valid_measurement = true;
                    
                    // MISURAZIONE LARGHEZZA TRA I DUE FEATURE POINTS (SOLO Y)
                    final_width_mm = (y_right - y_left) * 1000.0;

                    // Inseriamo i due punti nella point cloud
                    feature_cloud->points.push_back(pcl::PointXYZ(avg_x, y_left, z_left));
                    feature_cloud->points.push_back(pcl::PointXYZ(avg_x, y_right, z_right));

                    // Pubblichiamo il valore della misura
                    std_msgs::msg::Float64 width_msg;
                    width_msg.data = final_width_mm;
                    measure_publisher_->publish(width_msg);

                    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                        "[Misurazione] Bordo SX: %.1f mm | Bordo DX: %.1f mm | Larghezza: %f mm", 
                        y_left * 1000.0, y_right * 1000.0, final_width_mm);
                }
            }
        }


        density_pub_->publish(density_msg);
        derivative_pub_->publish(deriv_msg);
        
        // Pubblicazione Feature Points per RViz
        sensor_msgs::msg::PointCloud2 feature_msg;
        pcl::toROSMsg(*feature_cloud, feature_msg);
        feature_msg.header = msg->header;
        feature_publisher_->publish(feature_msg);

        // ==========================================
        // 4. PUBBLICAZIONE CURVE PER RVIZ / PLOTTER
        // ==========================================
        pcl::PointCloud<pcl::PointXYZ>::Ptr curve_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        for (int i = 0; i < num_bins; ++i) {
            if (smooth_z[i] != -1000.0) {
                double current_y = min_y + (i * step_y);
                curve_cloud->points.push_back(pcl::PointXYZ(avg_x, current_y, smooth_z[i]));
            }
        }

        sensor_msgs::msg::PointCloud2 curve_msg;
        pcl::toROSMsg(*curve_cloud, curve_msg);
        curve_msg.header = msg->header;
        curve_publisher_->publish(curve_msg);

        // Slice per RViz (ora congiunge diagonalmente i due feature point trovati)
        if (valid_measurement) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr slice_cloud(new pcl::PointCloud<pcl::PointXYZ>());
            double segment_step_y = (y_right - y_left) / 50.0;
            double segment_step_z = (z_right - z_left) / 50.0;
            
            for (int i = 0; i <= 50; ++i) {
                slice_cloud->points.push_back(pcl::PointXYZ(
                    avg_x, 
                    y_left + (i * segment_step_y), 
                    z_left + (i * segment_step_z)
                ));
            }

            sensor_msgs::msg::PointCloud2 slice_msg;
            pcl::toROSMsg(*slice_cloud, slice_msg);
            slice_msg.header = msg->header;
            slice_publisher_->publish(slice_msg);
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr measure_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr voxel_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr curve_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr slice_publisher_;
    
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr density_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr derivative_pub_;
    
    // Puntatore per i Feature Points
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr feature_publisher_;

    // Variabili di stato per la stabilizzazione (EMA)
    bool first_measurement_ = true;
    int rejected_frames_ = 0;
    double prev_y_left_ = 0.0;
    double prev_y_right_ = 0.0;
    double prev_z_left_ = 0.0;
    double prev_z_right_ = 0.0;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ProfileMeasurementNode>());
    rclcpp::shutdown();
    return 0;
}