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
        // Parametro per la soglia statica
        this->declare_parameter<double>("deriv_threshold", 1.3);
        this->declare_parameter<int>("dstep", 2);
        // Stabilizzazione: pesatura e soglia salto massimo
        this->declare_parameter<double>("ema_alpha", 0.5);
        this->declare_parameter<double>("max_jump_mm", 5.0);

        // Strategie di ricerca dei feature points
        this->declare_parameter<double>("max_valley_width_mm", 5.0);

        subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/misura/flattened_roi", 10, 
            std::bind(&ProfileMeasurementNode::roi_callback, this, std::placeholders::_1));
            
        measure_publisher_ = this->create_publisher<std_msgs::msg::Float64>(
            "/misura/larghezza", 10);
            
        /*
        voxel_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/voxelized_roi", 10);

        curve_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/fitted_curve", 10);

        slice_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/debug/measurement_slice", 10);

        density_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/debug/density", 10);
        derivative_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/derivative", 10);

        // <-- PUBLISHER PER I FEATURE POINTS (I Bordi trovati)
        // feature_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/feature_points", 10);
        secondary_peaks_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/secondary_peaks", 10);
        */

        // Un-commented as requested
        feature_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/debug/feature_points", 10);

        RCLCPP_INFO(this->get_logger(), "[Elaborazione] Nodo Avviato: Ricerca Feature Points e Misura tra Punti");
    }

private:
    void roi_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) 
    {
        auto start_time = std::chrono::high_resolution_clock::now();
        callback_count_++;
        auto t_read = start_time;
        auto t_voxel = start_time;
        auto t_binning = start_time;
        auto t_deriv = start_time;
        auto t_features = start_time;
        auto t_measure = start_time;

        auto make_point = [](float x, float y, float z) {
            pcl::PointXYZ p;
            p.x = x; p.y = y; p.z = z;
            return p;
        };

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_in(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::fromROSMsg(*msg, *cloud_in);
        t_read = std::chrono::high_resolution_clock::now();

        if (cloud_in->points.size() < 3) {
            early_return_points_++;
            check_print_profile_diagnostics();
            return;
        }

        // 1. FILTRO VOXEL GRID
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
        voxel_filter.setInputCloud(cloud_in);
        voxel_filter.setLeafSize(0.0005f, 0.0005f, 0.0005f);
        voxel_filter.filter(*cloud);
        t_voxel = std::chrono::high_resolution_clock::now();

        if (cloud->points.size() < 3) {
            early_return_points_++;
            check_print_profile_diagnostics();
            return;
        }

        /*
        sensor_msgs::msg::PointCloud2 voxel_msg;
        pcl::toROSMsg(*cloud, voxel_msg);
        voxel_msg.header = msg->header;
        voxel_publisher_->publish(voxel_msg);
        */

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
            if (count_z[i] > 0) {
                profile_z[i] = sum_z[i] / count_z[i];
            }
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
        for (int i = 0; i < num_bins; ++i) {
            if (profile_z[i] != -1000.0) {
                double sum = 0.0;
                int count = 0;
                if (i > 0 && profile_z[i-1] != -1000.0) { sum += profile_z[i-1]; count++; }
                sum += profile_z[i]; count++;
                if (i < num_bins - 1 && profile_z[i+1] != -1000.0) { sum += profile_z[i+1]; count++; }
                smooth_z[i] = sum / count;
            }
        }
        t_binning = std::chrono::high_resolution_clock::now();

        // ==========================================
        // 3. ESTRAZIONE FEATURE POINTS E MISURAZIONE
        // ==========================================
        // std_msgs::msg::Float64MultiArray density_msg;
        std::vector<double> diffs(num_bins, 0.0);

        // Calcolo derivata STABILE 
        int d_step = this->get_parameter("dstep").as_int(); // Guarda 2 mm a destra e 2 mm a sinistra (aumenta il gap tra rumore e curvatura reale)

        for (int i = 0; i < num_bins; ++i) {
            // density_msg.data.push_back(static_cast<double>(count_z[i]));
            
            // Verifichiamo di avere spazio ai lati e che non ci siano buchi
            if (i >= d_step && i < num_bins - d_step && 
                smooth_z[i+d_step] != -1000.0 && smooth_z[i-d_step] != -1000.0) {
                
                // Derivata = dZ / dY
                diffs[i] = (smooth_z[i+d_step] - smooth_z[i-d_step]) / (2.0 * d_step * step_y); 
            }
        }

        // SMOOTHING DERIVATA (Filtro a Media Mobile Doppio Passaggio per estrema fluidità)
        std::vector<double> smooth_diffs = diffs;
        int filter_w = 2; // Finestra a 4mm (8 bin * 0.5mm) per bilanciare rumore e precisione crossing
        
        // Passaggio 1
        for (int i = filter_w; i < num_bins - filter_w; ++i) {
            double sum = 0.0;
            for (int j = -filter_w; j <= filter_w; ++j) {
                sum += diffs[i + j];
            }
            smooth_diffs[i] = sum / (2.0 * filter_w + 1.0);
        }
        
        // Passaggio 2 (Simula un filtro Gaussiano per eliminare le micro-variazioni)
        std::vector<double> smooth_diffs_final = smooth_diffs;
        for (int i = filter_w; i < num_bins - filter_w; ++i) {
            double sum = 0.0;
            for (int j = -filter_w; j <= filter_w; ++j) {
                sum += smooth_diffs[i + j];
            }
            smooth_diffs_final[i] = sum / (2.0 * filter_w + 1.0);
        }
        diffs = smooth_diffs_final; // Usiamo la derivata ultra-filtrata per la ricerca dei picchi
        t_deriv = std::chrono::high_resolution_clock::now();


        // Troviamo l'indice che corrisponde esattamente al centro fisico (Y = 0.0)
        int center_idx = std::round((0.0 - min_y) / step_y);
        if (center_idx < 0) center_idx = 0;
        if (center_idx >= num_bins) center_idx = num_bins - 1;

        // --- SOGLIA STATICA ---
        double threshold = this->get_parameter("deriv_threshold").as_double();

        // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
        //     "[Threshold] Soglia Statica: %.2f", 
        //     threshold);

        double max_valley_width_mm = this->get_parameter("max_valley_width_mm").as_double();
        (void)max_valley_width_mm;
        
        int max_deriv_idx = -1;
        int min_deriv_idx = -1;
        int secondary_peak_left_idx = -1;
        int secondary_peak_right_idx = -1;
        int density_thresh = 0; // Soglia per definire un'area 'vuota'

        // --- Ricerca verso DESTRA (Y positivi) ---
        int right_p1_idx = -1;
        for (int i = center_idx; i < num_bins; ++i) {
            if (std::abs(diffs[i]) > threshold) {
                right_p1_idx = i;
                break;
            }
        }
        if (right_p1_idx != -1) {
             // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
             //        "[Debug Right] val:%.1f", 
             //       (diffs[right_p1_idx]));
        }

        if (right_p1_idx != -1) {
            /*
            int right_p2_idx = -1;
            double sign_p1 = (diffs[right_p1_idx] > 0) ? 1.0 : -1.0;
            for (int i = right_p1_idx; i < num_bins; ++i) {
                if (diffs[i] * sign_p1 < -threshold) {
                    right_p2_idx = i;
                    break;
                }
            }
            
            bool use_valley = false;
            if (right_p2_idx != -1) {
                secondary_peak_right_idx = right_p2_idx; // Per visualizzazione
                double dist_y_mm = (right_p2_idx - right_p1_idx) * step_y * 1000.0;
                
                bool density_ok = true;
                int consecutive_empty = 0;
                int max_empty_bins = std::round(2.0 / (step_y * 1000.0)); // 2.0 mm tolleranza
                for (int i = right_p1_idx; i <= right_p2_idx; ++i) {
                    if (count_z[i] <= density_thresh) {
                        consecutive_empty++;
                        if (consecutive_empty >= max_empty_bins) {
                            density_ok = false;
                            break;
                        }
                    } else {
                        consecutive_empty = 0;
                    }
                }
                
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                    "[Debug Right] P1:%d P2:%d Dist:%.1fmm Max:%.1f DensOK:%d", 
                    right_p1_idx, right_p2_idx, dist_y_mm, max_valley_width_mm, density_ok);
                
                if (dist_y_mm <= max_valley_width_mm) {
                    if (density_ok) {
                        use_valley = true;
                    }
                }
            } else {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                    "[Debug Right] P1:%d trovato, ma nessun P2 oltre soglia %.1f", 
                    right_p1_idx, threshold);
            }

            if (use_valley) {
                for (int i = right_p1_idx; i < num_bins - 1; ++i) {
                    if (diffs[i] <= 0.0 && diffs[i+1] > 0.0) {
                        min_deriv_idx = i;
                        break;
                    }
                }
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "[DX] Valley found at idx %d", min_deriv_idx);
            } else {
            */
                min_deriv_idx = right_p1_idx;
                // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "[DX] Using P1 peak at idx %d", min_deriv_idx);
            /*
            }
            */
        }

        // Controllo Densità per il picco DESTRO
        if (min_deriv_idx != -1 && count_z[min_deriv_idx] <= density_thresh) {
            // Il picco è nel cono d'ombra: arretriamo verso il centro per trovare l'ultimo punto valido
            for (int j = min_deriv_idx; j >= center_idx; --j) {
                if (count_z[j] > density_thresh) {
                    min_deriv_idx = j;
                    break;
                }
            }
        }

        // --- Ricerca verso SINISTRA (Y negativi) ---
        int left_p1_idx = -1;
        for (int i = center_idx; i >= 0; --i) {
            if (std::abs(diffs[i]) > threshold) {
                left_p1_idx = i;
                break;
            }
        }

        if (left_p1_idx != -1) {
             // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
             //        "[Debug Left] val:%.1f", 
             //       (diffs[left_p1_idx]));
        }

        if (left_p1_idx != -1) {
            /*
            int left_p2_idx = -1;
            double sign_p1 = (diffs[left_p1_idx] > 0) ? 1.0 : -1.0;
            for (int i = left_p1_idx; i >= 0; --i) {
                if (diffs[i] * sign_p1 < -threshold) {
                    left_p2_idx = i;
                    break;
                }
            }
            
            bool use_valley = false;
            if (left_p2_idx != -1) {
                secondary_peak_left_idx = left_p2_idx; // Per visualizzazione
                // left_p1_idx è più grande di left_p2_idx perché andiamo verso sinistra (Y decrescente)
                double dist_y_mm = (left_p1_idx - left_p2_idx) * step_y * 1000.0;
                
                bool density_ok = true;
                int consecutive_empty = 0;
                int max_empty_bins = std::round(2.0 / (step_y * 1000.0)); // 2.0 mm tolleranza
                for (int i = left_p1_idx; i >= left_p2_idx; --i) {
                    if (count_z[i] <= density_thresh) {
                        consecutive_empty++;
                        if (consecutive_empty >= max_empty_bins) {
                            density_ok = false;
                            break;
                        }
                    } else {
                        consecutive_empty = 0;
                    }
                }

                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                    "[Debug Left] P1:%d P2:%d Dist:%.1fmm Max:%.1f DensOK:%d", 
                    left_p1_idx, left_p2_idx, dist_y_mm, max_valley_width_mm, density_ok);

                if (dist_y_mm <= max_valley_width_mm) {
                    if (density_ok) {
                        use_valley = true;
                    }
                }
            } else {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500,
                    "[Debug Left] P1:%d trovato, ma nessun P2 oltre soglia %.1f", 
                    left_p1_idx, threshold);
            }

            if (use_valley) {
                for (int i = left_p1_idx; i > 0; --i) {
                    if (diffs[i] >= 0.0 && diffs[i-1] < 0.0) {
                        max_deriv_idx = i;
                        break;
                    }
                }
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "[SX] Valley found at idx %d", max_deriv_idx);
            } else {
            */
                max_deriv_idx = left_p1_idx;
                // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "[SX] Using P1 peak at idx %d", max_deriv_idx);
            /*
            }
            */
        }

        // Controllo Densità per il picco SINISTRO
        if (max_deriv_idx != -1 && count_z[max_deriv_idx] <= density_thresh) {
            int old_idx = max_deriv_idx;
            // Il picco è nel cono d'ombra: avanziamo verso il centro per trovare l'ultimo punto valido
            for (int j = max_deriv_idx; j <= center_idx; ++j) {
                if (count_z[j] > density_thresh) {
                    max_deriv_idx = j;
                    break;
                }
            }
            // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "[SX] Density shift: %d -> %d", old_idx, max_deriv_idx);
        }

        // Fallback: se nessun picco è stato trovato (es. profilo dritto), usiamo i punti estremi
        if (min_deriv_idx == -1) {
            // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "[DX] Search FAILED, using fallback edge detection");
            for (int i = num_bins - 1; i >= center_idx; --i) {
                if (smooth_z[i] != -1000.0 && count_z[i] > density_thresh) {
                    min_deriv_idx = i;
                    break;
                }
            }
        }

        if (max_deriv_idx == -1) {
            // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 500, "[SX] Search FAILED, using fallback edge detection");
            for (int i = 0; i <= center_idx; ++i) {
                if (smooth_z[i] != -1000.0 && count_z[i] > density_thresh) {
                    max_deriv_idx = i;
                    break;
                }
            }
        }

        t_features = std::chrono::high_resolution_clock::now();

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
                    // RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                    //     "Bordo SX salto eccessivo: %.1f mm. Misura rifiutata.", std::abs(raw_y_left - prev_y_left_) * 1000.0);
                    jump_too_large = true;
                }
                if (std::abs(raw_y_right - prev_y_right_) > max_jump_m) {
                    // RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 500, 
                    //     "Bordo DX salto eccessivo: %.1f mm. Misura rifiutata.", std::abs(raw_y_right - prev_y_right_) * 1000.0);
                    jump_too_large = true;
                }

                if (jump_too_large) {
                    early_return_jump_++;
                    rejected_frames_++;
                    if (rejected_frames_ > 15) { // Reset tracker if tracking is lost completely (~1 sec)
                        // RCLCPP_WARN(this->get_logger(), "Troppi frame rifiutati consecutivamente. Reset del tracker in corso.");
                        first_measurement_ = true;
                    }
                } else {
                    publish_count_++;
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
                    feature_cloud->points.push_back(make_point(avg_x, y_left, z_left));
                    feature_cloud->points.push_back(make_point(avg_x, y_right, z_right));

                    // Pubblichiamo il valore della misura
                    std_msgs::msg::Float64 width_msg;
                    width_msg.data = final_width_mm;
                    measure_publisher_->publish(width_msg);

                    // RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, 
                    //     "[Misurazione] Bordo SX: %.1f mm | Bordo DX: %.1f mm | Larghezza: %f mm", 
                    //     y_left * 1000.0, y_right * 1000.0, final_width_mm);
                }
            } else {
                early_return_points_++;
            }
        } else {
            early_return_points_++;
        }
        t_measure = std::chrono::high_resolution_clock::now();


        /*
        density_pub_->publish(density_msg);
        
        pcl::PointCloud<pcl::PointXYZ>::Ptr deriv_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        for (int i = 0; i < num_bins; ++i) {
            if (smooth_z[i] != -1000.0) {
                double current_y = min_y + (i * step_y);
                deriv_cloud->points.push_back(make_point(avg_x, current_y, diffs[i]));
            }
        }
        sensor_msgs::msg::PointCloud2 deriv_cloud_msg;
        pcl::toROSMsg(*deriv_cloud, deriv_cloud_msg);
        deriv_cloud_msg.header = msg->header;
        derivative_pub_->publish(deriv_cloud_msg);
        
        */

        // Pubblicazione Feature Points per RViz (Riabilitato)
        sensor_msgs::msg::PointCloud2 feature_msg;
        pcl::toROSMsg(*feature_cloud, feature_msg);
        feature_msg.header = msg->header;
        feature_publisher_->publish(feature_msg);

        /*
        // Pubblicazione Secondary Peaks per RViz e Plotter
        pcl::PointCloud<pcl::PointXYZ>::Ptr secondary_peaks_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        // Inseriamo i punti per la visualizzazione (se trovati, altrimenti la cloud resta vuota)
        // Siccome stiamo calcolando asse Y in positivo e in negativo, dobbiamo capire a che Y corrispondono
        // Troviamo il Y effettivo se ci sono
        if (secondary_peak_left_idx != -1) {
            double raw_y_left_sec = min_y + secondary_peak_left_idx * step_y;
            double raw_z_left_sec = smooth_z[secondary_peak_left_idx];
            secondary_peaks_cloud->points.push_back(make_point(avg_x, raw_y_left_sec, raw_z_left_sec));
        }
        if (secondary_peak_right_idx != -1) {
            double raw_y_right_sec = min_y + secondary_peak_right_idx * step_y;
            double raw_z_right_sec = smooth_z[secondary_peak_right_idx];
            secondary_peaks_cloud->points.push_back(make_point(avg_x, raw_y_right_sec, raw_z_right_sec));
        }

        sensor_msgs::msg::PointCloud2 secondary_peaks_msg;
        pcl::toROSMsg(*secondary_peaks_cloud, secondary_peaks_msg);
        secondary_peaks_msg.header = msg->header;
        secondary_peaks_publisher_->publish(secondary_peaks_msg);

        // ==========================================
        // 4. PUBBLICAZIONE CURVE PER RVIZ / PLOTTER
        // ==========================================
        pcl::PointCloud<pcl::PointXYZ>::Ptr curve_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        for (int i = 0; i < num_bins; ++i) {
            if (smooth_z[i] != -1000.0) {
                double current_y = min_y + (i * step_y);
                curve_cloud->points.push_back(make_point(avg_x, current_y, smooth_z[i]));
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
                slice_cloud->points.push_back(make_point(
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
        */
        auto t_end = std::chrono::high_resolution_clock::now();
        double ms_read = std::chrono::duration<double, std::milli>(t_read - start_time).count();
        double ms_voxel = std::chrono::duration<double, std::milli>(t_voxel - t_read).count();
        double ms_binning = std::chrono::duration<double, std::milli>(t_binning - t_voxel).count();
        double ms_deriv = std::chrono::duration<double, std::milli>(t_deriv - t_binning).count();
        double ms_features = std::chrono::duration<double, std::milli>(t_features - t_deriv).count();
        double ms_measure = std::chrono::duration<double, std::milli>(t_measure - t_features).count();
        double ms_pub = std::chrono::duration<double, std::milli>(t_end - t_measure).count();
        double ms_total = std::chrono::duration<double, std::milli>(t_end - start_time).count();

        double total_pipeline_latency_ms = (this->now() - msg->header.stamp).seconds() * 1000.0;

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[Profilo Profiling (ms)] Total: %.2f | Read: %.2f | Voxel: %.2f | Binning: %.2f | Deriv: %.2f | Features: %.2f | Measure: %.2f | Pub: %.2f | Pts: %zu",
            ms_total, ms_read, ms_voxel, ms_binning, ms_deriv, ms_features, ms_measure, ms_pub, cloud_in->points.size());

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "[PIPELINE LATENCY] Total workflow time (Seed calculation to Measure publish): %.2f ms",
            total_pipeline_latency_ms);

        check_print_profile_diagnostics();
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr measure_publisher_;
    /*
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr voxel_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr curve_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr slice_publisher_;
    
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr density_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr derivative_pub_;
    
    // Puntatore per i Feature Points e Secondary Peaks
    // rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr feature_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr secondary_peaks_publisher_;
    */
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr feature_publisher_;

    // Variabili di stato per la stabilizzazione (EMA)
    bool first_measurement_ = true;
    int rejected_frames_ = 0;
    double prev_y_left_ = 0.0;
    double prev_y_right_ = 0.0;
    double prev_z_left_ = 0.0;
    double prev_z_right_ = 0.0;

    int callback_count_ = 0;
    int publish_count_ = 0;
    int early_return_points_ = 0;
    int early_return_jump_ = 0;

    void check_print_profile_diagnostics() {
        if (callback_count_ >= 15) {
            RCLCPP_INFO(this->get_logger(),
                "[PROFILE FPS DIAGNOSTIC] Received: %d | Published: %d | Rejected (Too Few Points): %d | Rejected (Jump Too Large): %d",
                callback_count_, publish_count_, early_return_points_, early_return_jump_);
            callback_count_ = 0;
            publish_count_ = 0;
            early_return_points_ = 0;
            early_return_jump_ = 0;
        }
    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ProfileMeasurementNode>());
    rclcpp::shutdown();
    return 0;
}