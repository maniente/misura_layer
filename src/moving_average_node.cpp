#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <deque>
#include <numeric>

class MovingAverageNode : public rclcpp::Node
{
public:
    MovingAverageNode() : Node("moving_average_node")
    {
        // Imposta quanti campioni usare per la media (es. 10)
        window_size_ = 10;

        // Publisher per il dato filtrato
        publisher_ = this->create_publisher<std_msgs::msg::Float64>(
            "/misura/larghezza_media", 10);
            
        // Subscriber al dato grezzo proveniente dal nodo di visione
        subscription_ = this->create_subscription<std_msgs::msg::Float64>(
            "/misura/larghezza", 10, 
            std::bind(&MovingAverageNode::measure_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Filtro Media Mobile avviato. Finestra: %zu campioni", window_size_);
    }

private:
    void measure_callback(const std_msgs::msg::Float64::SharedPtr msg)
    {
        // 1. Aggiungiamo il nuovo dato
        history_.push_back(msg->data);

        // 2. Rimuoviamo il dato più vecchio se superiamo la dimensione della finestra
        if (history_.size() > window_size_) {
            history_.pop_front();
        }

        // 3. Calcoliamo la media
        double sum = std::accumulate(history_.begin(), history_.end(), 0.0);
        double average = sum / history_.size();

        // 4. Pubblichiamo il risultato
        std_msgs::msg::Float64 avg_msg;
        avg_msg.data = average;
        publisher_->publish(avg_msg);
    }

    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscription_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_;
    std::deque<double> history_;
    size_t window_size_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MovingAverageNode>());
    rclcpp::shutdown();
    return 0;
}