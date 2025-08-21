#include <memory>

#include <deque>
#include <string>
#include <numeric>

#include "rclcpp/rclcpp.hpp"
#include "custom_msgs/msg/temperature.hpp"

using std::placeholders::_1;

class TemperatureProcessor
{
    private:
        std::deque<float> window;
        size_t window_size;
        float running_sum;
        float global_min;
        float global_max;
        bool first_reading;
    
    public:
        TemperatureProcessor(size_t n) : window_size(n) , running_sum(0.0f), 
        global_min(0.0f),global_max(0.0f),first_reading(true) {}

        float calculate_moving_avg(float temperature_value)
        {
            window.push_back(temperature_value);
            running_sum += temperature_value;
            if (window.size()>window_size)
            {
                running_sum-=window.front();
                window.pop_front();
            }
            return running_sum/window.size();
        }

        void update_min_max(float temperature_value)
        {
            if (first_reading)
            {
                global_max = global_min = temperature_value;
                first_reading = false;
            }
            else 
            {
                if (temperature_value< global_min)
                {
                    global_min = temperature_value;
                }
                if (temperature_value > global_max)
                {
                    global_max = temperature_value;
                }
            }
        }

        float get_max_temp() {return global_max;}
        float get_min_temp() {return global_min;}

        std::string get_trend()
        {
            if (window.size()<2)
            {
                return "No enough readings";
            }

            size_t half = window.size()/2;

            float past_avg = std::accumulate(window.begin(),window.begin()+half, 0.0f)/half;
            float recent_avg = std::accumulate(window.end()-half,window.end(), 0.0f)/half;

            if (recent_avg>past_avg + 0.1f)
                return "Rising";
            else if (recent_avg<past_avg-0.1f)
                return "Falling";
            else
                return "Stable";
        }




};

class subscriber_temp : public rclcpp::Node
{
private:
    TemperatureProcessor temp;
    float Min_Threshold = 10.0;
    float Max_Threshold = 50.0;
    void topic_callback( custom_msgs::msg::Temperature::SharedPtr msg) 
    {
        temp.update_min_max(msg->value);

        if (msg->value <= Max_Threshold && msg->value >= Min_Threshold)
        {
            RCLCPP_INFO(this->get_logger(), "Temperature: %0.4f | Moving average  = %0.4f | min: %0.4f | max: %0.4f | Trend: %s",msg->value,temp.calculate_moving_avg(msg->value), temp.get_min_temp(), temp.get_max_temp(),temp.get_trend().c_str());
        }
        else if (msg->value >= Max_Threshold) 
        {
            RCLCPP_WARN(this->get_logger(), "Temperature is too high: %0.4f %s", msg->value, msg->unit.c_str());
        }
        else if (msg->value <= Min_Threshold)
        {
            RCLCPP_WARN(this->get_logger(), "Temperature is too low: %0.4f %s", msg->value, msg->unit.c_str());
        }
        }
    rclcpp::Subscription<custom_msgs::msg::Temperature>::SharedPtr subscription_;
    

public:
    subscriber_temp() : Node("subscriber_temperature"), temp(10)
    {
        subscription_ = this->create_subscription<custom_msgs::msg::Temperature>(
            "Temperature_sensor",10,std::bind(&subscriber_temp::topic_callback,this, _1) 
        );
    }
};
 


int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    
    rclcpp::spin(std::make_shared<subscriber_temp>());
    rclcpp::shutdown();
    return 0;
}


