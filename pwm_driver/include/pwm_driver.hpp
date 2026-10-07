/*
    This library interfce with PCA9685 Chip for PWM signal generations

*/

#ifndef PWM_DRIVER_HPP_
#define PWM_DRIVER_HPP_


#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include <string>
#include <vector>
#include "PCA9685.h"
#include <stdint.h>

class PwmDriver : public rclcpp::Node
{
    public:
        PwmDriver(std::string name = "pwm_driver_node");
        void onShutdown();
    
    private:
        
        double m_pwm_ms_bias;
        
        struct thruster_t{
            int index;
            int channel;
            std::string topic_name;
            int min_us;
            int max_us;
            int direction;
            rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_;
        };
        std::vector<thruster_t> thrusters;
        
        void f_thruster_callback(const std_msgs::msg::Float64::SharedPtr msg, int i); 

        ///servos
        struct servo_t{
            int index;
            int channel;
            int min_us;
            int max_us;
            int center_us;
            std::string topic_name;
            rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_;
        };
        std::vector<servo_t> servos;
        void f_servo_callback(const std_msgs::msg::Float64::SharedPtr msg, int i);

        ///led
        struct led_t{
            int index;
            int channel;
            std::string topic_name;
            int min_us;
            int max_us;
            rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_;
        };
        std::vector<led_t> leds;
        void f_led_callback(const std_msgs::msg::Float64::SharedPtr msg, int i); 

        std::vector<long int> m_thruster_ch_list;
        std::vector<long int> m_led_ch_list;


        std::vector<long int> m_thruster_init_us;
        std::vector<long int> m_led_init_us;


        bool m_mcu_installed;

        int i2c_file_;

        PCA9685 pca{};

        double last_command_time_;
        double m_no_cmd_timeout;
        void safety_check();
        void mcu_heartbeat();
        rclcpp::TimerBase::SharedPtr safety_timer_;
        rclcpp::TimerBase::SharedPtr heart_beat_timer;
};


#endif