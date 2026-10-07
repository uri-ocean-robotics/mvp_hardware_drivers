
#include "pwm_driver.hpp"
#include "rclcpp/rclcpp.hpp"
#include "iostream"
#include "cstdio"
#include <chrono>
#include <functional>
#include <memory>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <unistd.h>

using std::placeholders::_1;
using std::placeholders::_2;
using std::placeholders::_3;
using namespace std::chrono_literals;
#define ATTINY85_I2C_ADDRESS 0x08

PwmDriver::PwmDriver(std::string name) : Node(name)
{
    const char *i2c_filename = "/dev/i2c-1";
    if ((i2c_file_ = open(i2c_filename, O_RDWR)) < 0)
    {
        perror("Failed to open the i2c bus");
        return;
    }

    this->declare_parameter("mcu_installed", false);
    this->get_parameter("mcu_installed", m_mcu_installed);

    //check MCU
    if(m_mcu_installed)
    {
        if (ioctl(i2c_file_, I2C_SLAVE, ATTINY85_I2C_ADDRESS) < 0)
        {
            perror("Failed to acquire bus access and/or talk to slave");
            return;
        }
    }


    double m_pwm_frequency;
    this->declare_parameter("pwm_frequency", m_pwm_frequency);
    this->get_parameter("pwm_frequency", m_pwm_frequency);

    this->declare_parameter("pwm_ms_bias", m_pwm_ms_bias);
    this->get_parameter("pwm_ms_bias", m_pwm_ms_bias);

    this->declare_parameter("no_pwm_timeout", m_no_cmd_timeout);
    this->get_parameter("no_pwm_timeout", m_no_cmd_timeout);

    pca.set_pwm_freq(m_pwm_frequency);

    //thruster params
    // int m_thruster_num;
    
    std::vector<std::string> m_thruster_topic_list;
    std::vector<long int> m_thruster_min_us;
    std::vector<long int> m_thruster_max_us;
    std::vector<long int> m_thruster_direction;
    

   
    // this->declare_parameter("thruster_num", m_thruster_num);
    // this->get_parameter("thruster_num", m_thruster_num);

    this->declare_parameter("thruster_ch_list", m_thruster_ch_list);
    this->get_parameter("thruster_ch_list", m_thruster_ch_list);

    this->declare_parameter("thruster_topic_list", m_thruster_topic_list);
    this->get_parameter("thruster_topic_list", m_thruster_topic_list);

    this->declare_parameter("thruster_min_us", m_thruster_min_us);
    this->get_parameter("thruster_min_us", m_thruster_min_us);

    this->declare_parameter("thruster_max_us", m_thruster_max_us);
    this->get_parameter("thruster_max_us", m_thruster_max_us);

    this->declare_parameter("thruster_init_us", m_thruster_init_us);
    this->get_parameter("thruster_init_us", m_thruster_init_us);

    this->declare_parameter("thruster_direction", m_thruster_direction);
    this->get_parameter("thruster_direction", m_thruster_direction);

    //led params
    std::vector<std::string> m_led_topic_list;
    std::vector<long int> m_led_min_us;
    std::vector<long int> m_led_max_us;

    this->declare_parameter("led_ch_list", m_led_ch_list);
    this->get_parameter("led_ch_list", m_led_ch_list);

    this->declare_parameter("led_topic_list", m_led_topic_list);
    this->get_parameter("led_topic_list", m_led_topic_list);

    this->declare_parameter("led_min_us", m_led_min_us);
    this->get_parameter("led_min_us", m_led_min_us);

    this->declare_parameter("led_max_us", m_led_max_us);
    this->get_parameter("led_max_us", m_led_max_us);

    this->declare_parameter("led_init_us", m_led_init_us);
    this->get_parameter("led_init_us", m_led_init_us);


    
    //servo params
    std::vector<long int> m_servo_ch_list;
    std::vector<std::string> m_servo_topic_list;
    std::vector<long int> m_servo_min_us;
    std::vector<long int> m_servo_max_us;
    std::vector<long int> m_servo_center_us;

    this->declare_parameter("servo_ch_list", m_servo_ch_list);
    this->get_parameter("servo_ch_list", m_servo_ch_list);

    this->declare_parameter("servo_topic_list", m_servo_topic_list);
    this->get_parameter("servo_topic_list", m_servo_topic_list);

    this->declare_parameter("servo_min_us", m_servo_min_us);
    this->get_parameter("servo_min_us", m_servo_min_us);

    this->declare_parameter("servo_max_us", m_servo_max_us);
    this->get_parameter("servo_max_us", m_servo_max_us);

    this->declare_parameter("servo_center_us", m_servo_center_us);
    this->get_parameter("servo_center_us", m_servo_center_us);
    
    //Notify the MCU
    if(m_mcu_installed)
    {

        printf("Wake up MCU\r\n");
        mcu_heartbeat();
        sleep(1);
        heart_beat_timer = this->create_wall_timer(
            std::chrono::milliseconds(500),
            std::bind(&PwmDriver::mcu_heartbeat, this)
            );
        sleep(1);
    }


    //declare subscriptions
    for (int i =0; i< (int)m_thruster_ch_list.size(); i++)
    {
        thruster_t t; 
        t.index = i;
        t.channel = m_thruster_ch_list[i];
        t.topic_name =  m_thruster_topic_list[i];
        t.min_us = m_thruster_min_us[i];
        t.max_us = m_thruster_max_us[i];
        t.direction = m_thruster_direction[i];
        t.sub_ = this->create_subscription<std_msgs::msg::Float64>(t.topic_name, 
                                                                   10, 
                                                                   [this, i](const std_msgs::msg::Float64::SharedPtr msg){
                                                                    this->f_thruster_callback(msg, i);
                                                                    }
                                                                    );
        pca.set_pwm_ms(t.channel, m_thruster_init_us[i]/1000.00 + m_pwm_ms_bias);
        thrusters.push_back(t);
        sleep(1);
        printf("Thruster: %s initialized\r\n", t.topic_name.c_str());
    }

    for (int i =0; i< (int)m_led_ch_list.size(); i++)
    {
        led_t t; 
        t.index = i;
        t.channel = m_led_ch_list[i];
        t.topic_name =  m_led_topic_list[i];
        t.min_us = m_led_min_us[i];
        t.max_us = m_led_max_us[i];
        t.sub_ = this->create_subscription<std_msgs::msg::Float64>(t.topic_name, 
                                                                   10, 
                                                                   [this, i](const std_msgs::msg::Float64::SharedPtr msg){
                                                                    this->f_led_callback(msg, i);
                                                                    }
                                                                    );
        pca.set_pwm_ms(t.channel, m_led_init_us[i]/1000.0 + m_pwm_ms_bias);
        leds.push_back(t);
        sleep(1);
    }

    // Declare subscriptions for servos
    for (int i = 0; i < m_servo_ch_list.size(); i++)
    {
        servo_t t;
        t.index = i;
        t.channel = m_servo_ch_list[i];
        t.topic_name = m_servo_topic_list[i];
        t.min_us = m_servo_min_us[i];
        t.max_us = m_servo_max_us[i];
        t.center_us = m_servo_center_us[i];
        t.sub_ = this->create_subscription<std_msgs::msg::Float64>(t.topic_name, 
                                                                    10, 
                                                                   [this, i](const std_msgs::msg::Float64::SharedPtr msg){
                                                                    this->f_servo_callback(msg, i);
                                                                    }
                                                                    );
        pca.set_pwm_ms(t.channel, t.center_us / 1000.0 + m_pwm_ms_bias);
        servos.push_back(t);
        sleep(1);
    }


    //timer for safety check
    safety_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(2000),
        std::bind(&PwmDriver::safety_check, this)
      );


    rclcpp::on_shutdown(std::bind(&PwmDriver::onShutdown, this));
    RCLCPP_INFO(this->get_logger(), "PWM Channels initialization done, motor ready!");
    last_command_time_ = this->get_clock()->now().seconds();
}


void PwmDriver::onShutdown()
{
    // running_ = false;

    // Set all used pwm channel to initial value on exit
    RCLCPP_INFO(this->get_logger(), "PWM driver shutting down");
    for (int i = 0; i < m_thruster_ch_list.size(); i++)
    {
        thruster_t t;
        t.index = i;
        t.channel = m_thruster_ch_list[i];
        pca.set_pwm_ms(t.channel, m_thruster_init_us[i] / 1000.0 + m_pwm_ms_bias);
    }

    for (int i = 0; i < m_led_ch_list.size(); i++)
    {
        led_t t;
        t.index = i;
        t.channel = m_led_ch_list[i];
        pca.set_pwm_ms(t.channel, m_led_init_us[i]/1000.0 + m_pwm_ms_bias);

    }

    close(i2c_file_);
}

void PwmDriver::f_thruster_callback(const std_msgs::msg::Float64::SharedPtr msg, int i)
{
    //scale it
    last_command_time_ = this->get_clock()->now().seconds();
    if(msg->data >= -1.0 && msg->data<=1.0)
    {
        float a = (thrusters[i].max_us - thrusters[i].min_us)/2.0;
        float b = (thrusters[i].max_us + thrusters[i].min_us)/2.0;
        //pwm = a *msg->data + b
        // b= (min+max)/2
        // a = (max-min)/2
        double u = (a *thrusters[i].direction * msg->data + b)/1000.0 + m_pwm_ms_bias;
        // printf("ch=%d, pwm=%lf\r\n",thrusters[i].channel, u-m_pwm_ms_bias);

        pca.set_pwm_ms(thrusters[i].channel, u);
    }
    else
    {
        printf("input out of range\r\n");
    }

}


void PwmDriver::f_led_callback(const std_msgs::msg::Float64::SharedPtr msg, int i)
{
   //scale it
    if(msg->data >= 0.0 && msg->data<=1.0)
    {
    float a = (leds[i].max_us - leds[i].min_us);
    float b = leds[i].min_us;
    //pwm = a *msg->data + b
    // b= min
    // a = max-min
    double u = (a * msg->data + b)/1000.0 + m_pwm_ms_bias;
    // printf("ch=%d, pwm=%lf\r\n",leds[i].channel, u-m_pwm_ms_bias);

    pca.set_pwm_ms(leds[i].channel, u);
    }
    else
    {
        printf("input out of range\r\n");
    }

}


void PwmDriver::f_servo_callback(const std_msgs::msg::Float64::SharedPtr msg, int i)
{
   //scale it
    if(msg->data >= -1.0 && msg->data<=1.0)
    {
        float a = (servos[i].max_us - servos[i].min_us) / 2.0;
        float b = (servos[i].max_us + servos[i].min_us) / 2.0;
        double u = (a * msg->data + b) / 1000.0 + m_pwm_ms_bias;
        // printf("ch=%d, pwm=%lf\r\n", servos[i].channel, u - m_pwm_ms_bias);
        pca.set_pwm_ms(servos[i].channel, u);
    }
    else
    {
        printf("input out of range\r\n");
    }

}


void PwmDriver::safety_check()
{
    if (this->get_clock()->now().seconds() - last_command_time_ > m_no_cmd_timeout)
    {
        // Set servos to neutral position
        for (int i = 0; i < m_thruster_ch_list.size(); i++)
        {
            thruster_t t;
            t.index = i;
            t.channel = m_thruster_ch_list[i];
            pca.set_pwm_ms(t.channel, m_thruster_init_us[i] / 1000.0 + m_pwm_ms_bias);
        }
        // printf("No command timeout set to 0\n");
    }
}

void PwmDriver::mcu_heartbeat()
{
    char heartbeat = 'H';
    if (write(i2c_file_, &heartbeat, 1) != 1)
    {
        perror("Failed to write to the i2c bus");
    }
    else
    {
        // printf("Heartbeat sent\n");
    }
    
}