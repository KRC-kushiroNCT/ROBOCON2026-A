#include <memory>
#include <vector>
#include <chrono> 
#include <fcntl.h>   // open
#include <unistd.h>  // write, close
#include <termios.h> // termios

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float32.hpp"         
#include "std_msgs/msg/float32_multi_array.hpp" 

using namespace std::chrono_literals;

class ButtonMotorNode : public rclcpp::Node
{
public:
    ButtonMotorNode() : Node("hassya_node")
    {
        // --- シリアルポートの初期化 (例: /dev/ttyUSB0, ボーレート 115200) ---
        // ※環境に合わせて /dev/ttyUSB0 や /dev/ttyACM0 に変更してください
        // ポートは起動時に -p serial_port:=... で変えられる（指定しなければ /dev/ttyUSB2）
        const std::string serial_port = this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB2");
        serial_fd_ = open(serial_port.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
        if (serial_fd_ == -1) {
            RCLCPP_WARN(this->get_logger(), "Failed to open serial port %s!", serial_port.c_str());
        } else {
            struct termios options;
            tcgetattr(serial_fd_, &options);
            cfsetispeed(&options, B115200);
            cfsetospeed(&options, B115200);
            options.c_cflag |= (CLOCAL | CREAD);
            options.c_cflag &= ~PARENB;
            options.c_cflag &= ~CSTOPB;
            options.c_cflag &= ~CSIZE;
            options.c_cflag |= CS8;
            tcsetattr(serial_fd_, TCSANOW, &options);
            RCLCPP_INFO(this->get_logger(), "Serial port %s opened successfully.", serial_port.c_str());
        }

        // ジョイスティックの購読
        subscription_joy_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "joy", 10, std::bind(&ButtonMotorNode::joy_callback, this, std::placeholders::_1));

        // スライダートピックの購読
        subscription_slider_ = this->create_subscription<std_msgs::msg::Float32>(
            "slider_value", 10, std::bind(&ButtonMotorNode::slider_callback, this, std::placeholders::_1));

        // モーターRPMセンサー情報の購読
        subscription_sensor_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/all_motor_rpms", 10, std::bind(&ButtonMotorNode::sensor_callback, this, std::placeholders::_1));

        // モーター速度の配信
        publisher_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("motor_speeds2", 10);

        // 10ms (0.01秒) ごとの制御ループタイマー
        timer_ = this->create_wall_timer(
            10ms, std::bind(&ButtonMotorNode::control_loop_callback, this));

        motor_running_ = false;
        last_button_state_ = 0;
        last_button2_state_ = 0;
        servo_toggle_state_ = false;
        current_slider_value_ = 0.0f;
        current_actual_rpm_ = 0.0f;
        target_rpm_ = 0.0f;
        error_integral_ = 0.0f;
        prev_error_ = 0.0f;
        
        m2_target_speed_ = 0.0f;
        m3_target_speed_ = 0.0f;
    }

    ~ButtonMotorNode()
    {
        if (serial_fd_ != -1) {
            close(serial_fd_);
        }
    }

private:
    void slider_callback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        current_slider_value_ = msg->data;
    }

    void sensor_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        if (msg->data.size() < 1) {
            RCLCPP_WARN(this->get_logger(), "Received data is empty.");
            return;
        }
        current_actual_rpm_ = msg->data.at(0); 
    }

    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
    {
        if (msg->buttons.size() < 3) {
            RCLCPP_WARN(this->get_logger(), "Joy message buttons size is too small.");
            return;
        }

        // --- 1. モーター起動・停止ボタン (index 1) ---
        int current_button0_state = msg->buttons[1];
        if (last_button_state_ == 0 && current_button0_state == 1) {
            motor_running_ = !motor_running_;
            
            if (motor_running_) {
                target_rpm_ = current_slider_value_ * (3200.0f / 100.0f);
                error_integral_ = 0.0f; 
                prev_error_ = 0.0f;
                RCLCPP_INFO(this->get_logger(), "Motor 1 STARTED (Target: %.1f RPM)", target_rpm_);
            } else {
                RCLCPP_INFO(this->get_logger(), "Motor 1 STOPPED");
            }
        }
        last_button_state_ = current_button0_state;

        // --- 2. 【追加】サーボ制御用ボタン (index 2) のトグル処理 & シリアル送信 ---
        int current_button2_state = msg->buttons[2];
        if (last_button2_state_ == 0 && current_button2_state == 1) {
            servo_toggle_state_ = !servo_toggle_state_; // 1回目: true, 2回目: false
            
            // 文字 't' をログに出力（もし文字として確認したい場合）
            RCLCPP_INFO(this->get_logger(), "Send character: t");

            // シリアルポート経由でESP32に文字 't' と改行を送信
            if (serial_fd_ != -1) {
                std::string data_str = "t\n"; // 文字 't' と改行文字
                write(serial_fd_, data_str.c_str(), data_str.length());
            }
        }
        last_button2_state_ = current_button2_state;

        // --- 3. その他のモーター制御 ---
        m3_target_speed_ = 0.0f;
        if (msg->buttons[11] == 1) {
            m3_target_speed_ = -45.0f;
        } else if (msg->buttons[12] == 1) {
            m3_target_speed_ = 15.0f;
        }

        m2_target_speed_ = 0.0f;
        if (msg->buttons[0] == 1) {
            m2_target_speed_ = 50.0f;
        } else if (msg->buttons[3] == 1) {
            m2_target_speed_ = -50.0f;
        }
    }

    void control_loop_callback()
    {
        float m1_target_speed = 0.0f;

        if (motor_running_) {
            float error = target_rpm_ - current_actual_rpm_;
            error_integral_ += error * 0.01f;
            float error_derivative = (error - prev_error_) / 0.01f;
            prev_error_ = error;

            const float Kp = 0.08f; 
            const float Ki = 0.08f;  
            const float Kd = 0.00f; // 必要に応じて調整してください

            m1_target_speed = (error * Kp) + (error_integral_ * Ki) + (error_derivative * Kd);
            //m1_target_speed = 100.0f;


            if (m1_target_speed > 100.0f) m1_target_speed = 100.0f;
            if (m1_target_speed < -100.0f)   m1_target_speed = -100.0f;

        } else {
            m1_target_speed = 0.0f;
            error_integral_ = 0.0f; 
            prev_error_ = 0.0f;
        }

        std::vector<float> motor_speeds = {m1_target_speed, m2_target_speed_, m3_target_speed_};
        auto out_msg = std_msgs::msg::Float32MultiArray();
        out_msg.data = motor_speeds;
        publisher_->publish(out_msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr subscription_joy_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr subscription_slider_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr subscription_sensor_; 
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;

    int serial_fd_;           // シリアル通信用ファイルディスクリプタ
    bool motor_running_;      
    int last_button_state_;   
    int last_button2_state_;
    bool servo_toggle_state_;
    float current_slider_value_;
    float current_actual_rpm_;  
    float target_rpm_;          
    float error_integral_;      
    float prev_error_;          // 微分項用の前回エラー

    float m2_target_speed_;
    float m3_target_speed_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ButtonMotorNode>());
    rclcpp::shutdown();
    return 0;
}