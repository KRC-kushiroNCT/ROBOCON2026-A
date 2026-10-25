#include <memory>
#include <vector>
#include <algorithm>
#include <cmath> // std::abs, std::sin, std::cos
#include <array>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

using namespace std::chrono_literals;

class OmniNode : public rclcpp::Node
{
public:
    OmniNode() 
    : Node("omni_node"), 
      target_rpms_{0.0f, 0.0f, 0.0f, 0.0f},
      current_rpms_{0.0f, 0.0f, 0.0f, 0.0f},
      motor_controllers_{
          MotorController{0.23f, 0.78f, 0.0f}, // Motor 0 (足回り 1台目)
          MotorController{0.23f, 0.78f, 0.0f}, // Motor 1 (足回り 2台目)
          MotorController{0.23f, 0.78f, 0.0f}, // Motor 2 (足回り 3台目)
          MotorController{0.23f, 0.78f, 0.0f}  // Motor 3 (足回り 4台目)
      }
    {
        // Joyサブスクライバ（目標値の更新）
        joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "joy", 10, std::bind(&OmniNode::joy_callback, this, std::placeholders::_1));

        // 現在のRPM受け取りサブスクライバ
        rpm_sub_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
            "/all_motor_rpms", 10, std::bind(&OmniNode::rpm_callback, this, std::placeholders::_1));

        // モーター指令値パブリッシャー
        publisher_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("motor_speeds", 10);

        // 一定周期でPI制御を回すタイマー (20ms周期 / 50Hz)
        control_timer_ = this->create_wall_timer(
            20ms, std::bind(&OmniNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "Omni Node with Individual Motor PI Control has been started.");
    }

private:
    // モーターごとの制御状態をまとめる構造体
    struct MotorController {
        float kp;
        float ki;
        float integral_error;
    };

    // デッドゾーン適用関数
    float apply_deadzone(float val, float threshold) const
    {
        if (std::abs(val) < threshold) {
            return 0.0f;
        }
        if (val > 0.0f) {
            return (val - threshold) / (1.0f - threshold);
        } else {
            return (val + threshold) / (1.0f - threshold);
        }
    }

    // ジョイスティック入力から「目標RPM」を計算
    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg)
    {
        if (msg->axes.size() < 3) {
            RCLCPP_WARN(this->get_logger(), "Joy message axes size is too small.");
            return;
        }

        float raw_x   = msg->axes[0];  // 左右
        float raw_y   = msg->axes[1];  // 前後
        float raw_yaw = msg->axes[2];  // 旋回

        const float deadzone = 0.3f;
        float vx    = apply_deadzone(raw_x, deadzone);
        float vy    = apply_deadzone(raw_y, deadzone);
        float omega = apply_deadzone(raw_yaw, deadzone);

        const std::array<double, 4> alphas = {
            M_PI_4,       // 車輪 0
            3.0 * M_PI_4, // 車輪 1
            5.0 * M_PI_4, // 車輪 2
            7.0 * M_PI_4  // 車輪 3
        };
        
        const double L = 0.5;  // 車体中心から車輪までの距離 [m]
        const double r = 0.05; // 車輪の半径 [m]

        for (int i = 0; i < 4; ++i) {
            double u_i = vx * std::sin(alphas[i]) + vy * std::cos(alphas[i]) + L * omega;
            double rpm = (60.0 * u_i) / (2.0 * M_PI * r);

            // 目標RPMを -230.0 〜 230.0 に制限する
            target_rpms_[i] = std::clamp(static_cast<float>(rpm), -230.0f, 230.0f);
        }
    }

    // モーターからのフィードバックRPMを受け取る
    void rpm_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        // 0番目は足回りのものではないため、1〜4番目（インデックス 1〜4）を使用する
        if (msg->data.size() < 5) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, 
                                 "all_motor_rpms message requires at least 5 elements (index 1-4 for legs).");
            return;
        }

        for (int i = 0; i < 4; ++i) {
            current_rpms_[i] = msg->data[i + 1]; // インデックス1, 2, 3, 4 を取得
        }
    }

    // 一定周期で呼ばれるPI制御ループ
    // 一定周期で呼ばれるPI制御ループ
    void control_loop()
    {
        const float dt = 0.02f; // タイマー周期（20ms = 0.02s）
        std::vector<float> control_outputs(4, 0.0f);

        for (int i = 0; i < 4; ++i) {
            // 1. 偏差（エラー）の計算
            float error = target_rpms_[i] - current_rpms_[i];

            // 2. 偏差の積分（Temp更新）
            float temp_integral = motor_controllers_[i].integral_error + error * dt;

            // 3. hassyaの記述スタイルをベースにPI制御量を1つの式で計算
            float output = (error * motor_controllers_[i].kp) + (temp_integral * motor_controllers_[i].ki);

            // 4. クランプ処理 (-100 〜 100 に制限) ＆ アンチワインドアップ
            float clamped_output = std::clamp(output, -100.0f, 100.0f);

            // 飽和していない場合のみ積分値を更新
            if (output == clamped_output) {
                motor_controllers_[i].integral_error = temp_integral;
            }

            // 目標値がほぼ0で停止しているときは積分値をリセット
            if (std::abs(target_rpms_[i]) < 1.0f && std::abs(current_rpms_[i]) < 5.0f) {
                motor_controllers_[i].integral_error = 0.0f;
            }

            control_outputs[i] = clamped_output;
        }

        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "\n[Motor 0] Target: %6.1f | Current: %6.1f\n"
            "[Motor 1] Target: %6.1f | Current: %6.1f\n"
            "[Motor 2] Target: %6.1f | Current: %6.1f\n"
            "[Motor 3] Target: %6.1f | Current: %6.1f",
            target_rpms_[0], current_rpms_[0],
            target_rpms_[1], current_rpms_[1],
            target_rpms_[2], current_rpms_[2], // ※もし変数名が違ったら current_rpms_[2] にしてください
            target_rpms_[3], current_rpms_[3]
        );

        // --- 送信 ---
        auto out_msg = std_msgs::msg::Float32MultiArray();
        out_msg.data = control_outputs;
        publisher_->publish(out_msg);
    }

    // ROS 2 インターフェース
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr rpm_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    // 内部状態保持用の変数
    std::array<float, 4> target_rpms_;
    std::array<float, 4> current_rpms_;
    
    // モーターごとの制御器リスト（インデックス 0〜3）
    std::array<MotorController, 4> motor_controllers_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OmniNode>());
    rclcpp::shutdown();
    return 0;
}