// IM920s 代替通信: 受信側（ロボット側）
//
//   ros2 run im920s_bridge im920s_rx --ros-args -p port:=/dev/ttyUSB0
//
// 切り替え器: Wi-Fi で届く /joy・/slider_value と IM920s の値のうち、使用中の方だけを
// /joy_mux・/slider_value_mux に流す（二重に届かない）。ロボットのノードはリマップして読む:
//   ros2 run robot2026 hassya_node --ros-args -r /joy:=/joy_mux -r /slider_value:=/slider_value_mux
//
// どちらを使うか: 送信側の判断（パケットのフラグ）に従う。念のため受信側でも、
// Wi-Fi の合図(/im920s/ping)が wifi_timeout 途切れたら IM920s にする（"wifi" 固定のときを除く）
//
// 通信が切れたときの停止（遅延だけなら止めない）:
//   - Wi-Fi が切れた（合図が wifi_timeout 届かない）→ 全部止める（"im920s" 固定中を除く）
//   - IM920s を使っているときに IM920s が切れた（timeout 届かない）→ 全部止める
//   - 止める = 全部0の /joy（header.frame_id = "stop"）を流し、以後の操作を受け付けない
//   - 操作する人がスティック（release_axes）とボタンを全部離したら、使用中の経路で再開
//   - hassya_node の発射モーター(M1)はボタンでオン/オフを覚えているので、全部0では止まらない。
//     止めている間に /motor_speeds2 で M1 が回っていたら、ボタン1を代わりに「押して離す」
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "im920s_bridge/common.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/u_int32.hpp"

using namespace im920s_bridge;
using namespace std::chrono_literals;

class RxNode : public rclcpp::Node
{
public:
  RxNode()
  : Node("im920s_rx")
  {
    const auto port = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    const int baud = declare_parameter<int>("baud", 19200);
    timeout_ = declare_parameter<double>("timeout", 1.0);             // IM920s の受信が途切れたと判断する時間[秒]
    wifi_timeout_ = declare_parameter<double>("wifi_timeout", 0.5);   // Wi-Fi の合図が途切れたと判断する時間[秒]
    recover_ = declare_parameter<double>("recover", 2.0);             // IM920s が切れたあと、Wi-Fi へ移るまで[秒]
    n_buttons_ = declare_parameter<int>("buttons", 16);               // 配信するボタンの数
    const auto release = declare_parameter<std::string>("release_axes", "0,1,2");  // 再開判定で見る軸
    const auto m1_topic = declare_parameter<std::string>("m1_topic", "/motor_speeds2");  // 空なら M1 を止めない
    m1_index_ = declare_parameter<int>("m1_index", 0);     // そのトピックの何番目が M1 か
    m1_button_ = declare_parameter<int>("m1_button", 1);   // M1 をオン/オフするボタン（-1 で無効）
    const auto slider_topic = declare_parameter<std::string>("slider_topic", "/slider_value");
    const auto joy_topic = declare_parameter<std::string>("joy_topic", "/joy");
    const auto out_slider = declare_parameter<std::string>("out_slider_topic", "/slider_value_mux");
    const auto out_joy = declare_parameter<std::string>("out_joy_topic", "/joy_mux");
    const auto ping_topic = declare_parameter<std::string>("ping_topic", "/im920s/ping");
    const auto pong_topic = declare_parameter<std::string>("pong_topic", "/im920s/pong");

    std::stringstream ss(release);
    for (std::string tok; std::getline(ss, tok, ','); ) {
      if (tok.find_first_not_of(" ") != std::string::npos) {release_axes_.push_back(std::stoi(tok));}
    }
    n_btns_ = std::max(n_buttons_, 13);   // hassya_node は buttons[12] まで読む
    im_ = std::make_unique<Im920s>(port, baud, get_logger());
    started_ = now_sec();

    pub_slider_ = create_publisher<std_msgs::msg::Float32>(out_slider, 10);
    pub_joy_ = create_publisher<sensor_msgs::msg::Joy>(out_joy, 10);
    pub_pong_ = create_publisher<std_msgs::msg::UInt32>(pong_topic, rclcpp::SensorDataQoS());
    sub_joy_ = create_subscription<sensor_msgs::msg::Joy>(
      joy_topic, 10, [this](sensor_msgs::msg::Joy::SharedPtr m) {on_wifi_joy(m);});
    sub_slider_ = create_subscription<std_msgs::msg::Float32>(
      slider_topic, 10, [this](std_msgs::msg::Float32::SharedPtr m) {on_wifi_slider(m);});
    sub_ping_ = create_subscription<std_msgs::msg::UInt32>(
      ping_topic, rclcpp::SensorDataQoS(), [this](std_msgs::msg::UInt32::SharedPtr m) {
        last_ping_ = now_sec();
        pub_pong_->publish(*m);   // すぐ返す（送信側が往復時間を測る）
      });
    if (!m1_topic.empty()) {
      sub_m1_ = create_subscription<std_msgs::msg::Float32MultiArray>(
        m1_topic, 10, [this](std_msgs::msg::Float32MultiArray::SharedPtr m) {
          if (static_cast<int>(m->data.size()) > m1_index_) {
            m1_value_ = m->data[m1_index_];
            m1_time_ = now_sec();
          }
        });
    }

    reader_ = std::thread([this] {loop();});
    timers_.push_back(create_wall_timer(50ms, [this] {check();}));
    timers_.push_back(create_wall_timer(5s, [this] {report();}));
    RCLCPP_INFO(get_logger(), "受信開始 %s %dbps  Wi-Fi(%s, %s) / IM920s → %s, %s",
      port.c_str(), baud, joy_topic.c_str(), slider_topic.c_str(), out_joy.c_str(), out_slider.c_str());
    RCLCPP_INFO(get_logger(), "ロボットのノードは --ros-args -r %s:=%s -r %s:=%s を付けて起動してください",
      joy_topic.c_str(), out_joy.c_str(), slider_topic.c_str(), out_slider.c_str());
  }

  ~RxNode() override
  {
    running_ = false;
    if (reader_.joinable()) {reader_.join();}
  }

private:
  // Wi-Fi で届いた値: Wi-Fi を使っている間だけそのまま出力へ流す（止めている間は流さない）
  void on_wifi_joy(sensor_msgs::msg::Joy::SharedPtr m)
  {
    if (m->header.frame_id == FRAME_ID || m->header.frame_id == STOP_FRAME_ID) {return;}
    std::lock_guard<std::mutex> lk(mtx_);
    wifi_joy_ = m;
    wifi_joy_time_ = now_sec();
    n_axes_ = std::max(n_axes_, m->axes.size());
    n_btns_ = std::max(n_btns_, static_cast<int>(m->buttons.size()));
    if (!active_.value_or(false) && !stopped_) {pub_joy_->publish(*m);}
  }

  void on_wifi_slider(std_msgs::msg::Float32::SharedPtr m)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    wifi_slider_ = m;
    if (!active_.value_or(false)) {pub_slider_->publish(*m);}
  }

  // IM920s の受信（別スレッド）
  void loop()
  {
    while (running_ && rclcpp::ok()) {
      for (const auto & line : im_->lines(0.2)) {
        auto data = parse_rx_line(line);
        if (!data) {continue;}
        auto pkt = decode(*data);
        if (pkt) {on_packet(*pkt);}
      }
    }
  }

  void on_packet(Packet p)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (last_seq_) {dropped_ += static_cast<uint8_t>(p.seq - *last_seq_ - 1);}
    last_seq_ = p.seq;
    last_rx_ = now_sec();
    ++count_;
    p.buttons.resize(static_cast<size_t>(n_buttons_), 0);
    n_axes_ = std::max(n_axes_, p.axes.size());
    latest_ = p;
    if (radio_lost_) {
      radio_lost_ = false;
      RCLCPP_INFO(get_logger(), "IM920s 受信再開");
    }
    update_active();
    if (active_.value_or(false) && !stopped_) {publish_latest();}
  }

  // IM920s の値を配信すべきか
  bool should_use_radio(double now) const
  {
    const bool ping_bad = last_ping_ == 0.0 ? now - started_ > STARTUP_GRACE
      : now - last_ping_ > wifi_timeout_;
    if (latest_ && latest_->select == WIFI) {return false;}
    if (latest_ && now - last_rx_ < timeout_) {
      if (latest_->use_radio) {return true;}   // 送信側の判断（手動 or 遅延・切断）
      return ping_bad;   // 念のため受信側でも、Wi-Fi の合図が途切れたら IM920s に切り替える
    }
    // IM920s が途切れている（送信側の判断が届かない）
    if (latest_ && latest_->select == IM920S) {
      return true;   // 固定中は IM920s のまま →「IM920s が切れた」で止まる
    }
    if (active_.value_or(false)) {
      // 自動で IM920s を使っていた → 止めたまま。IM920s が切れてから、
      // Wi-Fi の合図が recover 秒続けて届いていたら Wi-Fi へ（再開は全部離してから）
      if (!ping_good_since_) {return true;}
      return now - std::max(*ping_good_since_, radio_cut_time_) < recover_;
    }
    return ping_bad;
  }

  void update_active()
  {
    const double now = now_sec();
    if (last_ping_ == 0.0 && !latest_ && now - started_ < STARTUP_GRACE) {return;}
    const bool active = should_use_radio(now);
    if (active_ && *active_ == active) {return;}
    active_ = active;
    if (active) {
      RCLCPP_WARN(get_logger(), "IM920s の値を配信します（選択:%s）",
        latest_ ? select_name(latest_->select) : "?");
    } else {
      RCLCPP_INFO(get_logger(), "IM920s からの配信を停止（Wi-Fi のデータを使用）");
      // Wi-Fi に戻った瞬間に、Wi-Fi の最新の値を流し直す
      if (wifi_joy_ && !stopped_) {pub_joy_->publish(*wifi_joy_);}
      if (wifi_slider_) {pub_slider_->publish(*wifi_slider_);}
    }
  }

  void publish_latest()
  {
    std_msgs::msg::Float32 s;
    s.data = static_cast<float>(latest_->slider);
    pub_slider_->publish(s);
    publish_joy(latest_->axes, latest_->buttons, FRAME_ID);
  }

  void publish_joy(const std::vector<float> & axes, const std::vector<int> & buttons, const char * frame)
  {
    sensor_msgs::msg::Joy m;
    m.header.stamp = now();
    m.header.frame_id = frame;
    m.axes = axes;
    m.buttons.assign(buttons.begin(), buttons.end());
    pub_joy_->publish(m);
  }

  // --- 通信が切れたときの停止と再開 ---
  void stop(const std::string & reason, double now)
  {
    if (!stopped_) {
      stopped_ = true;
      RCLCPP_WARN(get_logger(), "%s → すべての動作を停止（スティックとボタンを全部離すと再開）", reason.c_str());
    }
    publish_stop(now);
  }

  void publish_stop(double now, int press = -1)
  {
    std::vector<int> buttons(static_cast<size_t>(n_btns_), 0);
    if (press >= 0 && press < n_btns_) {buttons[static_cast<size_t>(press)] = 1;}
    publish_joy(std::vector<float>(n_axes_, 0.0f), buttons, STOP_FRAME_ID);
    last_stop_pub_ = now;
  }

  // 止めている間、M1 が回っていたら、ボタンを代わりに「押して離す」（押すたびにオン/オフ）。
  // 回っていると確認できたときだけ押すので、止まっている M1 を回してしまうことはない
  void stop_m1(double now)
  {
    if (now - m1_time_ > 0.5) {
      if (!m1_warned_) {
        m1_warned_ = true;
        RCLCPP_WARN(get_logger(), "M1 の状態（/motor_speeds2）が届かないので、M1 は止められません");
      }
      return;
    }
    if (std::abs(m1_value_) > 0.01f && now - m1_last_press_ > 0.5) {
      m1_last_press_ = now;
      publish_stop(now, m1_button_);   // 押す
      publish_stop(now);               // 離す
      RCLCPP_WARN(get_logger(), "M1 が回っていたので、ボタン%dを押して止めました", m1_button_);
    }
  }

  // 使用中の経路が生きていて、操作する人が全部離していたら再開する
  void try_release(double now)
  {
    std::vector<float> axes;
    std::vector<int> buttons;
    const bool radio = active_.value_or(false);
    if (radio) {
      if (!latest_ || now - last_rx_ > timeout_) {return;}
      axes = latest_->axes;
      buttons = latest_->buttons;
    } else {
      if (wifi_cut_ || !wifi_joy_ || now - wifi_joy_time_ > 0.5) {return;}
      axes = wifi_joy_->axes;
      buttons.assign(wifi_joy_->buttons.begin(), wifi_joy_->buttons.end());
    }
    // スティック（release_axes の軸）が中央、ボタンが全部離されていれば再開
    // （トリガーの軸は離した状態で 1.0 になるゲームパッドがあるので見ない）
    for (int i : release_axes_) {
      if (i >= 0 && static_cast<size_t>(i) < axes.size() && std::abs(axes[static_cast<size_t>(i)]) >= DEADZONE) {
        return;
      }
    }
    for (int b : buttons) {
      if (b) {return;}
    }
    stopped_ = false;
    RCLCPP_INFO(get_logger(), "操作を再開（%s、全部離したのを確認）", radio ? "IM920s" : "Wi-Fi");
    if (radio) {
      publish_latest();
    } else {
      pub_joy_->publish(*wifi_joy_);
    }
  }

  void check()
  {
    const double now = now_sec();
    std::lock_guard<std::mutex> lk(mtx_);
    // Wi-Fi が切れた（合図が届かない）と判断したら、IM920s 固定のとき以外は全部止める
    // （遅延だけなら合図は遅れて届き続けるので止めない）
    const bool cut = last_ping_ > 0.0 && now - last_ping_ > wifi_timeout_;
    if (last_ping_ > 0.0 && !cut) {
      if (!ping_good_since_) {ping_good_since_ = now;}
    } else {
      ping_good_since_.reset();
    }
    if (cut && !wifi_cut_) {
      wifi_cut_ = true;
      const int sel = latest_ ? latest_->select : AUTO;
      if (sel != IM920S) {
        stop("Wi-Fi が切れた", now);
      } else {
        RCLCPP_WARN(get_logger(), "Wi-Fi が切れた（IM920s 固定中なので止めない）");
      }
    } else if (!cut && wifi_cut_) {
      wifi_cut_ = false;
      RCLCPP_INFO(get_logger(), "Wi-Fi の合図が戻った");
    }

    // IM920s を使っているときに IM920s が切れたと判断したら、全部止める
    // （経路の切り替えより先に判断する。先に Wi-Fi へ切り替わると止まらないため）
    if (active_.value_or(false) && last_rx_ > 0.0 && !radio_lost_ && now - last_rx_ > timeout_) {
      radio_lost_ = true;
      radio_cut_time_ = now;
      char b[64];
      std::snprintf(b, sizeof(b), "IM920s が切れた（%.1f秒受信なし）", timeout_);
      stop(b, now);
    }

    const bool was = active_.value_or(false);
    update_active();
    if (active_.value_or(false) && !was && !stopped_ && latest_ && now - last_rx_ < timeout_) {
      publish_latest();   // 切り替わった瞬間に最新の値を流す
    }

    // 止めている間: 念のため停止を流し続け、全部離したら再開
    if (stopped_) {
      if (now - last_stop_pub_ > 0.5) {publish_stop(now);}
      if (m1_button_ >= 0 && sub_m1_) {stop_m1(now);}
      try_release(now);
    }
  }

  void report()
  {
    std::lock_guard<std::mutex> lk(mtx_);
    RCLCPP_INFO(get_logger(), "使用中:%s  選択:%s  IM920s 受信 %d 欠落 %d%s",
      active_.value_or(false) ? "IM920s" : "Wi-Fi", latest_ ? select_name(latest_->select) : "?",
      count_, dropped_, stopped_ ? "  【停止中】" : "");
  }

  std::unique_ptr<Im920s> im_;
  double timeout_, wifi_timeout_, recover_;
  int n_buttons_, n_btns_;
  size_t n_axes_ = 3;   // 止めるときの /joy の大きさ（omni_node は軸3本以上が必要）
  std::vector<int> release_axes_;
  int m1_index_, m1_button_;
  double started_ = 0.0;

  std::mutex mtx_;
  std::thread reader_;
  std::atomic<bool> running_ {true};

  sensor_msgs::msg::Joy::SharedPtr wifi_joy_;          // Wi-Fi で最後に届いた /joy
  std_msgs::msg::Float32::SharedPtr wifi_slider_;     // Wi-Fi で最後に届いた /slider_value
  double wifi_joy_time_ = 0.0;
  std::optional<Packet> latest_;                       // IM920s で最後に受け取ったパケット
  double last_rx_ = 0.0;                               // IM920s で最後に受け取った時刻
  std::atomic<double> last_ping_ {0.0};                // Wi-Fi の合図を最後に受け取った時刻
  std::optional<bool> active_;                         // IM920s の値を配信しているか（nullopt = 起動直後で不明）
  std::optional<double> ping_good_since_;              // Wi-Fi の合図が途切れずに届き始めた時刻
  double radio_cut_time_ = 0.0;                        // 使用中の IM920s が切れたと判断した時刻
  bool radio_lost_ = false;
  bool wifi_cut_ = false;
  bool stopped_ = false;                               // 通信が切れて「全部止めた」状態か
  double last_stop_pub_ = 0.0;
  float m1_value_ = 0.0f;
  double m1_time_ = 0.0;
  double m1_last_press_ = 0.0;
  bool m1_warned_ = false;
  std::optional<uint8_t> last_seq_;
  int count_ = 0;
  int dropped_ = 0;

  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_slider_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr pub_joy_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr pub_pong_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_joy_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_slider_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_ping_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_m1_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<RxNode> node;
  try {
    node = std::make_shared<RxNode>();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("im920s_rx"), "エラー: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
