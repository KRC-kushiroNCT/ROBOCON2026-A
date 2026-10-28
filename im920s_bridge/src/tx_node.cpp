// IM920s 代替通信: 送信側（コントローラー側）
//
//   ros2 run im920s_bridge im920s_tx --ros-args -p port:=/dev/ttyUSB0
//
// - /slider_value(Float32) と /joy(Joy) の最新の状態を、一定周期で IM920s から送る
// - Wi-Fi(ROS) で /im920s/ping を 10Hz で送り、受信側の /im920s/pong で往復時間を測る
//   往復時間が rtt_limit を超える / 返事が wifi_timeout 途切れる → IM920s を使う
//   recover 秒続けて正常なら Wi-Fi に戻す。判断はパケットのフラグで受信側へ伝える
// - 判断が変わったら、次の周期を待たずにすぐ送る（前の送信から 0.2 秒はあける）
// - 手動切り替え: /comm_mode (String, latch: AUTO / WIFI_6GHZ / IM920S)
// - 状態は /im920s/status (String, JSON) で流す（スライダーのページ表示用）
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "im920s_bridge/common.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int32.hpp"

using namespace im920s_bridge;
using namespace std::chrono_literals;

class TxNode : public rclcpp::Node
{
public:
  TxNode()
  : Node("im920s_tx")
  {
    const auto port = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    const int baud = declare_parameter<int>("baud", 19200);
    period_ = declare_parameter<double>("period", 0.25);              // IM920s の送信周期[秒]（0.2以上）
    wifi_timeout_ = declare_parameter<double>("wifi_timeout", 0.5);   // Wi-Fi の返事が途切れたと判断する時間[秒]
    rtt_limit_ = declare_parameter<double>("rtt_limit", 0.3);         // これを超える往復時間で IM920s へ[秒]
    recover_ = declare_parameter<double>("recover", 2.0);             // 何秒続けて正常なら Wi-Fi に戻すか[秒]
    const auto sel = declare_parameter<std::string>("select", "auto");  // 起動時の選択
    const auto slider_topic = declare_parameter<std::string>("slider_topic", "/slider_value");
    const auto joy_topic = declare_parameter<std::string>("joy_topic", "/joy");
    const auto ping_topic = declare_parameter<std::string>("ping_topic", "/im920s/ping");
    const auto pong_topic = declare_parameter<std::string>("pong_topic", "/im920s/pong");
    const auto select_topic = declare_parameter<std::string>("select_topic", "/comm_mode");
    const auto status_topic = declare_parameter<std::string>("status_topic", "/im920s/status");

    if (period_ < MIN_INTERVAL) {
      throw std::runtime_error("period は 0.2 以上にしてください（IM920s の送信間隔の制限）");
    }
    select_ = parse_select(sel);
    if (select_ < 0) {throw std::runtime_error("select は auto / wifi / im920s のどれかにしてください");}
    port_ = port;
    im_ = std::make_unique<Im920s>(port, baud, get_logger());
    started_ = now_sec();

    sub_slider_ = create_subscription<std_msgs::msg::Float32>(
      slider_topic, 10, [this](std_msgs::msg::Float32::SharedPtr m) {slider_ = m->data;});
    sub_joy_ = create_subscription<sensor_msgs::msg::Joy>(
      joy_topic, 10, [this](sensor_msgs::msg::Joy::SharedPtr m) {on_joy(*m);});
    // ページは latch 付きで送るので、後から起動しても最後の選択を受け取れるようにする
    sub_select_ = create_subscription<std_msgs::msg::String>(
      select_topic, rclcpp::QoS(1).reliable().transient_local(),
      [this](std_msgs::msg::String::SharedPtr m) {on_select(m->data);});
    sub_pong_ = create_subscription<std_msgs::msg::UInt32>(
      pong_topic, rclcpp::SensorDataQoS(),
      [this](std_msgs::msg::UInt32::SharedPtr m) {on_pong(m->data);});
    pub_ping_ = create_publisher<std_msgs::msg::UInt32>(ping_topic, rclcpp::SensorDataQoS());
    pub_status_ = create_publisher<std_msgs::msg::String>(status_topic, 10);

    timers_.push_back(create_wall_timer(20ms, [this] {tick();}));
    timers_.push_back(create_wall_timer(100ms, [this] {ping();}));
    timers_.push_back(create_wall_timer(500ms, [this] {publish_status();}));
    timers_.push_back(create_wall_timer(5s, [this] {report();}));
    RCLCPP_INFO(get_logger(), "送信開始 %s %dbps 周期%.2fs  選択:%s  遅延の上限 %.0fms",
      port.c_str(), baud, period_, select_name(select_), rtt_limit_ * 1000);
  }

private:
  // --- 入力 ---
  void on_joy(const sensor_msgs::msg::Joy & m)
  {
    if (m.header.frame_id == FRAME_ID) {return;}   // 受信側が IM920s 経由で流したものは送り返さない
    axes_ = m.axes;
    buttons_.assign(m.buttons.begin(), m.buttons.end());
    if (latched_.size() < buttons_.size()) {latched_.resize(buttons_.size(), 0);}
    // 前回送信から今までに一度でも押されたボタンを覚える（短い押下を取りこぼさない）
    for (size_t i = 0; i < buttons_.size(); ++i) {
      if (buttons_[i]) {latched_[i] = 1;}
    }
  }

  void on_select(const std::string & data)
  {
    const int s = parse_select(data);
    if (s < 0) {
      RCLCPP_WARN(get_logger(), "選択 \"%s\" は不正（AUTO / WIFI_6GHZ / IM920S）", data.c_str());
      return;
    }
    if (s != select_) {
      select_ = s;
      RCLCPP_INFO(get_logger(), "手動切り替え → %s", select_name(s));
    }
    publish_status();
  }

  // --- Wi-Fi の遅延測定 ---
  void ping()
  {
    const double now = now_sec();
    ++ping_seq_;
    ping_sent_[ping_seq_] = now;
    for (auto it = ping_sent_.begin(); it != ping_sent_.end(); ) {
      it = (now - it->second > 5.0) ? ping_sent_.erase(it) : std::next(it);
    }
    std_msgs::msg::UInt32 m;
    m.data = ping_seq_;
    pub_ping_->publish(m);
    judge(now);
  }

  void on_pong(uint32_t seq)
  {
    auto it = ping_sent_.find(seq);
    if (it == ping_sent_.end()) {return;}
    const double now = now_sec();
    rtt_ = now - it->second;
    ping_sent_.erase(it);
    last_pong_ = now;
    last_answered_ = std::max(last_answered_, seq);
    judge(now);
  }

  void judge(double now)
  {
    std::string why;
    char b[64];
    if (last_pong_ == 0.0) {
      if (now - started_ > STARTUP_GRACE) {why = "返事なし";}   // 一度も返事がない
    } else {
      // 返事待ちの ping がどれだけ待たされているか（返事が届く前に遅延を見つける）
      double waiting = 0.0;
      auto it = ping_sent_.find(last_answered_ + 1);
      if (it != ping_sent_.end()) {waiting = now - it->second;}
      const double delay = std::max(rtt_.value_or(0.0), waiting);
      if (delay > rtt_limit_) {
        std::snprintf(b, sizeof(b), "遅延 %.0fms", delay * 1000);
        why = b;
      } else if (now - last_pong_ > wifi_timeout_) {
        why = "返事なし";
      }
    }
    if (!why.empty()) {
      good_since_.reset();
      if (!wifi_bad_) {
        wifi_bad_ = true;
        RCLCPP_WARN(get_logger(), "Wi-Fi 不調（%s）", why.c_str());
      }
    } else {
      if (!good_since_) {good_since_ = now;}
      if (wifi_bad_ && now - *good_since_ >= recover_) {
        wifi_bad_ = false;
        RCLCPP_INFO(get_logger(), "Wi-Fi 回復（遅延 %.0fms）", rtt_.value_or(0.0) * 1000);
      }
    }
  }

  bool use_radio() const
  {
    return select_ == IM920S || (select_ == AUTO && wifi_bad_);
  }

  // --- IM920s 送信 ---
  void tick()
  {
    // 通常は period ごと。切り替えの判断が変わったら、次の周期を待たずに送る
    // （ただし IM920s の制限で、前の送信から MIN_INTERVAL はあける）
    const double now = now_sec();
    judge(now);   // 遅延の判断も 0.02 秒ごとに行う（ping の周期を待たない）
    const double since = now - last_send_;
    const bool changed = !sent_use_radio_ || *sent_use_radio_ != use_radio();
    if (since >= period_ || (changed && since >= MIN_INTERVAL)) {send();}
  }

  void send()
  {
    std::vector<int> buttons(buttons_.size());
    for (size_t i = 0; i < buttons_.size(); ++i) {
      buttons[i] = (buttons_[i] || (i < latched_.size() && latched_[i])) ? 1 : 0;
    }
    const bool radio = use_radio();
    const auto pkt = encode(seq_, radio, select_, slider_, axes_, buttons);
    std::fill(latched_.begin(), latched_.end(), 0);
    const bool sent = im_->send(pkt);   // USB が抜けていれば送らない（差し直すと自動でつなぎ直す）
    last_send_ = now_sec();
    sent_use_radio_ = radio;
    ++seq_;
    if (sent) {
      for (const auto & line : im_->lines(0.05)) {
        if (line == "NG") {++ng_;}
      }
    }
  }

  // --- 状態表示 ---
  void publish_status()
  {
    std::string rtt = rtt_ ? std::to_string(std::lround(*rtt_ * 1000)) : "null";
    std_msgs::msg::String m;
    m.data = std::string("{\"select\": \"") + select_name(select_) +
      "\", \"active\": \"" + (use_radio() ? "im920s" : "wifi") +
      "\", \"wifi_ok\": " + (wifi_bad_ ? "false" : "true") +
      ", \"radio_ok\": " + (im_->connected() ? "true" : "false") +   // コントローラー側の IM920s の USB
      ", \"rtt_ms\": " + rtt + "}";
    pub_status_->publish(m);
  }

  void report()
  {
    char rtt[32] = "-";
    if (rtt_) {std::snprintf(rtt, sizeof(rtt), "%.0fms", *rtt_ * 1000);}
    RCLCPP_INFO(get_logger(), "選択:%s  使用中:%s  遅延:%s  IM920s 送信 #%u NG累計 %d",
      select_name(select_), use_radio() ? "IM920s" : "Wi-Fi", rtt, seq_, ng_);
  }

  std::unique_ptr<Im920s> im_;
  std::string port_;
  double period_, wifi_timeout_, rtt_limit_, recover_;
  int select_ = AUTO;
  double started_ = 0.0;

  float slider_ = 0.0f;
  std::vector<float> axes_;
  std::vector<int> buttons_;
  std::vector<int> latched_;
  uint8_t seq_ = 0;
  int ng_ = 0;
  double last_send_ = 0.0;
  std::optional<bool> sent_use_radio_;   // 最後に送ったパケットの「IM920s を使う」フラグ

  bool wifi_bad_ = false;
  uint32_t ping_seq_ = 0;
  std::map<uint32_t, double> ping_sent_;   // ping 番号 → 送った時刻
  uint32_t last_answered_ = 0;             // 返事が来た最後の ping 番号
  double last_pong_ = 0.0;
  std::optional<double> rtt_;              // 直近の往復時間[秒]
  std::optional<double> good_since_;       // 往復時間が正常になった時刻（復帰判定用）

  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr sub_slider_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_joy_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_select_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_pong_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr pub_ping_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<TxNode> node;
  try {
    node = std::make_shared<TxNode>();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("im920s_tx"), "エラー: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
