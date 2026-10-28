// IM920s 代替通信: 送信側・受信側で共通の部分（パケットの作成・解読と、IM920s とのシリアル通信）
//
// パケット（最大18バイト。IM920s の上限32バイト以内）:
//   [0]    0xA5           先頭の目印
//   [1]    連番 0〜255
//   [2]    フラグ          bit0: IM920s を使う / bit1-2: 選択 (0=自動 1=Wi-Fi 2=IM920s)
//   [3]    スライダー 0〜100
//   [4]    軸の数 n（最大8）
//   [5..]  軸 n個（int8: -127〜127 = -1.0〜1.0）
//   [..+4] ボタン（32ビット、ビットi = buttons[i]）
//   [末尾] チェックサム（それまでのバイトの合計 & 0xFF）
//
// IM920s の注意（実機で確認済み）:
//   - 1回の送信は32バイトまで / 送信間隔は200ms以上（短いと約1割が NG）
//   - 2台が同時に TXDA するとぶつかるので、送るのは片側だけにする
#pragma once

#include <fcntl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace im920s_bridge
{

constexpr uint8_t MAGIC = 0xA5;
constexpr const char * FRAME_ID = "im920s";   // IM920s 経由で配信した /joy の目印
constexpr const char * STOP_FRAME_ID = "stop";  // 通信が切れたときに流す「全部止める」/joy の目印
constexpr double STARTUP_GRACE = 3.0;   // 起動直後、Wi-Fi の合図を待つ時間[秒]
constexpr double MIN_INTERVAL = 0.2;    // IM920s の送信間隔の下限[秒]（これより短いと約1割が NG）
constexpr double DEADZONE = 0.3;        // 再開の判定で「スティックを離した」とみなす範囲（omni_node と同じ）
constexpr size_t MAX_AXES = 8;
constexpr size_t MAX_BUTTONS = 32;

// 選択（ページの /comm_mode）: 0=自動 1=Wi-Fi 2=IM920s
enum Select : int { AUTO = 0, WIFI = 1, IM920S = 2 };
inline const char * select_name(int s)
{
  static const char * names[] = {"auto", "wifi", "im920s"};
  return (s >= 0 && s <= 2) ? names[s] : "?";
}
// /comm_mode の値（前に作ったページ・ros_terminal.py と同じ決まり）→ 選択。不正なら -1
inline int parse_select(std::string s)
{
  s.erase(0, s.find_first_not_of(" \t\r\n"));
  s.erase(s.find_last_not_of(" \t\r\n") + 1);
  if (s == "AUTO" || s == "auto") {return AUTO;}
  if (s == "WIFI_6GHZ" || s == "wifi") {return WIFI;}
  if (s == "IM920S" || s == "im920s") {return IM920S;}
  return -1;
}

// 単調増加の時刻[秒]
inline double now_sec()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// ----- パケットの作成・解読 -------------------------------------------------------------

struct Packet
{
  uint8_t seq = 0;
  bool use_radio = false;
  int select = AUTO;
  uint8_t slider = 0;
  std::vector<float> axes;
  std::vector<int> buttons;   // MAX_BUTTONS 個
};

inline std::vector<uint8_t> encode(
  uint8_t seq, bool use_radio, int select, double slider,
  const std::vector<float> & axes_in, const std::vector<int> & buttons)
{
  const size_t n = std::min(axes_in.size(), MAX_AXES);
  std::vector<uint8_t> b;
  b.push_back(MAGIC);
  b.push_back(seq);
  b.push_back(static_cast<uint8_t>((use_radio ? 1 : 0) | (select << 1)));
  b.push_back(static_cast<uint8_t>(std::clamp<long>(std::lround(slider), 0, 100)));
  b.push_back(static_cast<uint8_t>(n));
  for (size_t i = 0; i < n; ++i) {
    const long v = std::clamp<long>(std::lround(axes_in[i] * 127.0), -127, 127);
    b.push_back(static_cast<uint8_t>(static_cast<int8_t>(v)));
  }
  uint32_t bits = 0;
  for (size_t i = 0; i < buttons.size() && i < MAX_BUTTONS; ++i) {
    if (buttons[i]) {bits |= (1u << i);}
  }
  for (int k = 0; k < 4; ++k) {b.push_back(static_cast<uint8_t>((bits >> (8 * k)) & 0xFF));}
  unsigned sum = 0;
  for (auto x : b) {sum += x;}
  b.push_back(static_cast<uint8_t>(sum & 0xFF));
  return b;
}

// 壊れていれば nullopt
inline std::optional<Packet> decode(const std::vector<uint8_t> & d)
{
  if (d.size() < 10 || d[0] != MAGIC) {return std::nullopt;}
  unsigned sum = 0;
  for (size_t i = 0; i + 1 < d.size(); ++i) {sum += d[i];}
  if ((sum & 0xFF) != d.back()) {return std::nullopt;}
  const size_t n = d[4];
  const int sel = (d[2] >> 1) & 0x3;
  if (n > MAX_AXES || d.size() != 5 + n + 4 + 1 || sel > 2) {return std::nullopt;}
  Packet p;
  p.seq = d[1];
  p.use_radio = d[2] & 1;
  p.select = sel;
  p.slider = d[3];
  for (size_t i = 0; i < n; ++i) {p.axes.push_back(static_cast<int8_t>(d[5 + i]) / 127.0f);}
  uint32_t bits = 0;
  for (int k = 0; k < 4; ++k) {bits |= static_cast<uint32_t>(d[5 + n + k]) << (8 * k);}
  for (size_t i = 0; i < MAX_BUTTONS; ++i) {p.buttons.push_back((bits >> i) & 1);}
  return p;
}

// 受信行 '00,0002,C8:A5,01,...' をバイト列にする（受信データでなければ nullopt）
inline std::optional<std::vector<uint8_t>> parse_rx_line(const std::string & line)
{
  const auto colon = line.find(':');
  if (colon == std::string::npos) {return std::nullopt;}
  const std::string head = line.substr(0, colon);
  if (std::count(head.begin(), head.end(), ',') != 2) {return std::nullopt;}
  std::vector<uint8_t> out;
  size_t pos = colon + 1;
  while (pos <= line.size()) {
    size_t next = line.find(',', pos);
    if (next == std::string::npos) {next = line.size();}
    const std::string tok = line.substr(pos, next - pos);
    if (tok.empty() || tok.size() > 2) {return std::nullopt;}
    char * end = nullptr;
    const long v = std::strtol(tok.c_str(), &end, 16);
    if (*end != '\0') {return std::nullopt;}
    out.push_back(static_cast<uint8_t>(v));
    pos = next + 1;
  }
  return out;
}

// ----- IM920s（シリアル） -------------------------------------------------------------
// USB が抜けても例外で止まらず、差し直されたら自動でつなぎ直す

class Im920s
{
public:
  Im920s(std::string port, int baud, rclcpp::Logger log)
  : port_(std::move(port)), baud_(baud), log_(log)
  {
    if (!open_port()) {   // 起動時は開けなければエラーにする（ポート名の間違いに気づけるように）
      throw std::runtime_error(port_ + " を開けません（" + std::strerror(errno) + "）");
    }
  }
  ~Im920s() {close_port();}

  bool connected() const {return fd_ >= 0;}

  // 送れたら true。切断中・失敗したら false
  bool send(const std::vector<uint8_t> & data)
  {
    reconnect();
    if (fd_ < 0) {return false;}
    // 初期設定（DCIO）では TXDA のデータは16進数で書く
    std::string cmd = "TXDA ";
    static const char * hex = "0123456789ABCDEF";
    for (auto b : data) {cmd += hex[b >> 4]; cmd += hex[b & 0xF];}
    cmd += "\r\n";
    if (::write(fd_, cmd.data(), cmd.size()) < 0) {
      lost(std::strerror(errno));
      return false;
    }
    return true;
  }

  // timeout 秒まで待ち、届いた行を返す
  std::vector<std::string> lines(double timeout)
  {
    reconnect();
    if (fd_ < 0) {
      std::this_thread::sleep_for(std::chrono::duration<double>(timeout));
      return {};
    }
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(fd_, &fds);
    timeval tv;
    tv.tv_sec = static_cast<long>(timeout);
    tv.tv_usec = static_cast<long>((timeout - tv.tv_sec) * 1e6);
    const int r = ::select(fd_ + 1, &fds, nullptr, nullptr, &tv);
    if (r < 0) {
      if (errno != EINTR) {lost(std::strerror(errno));}
      return {};
    }
    if (r > 0) {
      char tmp[256];
      const ssize_t n = ::read(fd_, tmp, sizeof(tmp));
      if (n <= 0) {   // 読めるはずなのに 0 バイト = USB が抜けた
        lost(n == 0 ? "読み込み 0 バイト" : std::strerror(errno));
        return {};
      }
      buf_.append(tmp, static_cast<size_t>(n));
    }
    std::vector<std::string> out;
    size_t p;
    while ((p = buf_.find("\r\n")) != std::string::npos) {
      std::string line = buf_.substr(0, p);
      buf_.erase(0, p + 2);
      line.erase(0, line.find_first_not_of(" \t"));
      line.erase(line.find_last_not_of(" \t") + 1);
      out.push_back(line);
    }
    return out;
  }

private:
  bool open_port()
  {
    const int fd = ::open(port_.c_str(), O_RDWR | O_NOCTTY);
    if (fd < 0) {return false;}
    termios t {};
    if (tcgetattr(fd, &t) != 0) {::close(fd); return false;}
    t.c_iflag = 0;
    t.c_oflag = 0;
    t.c_cflag = CS8 | CREAD | CLOCAL;   // 8N1
    t.c_lflag = 0;                      // raw
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    speed_t sp = B19200;
    switch (baud_) {
      case 9600: sp = B9600; break;
      case 19200: sp = B19200; break;
      case 38400: sp = B38400; break;
      case 57600: sp = B57600; break;
      case 115200: sp = B115200; break;
      default: ::close(fd); errno = EINVAL; return false;
    }
    cfsetispeed(&t, sp);
    cfsetospeed(&t, sp);
    if (tcsetattr(fd, TCSANOW, &t) != 0) {::close(fd); return false;}
    tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    buf_.clear();
    return true;
  }

  void close_port()
  {
    if (fd_ >= 0) {::close(fd_); fd_ = -1;}
  }

  void lost(const std::string & why)
  {
    if (fd_ < 0) {return;}
    close_port();
    RCLCPP_ERROR(log_, "IM920s (%s) が切断されました（%s）。差し直すと自動でつなぎ直します",
      port_.c_str(), why.c_str());
  }

  // 切断中なら 1 秒ごとに開き直す
  void reconnect()
  {
    if (fd_ >= 0 || now_sec() - last_try_ < 1.0) {return;}
    last_try_ = now_sec();
    if (open_port()) {
      RCLCPP_INFO(log_, "IM920s (%s) につなぎ直しました", port_.c_str());
    }
  }

  std::string port_;
  int baud_;
  rclcpp::Logger log_;
  int fd_ = -1;
  std::string buf_;
  double last_try_ = 0.0;
};

}  // namespace im920s_bridge
