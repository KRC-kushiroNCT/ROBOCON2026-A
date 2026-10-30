#!/bin/bash
# ----- 設定（環境に合わせて変える） -------------------------------------------
ROS_SETUP=/opt/ros/humble/setup.bash   # ROS 2 Humble の setup
WS=~/ros2_ws                            # ワークスペース

# デバイスポート設定
#   by-id  : 固有の番号で決まる（どの口に差しても同じ）
#   by-path: 差し込み口で決まる（同じ種類のチップで見分けられないもの。差す口を変えないこと）
IM920S_PORT=/dev/serial/by-id/usb-FTDI_FT231X_USB_UART_DN05JLSM-if00-port0
DRIVE_PORT=/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_24be072e059cef118183b79061ce3355-if00-port0   # 駆動司令
SENSOR_PORT=/dev/serial/by-path/pci-0000:00:14.0-usb-0:2.2:1.0-port0   # センサー
HASSYA_PORT=/dev/serial/by-path/pci-0000:00:14.0-usb-0:2.1:1.0-port0   # 発射（ESP32）

# 起動するノード（"名前|コマンド" を1行ずつ。バックグラウンドで一括起動・管理されます）
REMAP="--ros-args -r /joy:=/joy_mux -r /slider_value:=/slider_value_mux"
NODES=(
  "im920s_rx|ros2 run im920s_bridge im920s_rx --ros-args -p port:=$IM920S_PORT"
  "agent_drive|ros2 run micro_ros_agent micro_ros_agent serial --dev $DRIVE_PORT"
  "agent_sensor|ros2 run micro_ros_agent micro_ros_agent serial --dev $SENSOR_PORT"
  "hassya|ros2 run robot2026 hassya_node $REMAP -p serial_port:=$HASSYA_PORT"
  "omni|ros2 run robot2026 omni_node $REMAP"
)


# ----- 事前チェック -----------------------------------------------------------------
source "$ROS_SETUP" || exit 1
source "$WS/install/setup.bash" || { echo "エラー: $WS/install/setup.bash がありません（colcon build 済み？）"; exit 1; }

[ -e "$IM920S_PORT" ] || { echo "エラー: IM920s のポート $IM920S_PORT がありません"; exit 1; }
[ -e "$DRIVE_PORT" ]  || { echo "エラー: 駆動司令のポート $DRIVE_PORT がありません"; exit 1; }
[ -e "$SENSOR_PORT" ] || { echo "エラー: センサーのポート $SENSOR_PORT がありません（差し込み口を確認）"; exit 1; }
[ -e "$HASSYA_PORT" ] || { echo "エラー: 発射のポート $HASSYA_PORT がありません（差し込み口を確認）"; exit 1; }


# ----- 起動処理 ---------------------------------------------------------------------
# Ctrl+C でこのスクリプトから派生したプロセスをすべて自動で安全に終了させる
trap 'echo; echo "すべてのノードを停止中..."; kill 0' EXIT

echo "=== ロボットシステム起動中 ==="

# NODES 配列に登録されたコマンドを順番にバックグラウンドで起動
for node in "${NODES[@]}"; do
  name="${node%%|*}"
  cmd="${node#*|}"
  echo "      - 起動: $name"
  eval "$cmd" &
done

echo "========================================="
echo " 稼働中（止めるときは Ctrl+C を押してください）"
echo "========================================="

# バックグラウンドプロセスの終了を待機
wait
