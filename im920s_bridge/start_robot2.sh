#!/bin/bash
# =============================================================================
#  ロボット側（制御用PC）起動スクリプト
#   1. IM920s 受信ノード（切り替え器）を起動
#   2. ロボットのノードを、/joy → /joy_mux の読み替え付きで起動
#  止めるとき: このターミナルで Ctrl+C（全部止まる）
# =============================================================================


# ----- 設定（環境に合わせて変える） -------------------------------------------
ROS_SETUP=/opt/ros/humble/setup.bash   # ROS 2 Humble の setup
WS=~/ros2_ws                            # robot2026 と im920s_bridge をビルドしたワークスペース
# ロボット側の IM920s のポート（ls /dev/serial/by-id/ で確認。差し直しても名前が変わらない）
IM920S_PORT=/dev/serial/by-id/usb-FTDI_FT231X_USB_UART_DN05JLSM-if00-port0

# 起動するロボットのノード（"名前|コマンド" を1行ずつ。不要な行は先頭に # を付ける）
REMAP="--ros-args -r /joy:=/joy_mux -r /slider_value:=/slider_value_mux"
NODES=(
  "hassya|ros2 run robot2026 hassya_node $REMAP"
  "omni|ros2 run robot2026 omni_node $REMAP"
)


# ----- 起動 ------------------------------------------------------------------------
source "$ROS_SETUP" || exit 1
source "$WS/install/setup.bash" || { echo "エラー: $WS/install/setup.bash がありません（colcon build 済み？）"; exit 1; }
[ -e "$IM920S_PORT" ] || { echo "エラー: IM920s のポート $IM920S_PORT がありません（ls /dev/serial/by-id/ で確認）"; exit 1; }

# Ctrl+C で、このスクリプトから起動したものを全部止める（ros2 run の中のノードも含む）
trap 'echo; echo "停止中..."; kill 0' EXIT

echo "[1/2] IM920s 受信ノードを起動（先に起動しないとロボットに操作が届かない）"
ros2 run im920s_bridge im920s_rx --ros-args -p port:="$IM920S_PORT" &
sleep 2

echo "[2/2] ロボットのノードを起動"
for node in "${NODES[@]}"; do
  echo "      - ${node%%|*}"
  ${node#*|} &
done

echo "動作中（止めるときは Ctrl+C）"
wait
