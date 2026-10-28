#!/bin/bash
# =============================================================================
#  ラズパイ5: IM920s 送信ノード（im920s_tx）をコンテナに入れてビルドする（最初の1回と、更新したとき）
#   リポジトリの web_slider/ にある。../im920s_bridge を使う
#   使い方: ./setup_im920s_tx.sh
# =============================================================================

CONTAINER=ros2_humble
DIR=$(cd "$(dirname "$0")" && pwd)

fail() { echo "エラー: $1"; exit 1; }

PKG=$(cd "$DIR/../im920s_bridge" 2>/dev/null && pwd) || fail "$DIR/../im920s_bridge がありません"

echo "[1/4] コンテナ $CONTAINER を起動"
docker start "$CONTAINER" >/dev/null || fail "コンテナを起動できません（docker ps -a で名前を確認）"

echo "[2/4] ビルドの道具を確認"
if ! docker exec "$CONTAINER" bash -c "command -v colcon >/dev/null && command -v g++ >/dev/null"; then
  echo "      colcon か g++ がないので入れます（インターネット接続が必要）"
  docker exec "$CONTAINER" bash -c \
    "apt-get update && apt-get install -y python3-colcon-common-extensions build-essential" \
    || fail "道具を入れられませんでした"
fi

echo "[3/4] パッケージをコンテナに入れてビルド（数分かかる）"
docker exec "$CONTAINER" bash -c "rm -rf /root/im920s_ws/src/im920s_bridge && mkdir -p /root/im920s_ws/src" \
  || fail "フォルダを作れません"
docker cp "$PKG" "$CONTAINER:/root/im920s_ws/src/" || fail "コピーできません"
docker exec "$CONTAINER" bash -c \
  "source /opt/ros/humble/setup.bash && cd /root/im920s_ws && colcon build --packages-select im920s_bridge" \
  || fail "ビルドに失敗しました（上のメッセージを確認）"
docker exec "$CONTAINER" test -x /root/im920s_ws/install/im920s_bridge/lib/im920s_bridge/im920s_tx \
  || fail "im920s_tx ができていません"
echo "      ビルド成功"

echo "[4/4] コンテナから見える IM920s のポート"
PORTS=$(docker exec "$CONTAINER" bash -c "ls /dev/serial/by-id/ 2>/dev/null | sed 's#^#/dev/serial/by-id/#'; ls /dev/ttyUSB* 2>/dev/null")
if [ -z "$PORTS" ]; then
  echo "      見つかりません。IM920s をつないでいるか確認してください。"
  echo "      つないでいても見えない場合は、コンテナに USB を渡す設定（--device / --privileged）が必要です。"
else
  echo "$PORTS" | sed 's/^/      /'
  echo
  echo "start_slider.sh の im920s_tx の行の port:= を、上のどれかにしてください"
  echo "（IM920s のものを選ぶ。/dev/serial/by-id/... があればそれがおすすめ）"
fi
