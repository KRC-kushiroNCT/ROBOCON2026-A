#!/bin/bash
# =============================================================================
#  スライダー操作画面 起動スクリプト
#   1. Docker コンテナを起動
#   2. コンテナ内で rosbridge と各ノードを起動
#   3. ページを配信して、Firefox で開く
#  止めるとき: このターミナルで Ctrl+C（コンテナごと止まる）
# =============================================================================


# ----- 設定（環境に合わせて変える） -------------------------------------------
CONTAINER=ros2_humble            # コンテナ名（docker ps -a で確認）
WEB_DIR=$(cd "$(dirname "$0")" && pwd)   # このスクリプトがあるフォルダ（web_slider）
PORT=8000                        # ページを配信するポート

# IM920s の名前（ホストで ls /dev/serial/by-id/ を実行して出たもの）。
# 差す場所・順番が変わっても、この名前から今の /dev/ttyUSB○ を調べてコンテナに渡す
IM920S_ID=ここを書き換える
IM920S_PORT=$(readlink -f "/dev/serial/by-id/$IM920S_ID")
if [ ! -e "$IM920S_PORT" ]; then
  echo "注意: IM920s（$IM920S_ID）が見つかりません。つないでから起動し直すと IM920s が使えます"
  IM920S_PORT=/dev/null   # 見つからないときは送信ノードが「開けません」と表示して止まる（ほかは普通に動く）
fi

# 起動するノード（"名前|コマンド" を1行ずつ。不要な行は先頭に # を付ける）
NODES=(
  "joy|ros2 run joy game_controller_node"
  # IM920s の送信ノード（先にコンテナの /root/im920s_ws でビルドしておく）
  # "im920s_tx|source /root/im920s_ws/install/setup.bash && ros2 run im920s_bridge im920s_tx --ros-args -p port:=$IM920S_PORT"
  # "game|ros2 run パッケージ名 実行ファイル名"
)


# ----- 関数 -------------------------------------------------------------------

# コンテナ内でコマンドを裏で実行する（ログはコンテナ内の /tmp/名前.log）
#   bash -ic: 手で docker exec したときと同じく ~/.bashrc を読み込む
run_in_container() {
  local name=$1 cmd=$2
  docker exec -d "$CONTAINER" bash -ic \
    "command -v ros2 >/dev/null || source /opt/ros/humble/setup.bash; $cmd > /tmp/$name.log 2>&1"
}

# エラーを表示して終了する
fail() {
  echo "エラー: $1"
  exit 1
}


# ----- 終了時の後片付け（Ctrl+C でコンテナを止める） ----------------------------
cleanup() {
  echo; echo "停止中..."
  docker stop "$CONTAINER" >/dev/null
}
trap cleanup EXIT


# ----- 0. Firefox を先に起動しておく（起動に時間がかかるため、準備と並行して立ち上げる）
#   Firefox がすでに開いていれば、何もしない
pgrep -x firefox >/dev/null || (firefox >/dev/null 2>&1 &)


# ----- 1. コンテナを起動 --------------------------------------------------------
echo "[1/4] コンテナ $CONTAINER を起動"
docker start "$CONTAINER" >/dev/null || fail "コンテナを起動できません"
sleep 1
[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER")" = "true" ] \
  || fail "コンテナが起動直後に止まりました（docker ps -a で確認）"


# ----- 2. rosbridge を起動して、9090 番で待ち受けるまで待つ（最大30秒） -----------
echo "[2/4] rosbridge を起動"
run_in_container rosbridge "ros2 launch rosbridge_server rosbridge_websocket_launch.xml"

for i in $(seq 1 30); do
  docker exec "$CONTAINER" grep -q "started on port 9090" /tmp/rosbridge.log 2>/dev/null && break
  sleep 1
done
if ! docker exec "$CONTAINER" grep -q "started on port 9090" /tmp/rosbridge.log 2>/dev/null; then
  docker exec "$CONTAINER" cat /tmp/rosbridge.log
  fail "rosbridge が起動しませんでした（上がログ）"
fi


# ----- 3. ノードを起動 ----------------------------------------------------------
echo "[3/4] ノードを起動"
for node in "${NODES[@]}"; do
  name=${node%%|*}
  cmd=${node#*|}
  echo "      - $name   （ログ: docker exec $CONTAINER cat /tmp/$name.log）"
  run_in_container "$name" "$cmd"
done


# ----- 4. ページを配信して、起動済みの Firefox にページを開く -----------------------
echo "[4/4] ページを配信: http://localhost:$PORT"
echo "      止めるときは Ctrl+C"
cd "$WEB_DIR" || fail "フォルダ $WEB_DIR がありません"
(sleep 2 && firefox --new-tab "http://localhost:$PORT" >/dev/null 2>&1) &
python3 -m http.server "$PORT" --bind 127.0.0.1
