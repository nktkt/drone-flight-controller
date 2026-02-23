#!/bin/bash
# ============================================================
#  Drone FC - ビルド＆アップロードスクリプト
#  Usage:
#    ./scripts/build.sh          # コンパイルのみ
#    ./scripts/build.sh upload   # コンパイル＆アップロード
#    ./scripts/build.sh monitor  # シリアルモニタ起動
# ============================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
SKETCH_DIR="$PROJECT_DIR/drone_fc"

FQBN="arduino:avr:pro:cpu=16MHzatmega328"
PORT=""

# ポート自動検出
detect_port() {
  PORT=$(arduino-cli board list 2>/dev/null | grep -i "serial\|usb\|tty" | head -1 | awk '{print $1}')
  if [ -z "$PORT" ]; then
    echo "⚠  シリアルポートが見つかりません"
    echo "   FTDI/USBアダプタを接続してください"
    echo "   手動指定: PORT=/dev/tty.usbserial-XXX $0 upload"
    return 1
  fi
  echo "✓ ポート検出: $PORT"
}

# コンパイル
compile() {
  echo ""
  echo "=== コンパイル ==="
  echo "FQBN: $FQBN"
  echo "Sketch: $SKETCH_DIR"
  echo ""
  arduino-cli compile --fqbn "$FQBN" "$SKETCH_DIR"
  echo ""
  echo "✓ コンパイル成功"
}

# アップロード
upload() {
  if [ -n "$PORT" ]; then
    # 環境変数でPORT指定済み
    :
  else
    detect_port || exit 1
  fi
  echo ""
  echo "=== アップロード ==="
  echo "ポート: $PORT"
  arduino-cli upload --fqbn "$FQBN" -p "$PORT" "$SKETCH_DIR"
  echo ""
  echo "✓ アップロード成功"
}

# シリアルモニタ
monitor() {
  if [ -n "$PORT" ]; then
    :
  else
    detect_port || exit 1
  fi
  echo ""
  echo "=== シリアルモニタ (115200baud) ==="
  echo "終了: Ctrl+C"
  echo ""
  arduino-cli monitor -p "$PORT" --config baudrate=115200
}

# メイン
case "${1:-compile}" in
  compile)
    compile
    ;;
  upload)
    compile
    upload
    ;;
  monitor)
    monitor
    ;;
  all)
    compile
    upload
    monitor
    ;;
  *)
    echo "Usage: $0 {compile|upload|monitor|all}"
    exit 1
    ;;
esac
