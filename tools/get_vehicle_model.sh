#!/usr/bin/env bash
# Downloads the small detector (YOLOX-nano, 3.6 MB, Apache-2.0, from its authors' release) that
# selfdrive/carrot/vehicle_class_shadow.py finds the cars around us with, and turns it on. "off" turns it off.
set -euo pipefail

URL="https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx"
SHA256="c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d"
SIZE=3659407
DIR="${VEHICLE_MODEL_DIR:-/data/vehicle-class-shadow}"
FILE="$DIR/yolox_nano.onnx"

if [ "${1:-}" = "off" ]; then
  mkdir -p "$DIR"
  echo 0 > "$DIR/enabled"
  echo "주변 차 표시를 껐어요."
  exit 0
fi
same() { [ -f "$1" ] && echo "$SHA256  $1" | sha256sum -c --status; }

mkdir -p "$DIR"
if ! same "$FILE"; then
  echo "주변 차를 찾는 모델을 받아요 (3.6MB)."
  # a slow connection drops now and then: go on where it stopped, now or when this is run again
  for _ in $(seq 30); do
    same "$FILE.part" && break
    curl -fL --connect-timeout 20 --speed-limit 100 --speed-time 30 -C - -o "$FILE.part" "$URL" && break
    echo "끊겨서 이어서 받아요."
    sleep "${RETRY_S:-3}"
  done
  if ! same "$FILE.part" && [ "$(stat -c %s "$FILE.part" 2>/dev/null || echo 0)" -lt "$SIZE" ]; then
    echo "다 받지 못했어요. 인터넷 연결을 보고 다시 실행하면 이어서 받아요."
    exit 1
  fi
  if ! same "$FILE.part"; then
    rm -f "$FILE.part"
    echo "받은 파일이 원본과 달라서 지웠어요. 다시 실행해 주세요."
    exit 1
  fi
  mv -f "$FILE.part" "$FILE"
fi
echo 1 > "$DIR/enabled"
echo "다 됐어요. 다음 시동부터 외부 모니터에 주변 차가 나와요. 끄려면: bash $0 off"
