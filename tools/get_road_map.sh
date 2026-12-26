#!/usr/bin/env bash
# Downloads the road map of Korea (82 MB, OpenStreetMap data, ODbL) that navigation/local_roads.py reads. An interrupted
# download goes on where it stopped when this is run again.
set -euo pipefail

URL="https://github.com/leehyuk1108/carrotpilot/releases/download/road-map-kr-20261222/kr-roads.pmtiles"
SHA256="f731b9b367f17fc59705f0de072a5e8571202809dcf39b298a9ea2759e0145c3"
FILE="${1:-/data/navigation/kr-roads.pmtiles}"
PART="$FILE.part"

same() { [ -f "$1" ] && echo "$SHA256  $1" | sha256sum -c --status; }

if same "$FILE"; then
  echo "지도 파일이 이미 있어요."
  exit 0
fi
mkdir -p "$(dirname "$FILE")"
if ! same "$PART"; then
  echo "지도 파일을 받아요 (82MB)."
  if ! curl -fL --retry 3 -C - -o "$PART" "$URL"; then
    echo "받지 못했어요. 인터넷 연결을 보고 다시 실행하면 이어서 받아요."
    exit 1
  fi
fi
if ! same "$PART"; then
  rm -f "$PART"
  echo "받은 파일이 원본과 달라서 지웠어요. 다시 실행해 주세요."
  exit 1
fi
mv -f "$PART" "$FILE"
echo "다 됐어요. 외부 HUD 표시 모드 10에 지도가 나와요."
