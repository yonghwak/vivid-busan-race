#!/bin/bash
# 더블클릭하면 주행 리뷰 앱을 켜고 브라우저를 연다. 끄려면 이 터미널 창을 닫으면 된다.
# 이 파일은 어디로 옮겨도 된다 (바탕화면 등). 앱 폴더는 아래 순서로 찾는다.
HERE="$(cd "$(dirname "$0")" && pwd)"
APP=""
for d in "$HERE" "$HERE/race/review" "$HOME/Desktop/project/race/review"; do
  if [ -f "$d/review_app.py" ]; then APP="$d"; break; fi
done
if [ -z "$APP" ]; then
  echo "review_app.py 를 못 찾았어요. 이 파일을 race/review 폴더에 두거나 위 경로를 고쳐 주세요."
  read -r -p "엔터를 누르면 닫힙니다"
  exit 1
fi
cd "$APP" || exit 1
PORT=8770
if lsof -iTCP:$PORT -sTCP:LISTEN >/dev/null 2>&1; then
  echo "이미 켜져 있음 -> 브라우저만 엽니다"
  open "http://localhost:$PORT"
  exit 0
fi
echo "주행 리뷰 앱: $APP"
(sleep 1.5; open "http://localhost:$PORT") &
python3 review_app.py --port $PORT
echo
echo "앱이 꺼졌어요 (위에 오류가 있으면 캡처해서 보내 주세요)."
read -r -p "엔터를 누르면 닫힙니다"
