#!/bin/bash
# 집에서 한 번만: Claude Code 원격 조종 준비 (찬일 데스크탑, 우분투)
#   bash ~/speedwagon_cbnu/찬일2/v5/tools/setup_remote.sh
# 하는 일: 필요한 프로그램 설치(tmux, ffmpeg, x11-utils, curl), 화면 잠금·절전 끄기, 인수인계 메모(CLAUDE.md) 놓기,
#          Claude Code 설치, tmux 세션 "claude" 안에서 Claude Code 실행
V5=$(cd "$(dirname "$0")/.." && pwd)
REPO=$(cd "$V5/../.." && pwd)
say(){ echo; echo "== $*"; }

say "1/5 프로그램 설치 (비밀번호 물어볼 수 있음)"
sudo apt update -qq && sudo apt install -y tmux ffmpeg x11-utils curl

say "2/5 화면 잠금·절전 끄기 (원격으로 볼 때 화면이 까매지지 않게)"
gsettings set org.gnome.desktop.session idle-delay 0
gsettings set org.gnome.desktop.screensaver lock-enabled false
gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-type 'nothing'
echo "세션 종류: ${XDG_SESSION_TYPE:-?} (x11 이어야 자동 녹화·화면 캡처 됨)"

say "3/5 인수인계 메모 -> $REPO/CLAUDE.md (GitHub 엔 안 올라감)"
cp "$V5/tools/CLAUDE_home.md" "$REPO/CLAUDE.md"
grep -qx CLAUDE.md "$REPO/.git/info/exclude" 2>/dev/null || echo CLAUDE.md >> "$REPO/.git/info/exclude"

say "4/5 Claude Code 설치"
if ! command -v claude > /dev/null && [ ! -x ~/.local/bin/claude ]; then
  curl -fsSL https://claude.ai/install.sh | bash
fi
export PATH="$HOME/.local/bin:$PATH"
grep -q '.local/bin' ~/.bashrc || echo 'export PATH="$HOME/.local/bin:$PATH"' >> ~/.bashrc
claude --version || { echo "claude 가 안 보임 -> 새 터미널을 열고 이 스크립트를 다시 실행"; exit 1; }

say "5/5 tmux 세션 'claude' 에서 Claude Code 시작"
cat <<MSG
다음 화면(Claude Code)에서:
  (1) 로그인 안내가 나오면 claude.ai 계정(찬일, Pro)으로 로그인
  (2) 폴더 신뢰 질문엔 Yes
  (3) /remote-control  입력 -> Enable Remote Control 선택
  (4) 끝. 터미널 창은 닫아도 됨 (tmux 가 계속 돌림). 다시 볼 땐: tmux attach -t claude
밖에서는 폰 Claude 앱 -> Code (또는 claude.ai/code) 에서 이 세션을 열고 "CLAUDE.md 할 일 1번부터" 라고 하면 됨
MSG
read -p "Enter 를 누르면 시작합니다... " _
if tmux has-session -t claude 2>/dev/null; then
  tmux attach -t claude
else
  tmux new -s claude -c "$REPO" "PATH=$HOME/.local/bin:\$PATH claude --add-dir $HOME --add-dir $HOME/campus_mobility_sim; bash"
fi
