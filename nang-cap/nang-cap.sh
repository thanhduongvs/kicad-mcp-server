#!/usr/bin/env bash
# Nâng KiCAD-MCP-Server lên nhánh kicad10-plus, hoặc quay về bản trước đó.
#   bash nang-cap/nang-cap.sh             nâng cấp
#   bash nang-cap/nang-cap.sh --quay-lai  trở về bản trước khi nâng cấp
# Bản đang dùng được commit lại trước, nên không mất gì. Chạy lại nhiều lần không sao.
set -Eeuo pipefail

NEW=kicad10-plus
step() { printf '\n== %s\n' "$1"; }
ok()   { printf '   OK  %s\n' "$1"; }
note() { printf '   !   %s\n' "$1"; }
die()  { printf '\nDỪNG: %s\n' "$1" >&2; exit 1; }
ask()  { local a; read -r -p "   $1 [y/N] " a || a=""; [[ "$a" == [yY]* ]]; }

HERE="$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
cd "$HERE/.."
ROOT="$PWD"
BUNDLE="$HERE/$NEW.bundle"
[[ -d .git && -d python && -f package.json ]] || die "Thư mục nang-cap phải nằm trong thư mục gốc của KiCAD-MCP-Server."
[[ $EUID -ne 0 || -n "${ALLOW_ROOT:-}" ]] || die "Đừng chạy bằng sudo."
SAVED="$(git rev-parse --git-dir)/truoc-nang-cap"

if ! command -v node >/dev/null && [[ -s "$HOME/.nvm/nvm.sh" ]]; then
  set +eu; . "$HOME/.nvm/nvm.sh"; set -eu
fi
command -v node >/dev/null || die "Không thấy node. Mở terminal mà bạn vẫn chạy npm run build rồi chạy lại script."

for p in nang-cap/ "Claude outputs/"; do   # hai thư mục này không thuộc về mã nguồn
  grep -qxF "$p" .git/info/exclude 2>/dev/null || echo "$p" >> .git/info/exclude
done

build() {
  if [[ ! -d node_modules ]] || ! git diff --quiet "$1" "$2" -- package-lock.json; then
    npm ci --no-audit --no-fund --loglevel=error
  fi
  npm run build --silent
  [[ -f dist/index.js ]] || return 1
}

save_changes() {
  [[ -n "$(git status --porcelain)" ]] || return 0
  git add -A
  git commit -q --no-verify -m "Sao lưu bản đang dùng ($(date '+%Y-%m-%d %H:%M'))"
  ok "Đã commit các sửa đổi đang có vào nhánh $(git branch --show-current): $(git rev-parse --short HEAD)"
}

go_back() {
  [[ -f "$SAVED" ]] || die "Không thấy ghi chú về bản trước. Xem các nhánh bằng: git branch"
  local old now
  old="$(cat "$SAVED")"; now="$(git branch --show-current)"
  [[ "$now" != "$old" ]] || { ok "Đang ở nhánh $old rồi"; return 0; }
  save_changes
  git switch -q "$old"
  build "$now" "$old"
  ok "Đã trở về nhánh $old ($(git rev-parse --short HEAD)). Thoát hẳn app Claude rồi mở lại."
}

if [[ "${1:-}" == "--quay-lai" ]]; then
  step "Quay về bản trước"
  go_back
  exit 0
fi
[[ -z "${1:-}" ]] || die "Không hiểu tham số: $1"

step "1/4 Giữ lại bản đang dùng"
[[ -f "$BUNDLE" ]] || die "Không thấy $BUNDLE"
git bundle verify -q "$BUNDLE" 2>/dev/null || die "File $NEW.bundle không khớp với repo này (cần có commit v2.10.0)."
OLD="$(git branch --show-current)"
[[ -n "$OLD" ]] || die "Repo không đứng ở nhánh nào (detached HEAD). Chạy: git switch kicad10"
save_changes
[[ "$OLD" == "$NEW" ]] || echo "$OLD" > "$SAVED"
ok "Bản cũ nằm ở nhánh $OLD ($(git rev-parse --short HEAD))"

step "2/4 Chuyển sang $NEW"
if [[ "$OLD" == "$NEW" ]]; then
  git fetch -q "$BUNDLE" "$NEW"
  git merge -q --no-edit FETCH_HEAD || { git merge --abort; die "Bản mới đụng với sửa đổi của bạn trên $NEW."; }
else
  git fetch -q "$BUNDLE" "+$NEW:$NEW"
  git switch -q "$NEW"
fi
ok "$NEW tại $(git rev-parse --short HEAD)"

undo() { note "Có lỗi, trở về bản cũ"; [[ "$OLD" == "$NEW" ]] || go_back || true; exit 1; }
trap undo ERR

step "3/4 Build"
build "$OLD" "$NEW"
PYBIN=.venv/bin/python
[[ -x $PYBIN ]] || PYBIN=/usr/bin/python3
if ! git diff --quiet "$OLD" "$NEW" -- requirements.txt; then
  "$PYBIN" -m pip install -q --disable-pip-version-check -r requirements.txt
fi
ok "dist/index.js"
if ! command -v cc >/dev/null && ! command -v gcc >/dev/null; then
  note "Chưa có trình biên dịch C. Lệnh route_board cần nó; các lệnh khác vẫn chạy."
  if ask "Cài gcc bây giờ (sudo apt-get install gcc)?"; then sudo apt-get install -y gcc || true; fi
fi
(cd python && "$ROOT/$PYBIN" -I -c '
import sys; sys.path.insert(0, sys.argv[1])
from utils.native_tool import native_tool
path, why = native_tool("grid_router")
print("   OK  bộ chạy dây: " + path if path else "   !   chưa có bộ chạy dây: " + why)
' "$ROOT/python") || note "Chưa biên dịch được bộ chạy dây, sẽ thử lại khi gọi route_board"

step "4/4 Chạy thử"
SITE="$("$PYBIN" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
PCB="$("$PYBIN" -c 'import os, pcbnew; print(os.path.dirname(os.path.abspath(pcbnew.__file__)))' | tail -n1)"
"$PYBIN" - "$(command -v node)" "$ROOT" "$PYBIN" "$SITE:$PCB" <<'PY'
import json, os, queue, subprocess, sys, tempfile, threading, time

node, root, python, path = sys.argv[1:5]
env = dict(os.environ, KICAD_PYTHON=os.path.join(root, python) if not python.startswith("/") else python,
           PYTHONPATH=path, LOG_LEVEL="info")
log = tempfile.NamedTemporaryFile("w", prefix="kicad-mcp-", suffix=".log", delete=False)
p = subprocess.Popen([node, f"{root}/dist/index.js"], env=env, text=True,
                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log)
lines = queue.Queue()
threading.Thread(target=lambda: [lines.put(x) for x in p.stdout], daemon=True).start()

def send(**m):
    p.stdin.write(json.dumps({"jsonrpc": "2.0", **m}) + "\n"); p.stdin.flush()

def call(i, method, params):
    send(id=i, method=method, params=params)
    end = time.time() + 120
    while time.time() < end:
        try:
            m = json.loads(lines.get(timeout=1))
        except (queue.Empty, ValueError):
            if p.poll() is not None: break
            continue
        if m.get("id") == i:
            return m.get("result") or sys.exit(f"   LỖI {method}: {m.get('error')}")
    p.kill()
    sys.exit(f"   LỖI {method} không trả lời. Xem log: {log.name}")

call(1, "initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                       "clientInfo": {"name": "nang-cap", "version": "1"}})
send(method="notifications/initialized")
tools = {t["name"] for t in call(2, "tools/list", {})["tools"]}
new = {"route_board", "finish_layout", "get_layout_rules", "set_layout_rules", "calculate_impedance",
       "check_impedance", "review_schematic"}
if new - tools: sys.exit(f"   LỖI thiếu lệnh: {sorted(new - tools)}")
r = json.loads(call(3, "tools/call", {"name": "calculate_impedance", "arguments": {
    "target": 50, "heightMm": 1.51, "epsilonR": 4.5, "copperMm": 0.035}})["content"][0]["text"])
if not r.get("success"): sys.exit(f"   LỖI tính trở kháng: {r}")
p.terminate()
os.unlink(log.name)
print(f"   OK  {len(tools)} công cụ; thử tính: 50 ohm trên FR4 1.6 mm cần đường rộng {r['widthMm']:.2f} mm")
PY
trap - ERR

printf '\nXong. Thoát hẳn app Claude rồi mở lại để dùng bản mới.\n'
printf 'Muốn quay về bản cũ:  bash nang-cap/nang-cap.sh --quay-lai\n'
