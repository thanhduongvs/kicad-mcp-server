#!/usr/bin/env bash
# Cài hoặc nâng cấp KiCAD-MCP-Server cho KiCad 10 trên Ubuntu, dùng nhánh kicad10-plus.
# Đặt file này ở thư mục gốc của repo rồi chạy:
#   bash install-kicad10.sh             cài mới, hoặc nâng bản đang dùng lên kicad10-plus
#   bash install-kicad10.sh --quay-lai  trở về bản trước khi nâng cấp
# Chạy lại nhiều lần không sao. Sửa đổi chưa commit được commit lại trước khi đổi nhánh.
#
# Nhánh đang đứng đã có sẵn bản nâng cấp thì dùng luôn. Nếu chưa, kicad10-plus lấy từ repo, hoặc từ file kicad10-plus.bundle đặt cạnh script
# hay trong thư mục nang-cap/. Không có cả hai thì cài bản gốc v2.10.0 (nhánh kicad10).
#
# Biến có thể đổi khi gọi:
#   PIN=379f8f0 bash install-kicad10.sh   commit của bản gốc (chỉ có tác dụng khi phải tạo nhánh kicad10)
set -euo pipefail

PIN="${PIN:-v2.10.0}"
BASE="kicad10"
PLUS="kicad10-plus"
KICAD_SERIES="${KICAD_SERIES:-10.0}"
PY="${PY:-/usr/bin/python3}"          # phải là Python của Ubuntu, vì pcbnew được build cho bản này
JAR="$HOME/.kicad-mcp/freerouting.jar"
JAR_URL="https://github.com/freerouting/freerouting/releases/download/v2.0.1/freerouting-2.0.1.jar"
JAR_SHA256="d7fd0f63f52e6d74b0fad6715f87ca9f0ffd7109d66b2a584638000270592ecf"
DESKTOP_CONFIG="${XDG_CONFIG_HOME:-$HOME/.config}/Claude/claude_desktop_config.json"

step() { printf '\n== %s\n' "$1"; }
ok()   { printf '   OK  %s\n' "$1"; }
note() { printf '   !   %s\n' "$1"; }
die()  { printf '\nDỪNG: %s\n' "$1" >&2; exit 1; }
ask()  { local a; read -r -p "   $1 [y/N] " a || a=""; [[ "$a" == [yY]* ]]; }

find_node() {
  if ! command -v node >/dev/null && [[ -s "$HOME/.nvm/nvm.sh" ]]; then
    set +eu; . "$HOME/.nvm/nvm.sh"; set -eu
  fi
  command -v node >/dev/null || die "Không thấy node. Cài Node 20 trở lên (ví dụ: nvm install 22)."
  # Đường dẫn tuyệt đối: app Claude mở từ menu không nạp nvm nên không tự tìm được node.
  NODE="$(readlink -f "$(command -v node)")"
  [[ "$("$NODE" -p 'process.versions.node.split(".")[0]')" -ge 20 ]] || die "Node $("$NODE" -v) cũ quá, cần từ bản 20 (nvm use 22)."
  ok "Node $("$NODE" -v): $NODE"
  export PATH="$(dirname "$NODE"):$PATH"
}

build() {
  .venv/bin/python -m pip install -q --disable-pip-version-check -r requirements.txt
  npm ci --no-audit --no-fund --loglevel=error   # npm ci chạy luôn bước build
  [[ -f dist/index.js ]] || die "Build xong mà không có dist/index.js."
}

save_changes() {
  local p
  for p in nang-cap/ "Claude outputs/" "/$PLUS.bundle"; do   # không thuộc về mã nguồn
    grep -qxF "$p" "$(git rev-parse --git-path info/exclude)" 2>/dev/null \
      || { mkdir -p "$(git rev-parse --git-path info)"; echo "$p" >> "$(git rev-parse --git-path info/exclude)"; }
  done
  [[ -n "$(git status --porcelain)" ]] || return 0
  case "$(git branch --show-current)" in
    ""|main|master) git switch -q -c "sao-luu-$(date +%Y%m%d-%H%M%S)" ;;   # không commit vào nhánh chính
  esac
  git add -A
  git commit -q --no-verify -m "Sao lưu bản đang dùng ($(date '+%Y-%m-%d %H:%M'))"
  ok "Đã commit các sửa đổi đang có vào nhánh $(git branch --show-current): $(git rev-parse --short HEAD)"
}

go_back() {
  local old="$1"
  [[ "$(git branch --show-current)" != "$old" ]] || { ok "Đang ở nhánh $old rồi"; return 0; }
  git show-ref --verify --quiet "refs/heads/$old" || die "Không còn nhánh $old."
  save_changes
  git switch -q "$old"
  build
  ok "Đã trở về nhánh $old ($(git rev-parse --short HEAD)). Thoát hẳn app Claude rồi mở lại."
  note "Muốn dùng lại bản nâng cấp: git switch $PLUS && bash install-kicad10.sh"
}

# Nâng cấp hỏng giữa chừng thì trả lại bản đang chạy được trước đó.
on_exit() {
  local rc=$?
  trap - EXIT
  if ((rc)) && [[ -n "$UNDO_TO" ]]; then
    note "Có lỗi, trở về nhánh $UNDO_TO"
    set +e; (set -e; go_back "$UNDO_TO"); local back=$?   # viết "(...) || note" thì set -e mất tác dụng
    ((back == 0)) || note "Chưa trở về được hẳn. Chạy lại: git switch $UNDO_TO && npm ci"
  fi
  exit "$rc"
}

# Cả script nằm trong hàm main để bash đọc hết trước khi chạy: đổi nhánh sẽ thay chính file này.
main() {
cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")"
ROOT="$PWD"
[[ -f setup-linux.sh && -d python ]] || die "Script phải nằm ở thư mục gốc của KiCAD-MCP-Server."
[[ $EUID -ne 0 ]] || [[ -n "${ALLOW_ROOT:-}" ]] || die "Đừng chạy bằng sudo. Script tự gọi sudo khi cần cài gói."
SAVED="$(git rev-parse --absolute-git-dir)/truoc-nang-cap"
UNDO_TO=""

case "${1:-}" in
  "") ;;
  --quay-lai)
    step "Quay về bản trước"
    [[ -f "$SAVED" ]] || die "Không thấy ghi chú về bản trước. Xem các nhánh bằng: git branch"
    find_node
    go_back "$(cat "$SAVED")"
    return 0 ;;
  *) die "Không hiểu tham số: $1" ;;
esac
trap on_exit EXIT

step "1/7 KiCad và pcbnew"
KICAD_VER="$("$PY" -c 'import pcbnew; print(pcbnew.GetBuildVersion())' 2>/dev/null | tail -n1 || true)"
[[ -n "$KICAD_VER" ]] || die "$PY không import được pcbnew. Cài KiCad 10 từ PPA:
  sudo add-apt-repository ppa:kicad/kicad-10.0-releases && sudo apt install kicad"
[[ "$KICAD_VER" == "$KICAD_SERIES".* ]] || die "pcbnew đang là $KICAD_VER, cần $KICAD_SERIES.x."
ok "pcbnew $KICAD_VER"

step "2/7 Gói hệ thống"
missing=()
for p in git curl gcc python3-venv openjdk-21-jre-headless; do
  dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q 'ok installed' || missing+=("$p")
done
if ((${#missing[@]})); then
  java_before="$(readlink -f /usr/bin/java 2>/dev/null || true)"
  note "Sẽ cài: ${missing[*]}"
  sudo apt-get install -y "${missing[@]}" || { sudo apt-get update; sudo apt-get install -y "${missing[@]}"; }
  java_after="$(readlink -f /usr/bin/java 2>/dev/null || true)"
  if [[ -n "$java_before" && "$java_before" != "$java_after" ]]; then
    note "Lệnh java mặc định đã đổi sang bản 21. Server không phụ thuộc vào lệnh này, muốn trả về bản cũ thì chạy:"
    note "  sudo update-alternatives --set java $java_before"
  fi
fi
JAVA21=""
for d in /usr/lib/jvm/java-21-openjdk-*; do [[ -x "$d/bin/java" ]] && JAVA21="$d" && break; done
[[ -n "$JAVA21" ]] || die "Không thấy Java 21 trong /usr/lib/jvm."
ok "Java 21: $JAVA21"

find_node

step "3/7 Chọn phiên bản"
OLD="$(git branch --show-current)"
BUNDLE=""
if [[ -f python/native/grid_router.c && "$OLD" != "$PLUS" ]] && ! git show-ref --verify --quiet "refs/heads/$PLUS"; then
  # Repo đã gộp sẵn bản nâng cấp vào nhánh đang đứng (ví dụ main): không cần nhánh hay bundle nào.
  ok "Nhánh ${OLD:-(detached)} tại $(git rev-parse --short HEAD) đã có sẵn bản nâng cấp, giữ nguyên"
else
for f in "$PLUS.bundle" "nang-cap/$PLUS.bundle"; do [[ -f "$f" ]] && BUNDLE="$f" && break; done
if [[ -n "$BUNDLE" ]]; then
  git bundle verify -q "$BUNDLE" 2>/dev/null || die "File $BUNDLE không khớp với repo này (cần có commit v2.10.0)."
  git fetch -q "$BUNDLE" "$PLUS"
  NEW_REV="$(git rev-parse FETCH_HEAD)"
fi
if git show-ref --verify --quiet "refs/heads/$PLUS" || [[ -n "$BUNDLE" ]]; then
  if [[ "$OLD" != "$PLUS" ]]; then
    save_changes
    OLD="$(git branch --show-current)"
    if [[ -n "$OLD" ]]; then
      echo "$OLD" > "$SAVED"
      [[ ! -f dist/index.js || ! -x .venv/bin/python ]] || UNDO_TO="$OLD"
    fi
    if git show-ref --verify --quiet "refs/heads/$PLUS"; then
      git switch -q "$PLUS"
    else
      git switch -q --no-track -c "$PLUS" "$NEW_REV"
    fi
  fi
  # Nhánh có thể đã có commit riêng của bạn, nên gộp chứ không ghi đè.
  if [[ -n "$BUNDLE" ]] && ! git merge-base --is-ancestor "$NEW_REV" HEAD; then
    save_changes
    git merge -q --no-edit "$NEW_REV" || { git merge --abort || true; die "Bản mới đụng với sửa đổi của bạn trên $PLUS."; }
  fi
  ok "Nhánh $PLUS tại $(git rev-parse --short HEAD)"
else
  note "Không thấy nhánh $PLUS hay file $PLUS.bundle, dùng bản gốc"
  if [[ "$OLD" != "$BASE" ]]; then
    [[ -z "$(git status --porcelain --untracked-files=no)" ]] || die "Repo có thay đổi chưa commit. Commit hoặc git stash trước."
    if git show-ref --verify --quiet "refs/heads/$BASE"; then
      git switch -q "$BASE"
    else
      git switch -q --no-track -c "$BASE" "$PIN"
    fi
  fi
  ok "Nhánh $BASE tại $(git rev-parse --short HEAD)"
fi
fi

step "4/7 Môi trường Python"
[[ -x .venv/bin/python ]] || "$PY" -m venv --system-site-packages .venv
.venv/bin/python -m pip install -q --disable-pip-version-check -r requirements.txt
SITE="$(.venv/bin/python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
PCBNEW_DIR="$(.venv/bin/python -c 'import os, pcbnew; print(os.path.dirname(os.path.abspath(pcbnew.__file__)))' | tail -n1)"
# Gói của venv phải đứng trước gói của Ubuntu. Nếu chỉ ghi thư mục pcbnew thì
# typing_extensions và cffi cũ của Ubuntu 24.04 che mất bản mới, pydantic và cairosvg import lỗi.
PYPATH="$SITE:$PCBNEW_DIR"
ok "PYTHONPATH=$PYPATH"

step "5/7 Build server"
build
ok "$ROOT/dist/index.js"
if [[ -f python/native/grid_router.c ]]; then
  .venv/bin/python -I - "$ROOT/python" <<'PY'
import sys
sys.path.insert(0, sys.argv[1])
from utils.native_tool import native_tool
path, why = native_tool("grid_router")
if not path: sys.exit(f"\nDỪNG: chưa có bộ chạy dây: {why}")
print(f"   OK  bộ chạy dây: {path}")
PY
fi

step "6/7 Freerouting 2.0.1"
if ! echo "$JAR_SHA256  $JAR" | sha256sum -c --status 2>/dev/null; then
  mkdir -p "$(dirname "$JAR")"
  if [[ -s "$JAR" ]] && ! ask "$JAR đã có nhưng không phải bản 2.0.1. Thay bằng bản 2.0.1 (bản cũ được giữ lại đuôi .bak)?"; then
    note "Giữ nguyên file đang có"
  else
    curl -fL --progress-bar -o "$JAR.part" "$JAR_URL"
    echo "$JAR_SHA256  $JAR.part" | sha256sum -c --status || die "File tải về sai checksum: $JAR.part"
    [[ ! -s "$JAR" ]] || mv "$JAR" "$JAR.bak"
    mv "$JAR.part" "$JAR"
  fi
fi
ok "$JAR"

step "7/7 Chạy thử và đăng ký"
"$PY" - "$NODE" "$ROOT" "$PYPATH" "$JAVA21" <<'PY'
import json, os, queue, subprocess, sys, tempfile, threading, time

node, root, pypath, java = sys.argv[1:5]
env = dict(os.environ, KICAD_PYTHON=f"{root}/.venv/bin/python", PYTHONPATH=pypath,
           JAVA_HOME=java, LOG_LEVEL="info")
log = tempfile.NamedTemporaryFile("w", prefix="kicad-mcp-", suffix=".log", delete=False)
p = subprocess.Popen([node, f"{root}/dist/index.js"], env=env, text=True,
                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log)
lines = queue.Queue()
def reader():
    for line in p.stdout:
        lines.put(line)
threading.Thread(target=reader, daemon=True).start()

def stop(msg):
    p.kill()
    sys.exit(f"\nDỪNG: {msg}. Xem log: {log.name}")

def send(**m):
    p.stdin.write(json.dumps({"jsonrpc": "2.0", **m}) + "\n"); p.stdin.flush()

def call(i, method, params):
    send(id=i, method=method, params=params)
    end = time.time() + 180
    while time.time() < end:
        try:
            m = json.loads(lines.get(timeout=1))
        except queue.Empty:
            if p.poll() is not None: stop("server tự thoát")
            continue
        except ValueError:
            continue
        if m.get("id") == i:
            if "error" in m: stop(f"{method} báo lỗi: {m['error']}")
            return m["result"]
    stop(f"{method} không trả lời sau 180 giây")

info = call(1, "initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                              "clientInfo": {"name": "install-check", "version": "1"}})
send(method="notifications/initialized")
tools = {t["name"] for t in call(2, "tools/list", {})["tools"]}
n = len(tools)
if os.path.exists(f"{root}/python/native/grid_router.c"):   # bản kicad10-plus
    new = {"route_board", "finish_layout", "get_layout_rules", "set_layout_rules",
           "calculate_impedance", "check_impedance", "review_schematic"}
    if new - tools: stop(f"thiếu lệnh {sorted(new - tools)}")
    r = json.loads(call(4, "tools/call", {"name": "calculate_impedance", "arguments": {
        "target": 50, "heightMm": 1.51, "epsilonR": 4.5, "copperMm": 0.035}})["content"][0]["text"])
    if not r.get("success"): stop(f"tính trở kháng lỗi: {r}")
    print(f"   OK  thử tính: 50 ohm trên FR4 1.6 mm cần đường rộng {r['widthMm']:.2f} mm")
fr = json.loads(call(3, "tools/call", {"name": "check_freerouting", "arguments": {}})["content"][0]["text"])
if not fr.get("ready"): stop(f"Freerouting chưa sẵn sàng: {fr}")
p.terminate()
os.unlink(log.name)
print(f"   OK  server {info['serverInfo']['version']} trả lời, {n} công cụ, Freerouting sẵn sàng")
PY
UNDO_TO=""   # server đã chạy được, lỗi ở phần đăng ký bên dưới không cần quay về bản cũ

if ask "Thêm server 'kicad' vào app Claude desktop ($DESKTOP_CONFIG)?"; then
  "$PY" - "$DESKTOP_CONFIG" "$NODE" "$ROOT" "$PYPATH" "$JAVA21" <<'PY'
import json, os, shutil, sys, time

path, node, root, pypath, java = sys.argv[1:6]
cfg = {}
if os.path.exists(path):
    text = open(path, encoding="utf-8").read().strip()
    try:
        cfg = json.loads(text) if text else {}
    except ValueError as e:
        sys.exit(f"\nDỪNG: {path} không phải JSON hợp lệ ({e}). Chưa sửa gì.")
    bak = f"{path}.bak.{time.strftime('%Y%m%d-%H%M%S')}"
    shutil.copy2(path, bak)
    print(f"   OK  đã sao lưu: {bak}")
servers = cfg.setdefault("mcpServers", {})
if "kicad" in servers:
    print("   !   đã có mục 'kicad', thay bằng cấu hình mới")
servers["kicad"] = {
    "command": node,
    "args": [f"{root}/dist/index.js"],
    "env": {"KICAD_PYTHON": f"{root}/.venv/bin/python", "PYTHONPATH": pypath,
            "JAVA_HOME": java, "LOG_LEVEL": "info"},
}
os.makedirs(os.path.dirname(path), exist_ok=True)
tmp = path + ".tmp"
with open(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w", encoding="utf-8") as f:
    json.dump(cfg, f, indent=2, ensure_ascii=False)
if os.path.exists(path):
    shutil.copymode(path, tmp)
os.replace(tmp, path)
PY
  ok "Đã ghi. Thoát hẳn app Claude rồi mở lại để nạp server."
fi

if command -v claude >/dev/null; then
  if claude mcp get kicad >/dev/null 2>&1; then
    note "Claude Code đã có server 'kicad', giữ nguyên. Muốn đăng ký lại: claude mcp remove kicad, rồi chạy lại script."
  elif ask "Thêm server 'kicad' vào Claude Code (cho mọi project)?"; then
    claude mcp add --transport stdio \
      --env KICAD_PYTHON="$ROOT/.venv/bin/python" --env PYTHONPATH="$PYPATH" \
      --env JAVA_HOME="$JAVA21" --env LOG_LEVEL=info \
      --scope user kicad -- "$NODE" "$ROOT/dist/index.js"
  fi
fi

printf '\nXong. Còn một việc trong KiCad: Preferences > Plugins > Enable IPC API Server.\n'
[[ ! -f "$SAVED" ]] || printf 'Thoát hẳn app Claude rồi mở lại để dùng bản mới. Muốn về bản trước: bash install-kicad10.sh --quay-lai\n'
}

main "$@"
