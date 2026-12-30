#!/bin/zsh
# Start the existing standalone MORLA Web Manager on macOS, or reuse it.
set -eu
cd "${0:A:h}"
export MORLA_WS="$PWD"
export MORLA_WEB_MANAGER_HOST=127.0.0.1
export MORLA_WEB_MANAGER_PORT="${MORLA_WEB_MANAGER_PORT:-8080}"
url="http://127.0.0.1:$MORLA_WEB_MANAGER_PORT"
ready() {
  /usr/bin/curl --max-time 1 -fsS "$url/api/v2/hands/job" >/dev/null 2>&1
}
if ready; then
  /usr/bin/open "$url/#hands"
  exit 0
fi
for folder in "$PWD"/src/common/* "$PWD"/src/robots/*/*; do
  if [[ -f "$folder/package.xml" ]]; then export PYTHONPATH="$folder:${PYTHONPATH:-}"; fi
done
for interpreter in "${MORLA_WEB_PYTHON:-}" "$PWD/.venv/bin/python" /opt/anaconda3/bin/python3 "$(command -v python3)"; do
  if [[ -x "$interpreter" ]] && "$interpreter" -c 'import uvicorn, morla_web_manager.composable_api' 2>/dev/null; then
    (
      for n in {1..60}; do
        if ready; then /usr/bin/open "$url/#hands"; exit 0; fi
        sleep 0.5
      done
    ) &
    exec "$interpreter" -c 'from morla_web_manager.composable_api import main; main()'
  fi
done
echo '未找到可运行 MORLA Web 的 Python，请配置 MORLA_WEB_PYTHON。'
exit 1
