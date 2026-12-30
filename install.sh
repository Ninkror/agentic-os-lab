#!/usr/bin/env bash
# Install the course runtime in this checkout. No ROS or system services are started.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"

node_version=24.16.0
case "$(uname -sm)" in
    "Linux aarch64"|"Linux arm64")
        arch=arm64
        sha256=524659219d6a207a7400f2bde15d19ba060ffbe0d32a8643319ad67e3bb64c78
        ;;
    "Linux x86_64")
        arch=x64
        sha256=d804845d34eddc21dc1092b519d643ef40b1f58ec5dec5c22b1f4bd8fabde6c9
        ;;
    *) echo "请在 Linux arm64 或 x86_64 上安装。" >&2; exit 1 ;;
esac

python3 -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else "请使用 Python 3.10 或更高版本。")'
python3 -m venv .venv
.venv/bin/python -m pip install --disable-pip-version-check "tomli>=2; python_version < '3.11'"

# Use the same private Node runtime for installation and the CLI.
if [[ ! -x runtime/node/bin/node ]] || [[ $(runtime/node/bin/node -v) != "v$node_version" ]]; then
    mkdir -p runtime/node
    archive=$(mktemp)
    trap 'rm -f -- "$archive"' EXIT
    url="https://nodejs.org/dist/v$node_version/node-v$node_version-linux-$arch.tar.xz"
    curl -fsSL --retry 2 "$url" -o "$archive"
    printf '%s  %s\n' "$sha256" "$archive" | sha256sum -c -
    tar -xJf "$archive" -C runtime/node --strip-components=1
fi
export PATH="$PWD/runtime/node/bin:$PATH"
npm --prefix client ci --omit=dev --ignore-scripts --no-audit --no-fund

mkdir -p config/apps
if [[ ! -e config/secrets.env ]]; then
    install -m 600 config/secrets.env.example config/secrets.env
fi
chmod +x bin/agentic bin/agentic-kernel
./bin/agentic init
echo "安装完成。请配置模型和密钥，再运行 ./bin/agentic。"
