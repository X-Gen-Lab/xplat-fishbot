#!/usr/bin/env bash
# Run the web build or the real browser matrix from a Linux checkout.
set -euo pipefail
cd "$(dirname "$0")/.."
case ${1:-} in
    build)
        cd clients/web
        test "$(node -p 'process.versions.node')" = "$(cat .node-version)"
        test "npm@$(npm --version)" = "$(node -p 'require("./package.json").packageManager')"
        npm ci --no-audit --no-fund
        npm run build
        (cd dist && sha256sum --check SHA256SUMS)
        echo "PASS locked Web build"
        ;;
    browser)
        exec bash scripts/mobile.sh --browser "${2:?provide a fresh output directory}"
        ;;
    *)
        echo 'usage: web.sh build | browser OUT' >&2
        exit 2
esac
