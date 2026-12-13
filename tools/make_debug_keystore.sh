#!/usr/bin/env bash
# Creates the project debug keystore once, so every build has the same signature.
set -euo pipefail

keystore=".keystore/debug.keystore"
if [[ -f "${keystore}" ]]; then
    echo "${keystore} already exists"
    exit 0
fi

mkdir -p "$(dirname "${keystore}")"
keytool -genkeypair -v \
    -keystore "${keystore}" \
    -storepass android -keypass android \
    -alias androiddebugkey \
    -keyalg RSA -keysize 2048 -validity 10000 \
    -dname "CN=Android Debug,O=Android,C=US"
