#!/usr/bin/env bash
# Fetch the framework's modules at fixed commits: fetch_modules.sh <list> <destination>
set -euo pipefail
list=$1
dest=$2
mkdir -p "$dest"
while read -r name commit; do
    [ -n "$name" ] || continue
    git init -q "$dest/$name"
    cd "$dest/$name"
    git remote add origin "https://github.com/Zhefan-Xu/$name.git"
    for attempt in 1 2 3 4 5 6; do
        if git fetch -q --depth 1 origin "$commit"; then
            break
        fi
        echo "retry $attempt for $name"
        sleep 5
    done
    git checkout -q "$commit"
    echo "$name $(git rev-parse HEAD)"
done < "$list"
