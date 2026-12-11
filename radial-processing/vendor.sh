#!/bin/bash
# Recreate vendor/: the esp-hal crates that need patching for ESP32-P4 rev < v3 (this board's
# rev v1.3), as pristine copies in vendor/orig/ (for regenerating the patches) and patched
# copies in vendor/ (used through [patch.crates-io] in Cargo.toml). See README.md.
#
# The .crate files come from cargo's download cache if present, otherwise from crates.io; their
# SHA-256 is checked either way. Patches: patches/<crate>-<version>.patch (apply with -p1).
set -euo pipefail
cd "$(dirname "$0")"

CRATES=(
  "esp-hal 1.2.3 29af83596922b5e0b27aa1498951a6e8e22587b832ca7d1375a8eaaf3f53e5c9"
  "esp-sync 0.3.0 064fd57eed12b5cbb669b3935e1f647fd6945b89938116d61153fb45fd703422"
  "esp-rom-sys 0.1.5 e933ff78374b763b65998b64ad671b4890ed4ba13a80deff9f53afe95ede289d"
)

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
rm -rf vendor
mkdir -p vendor/orig

for entry in "${CRATES[@]}"; do
  read -r name version sha <<<"$entry"
  file="$name-$version.crate"
  cached=$(ls "${CARGO_HOME:-$HOME/.cargo}"/registry/cache/*/"$file" 2>/dev/null | head -1 || true)
  if [ -n "$cached" ]; then
    cp "$cached" "$tmp/$file"
  else
    curl -fsSL -o "$tmp/$file" "https://static.crates.io/crates/$name/$file"
  fi
  echo "$sha  $tmp/$file" | sha256sum -c --quiet
  tar -xzf "$tmp/$file" -C vendor/orig
  cp -a "vendor/orig/$name-$version" vendor/
  patch -d "vendor/$name-$version" -p1 --quiet < "patches/$name-$version.patch"
  echo "vendor/$name-$version: patched"
done
