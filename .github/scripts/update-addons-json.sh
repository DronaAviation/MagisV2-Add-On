#!/usr/bin/env bash
# Usage: update-addons-json.sh <release.json>
# Writes the release's X2_<CODE>_<version>.hex files into addons.json in the current folder.
# Add-ons that are not in this release keep the link they already have.
set -euo pipefail

release="$1"
[ -f addons.json ] || echo '{"version":"","firmwares":{}}' > addons.json

jq --slurpfile rel "$release" '
  $rel[0] as $r
  | [ $r.assets[]
      | select(.name | test("^X2_[A-Za-z0-9]+_[0-9]+(\\.[0-9]+)*\\.hex$"))
      | { key: (.name | split("_")[0:2] | join("_")),
          value: { filename: .name, url: .browser_download_url } } ] as $new
  | if ($new | length) == 0
    then error("no X2_<CODE>_<version>.hex files in release " + $r.tag_name)
    else .version = $r.tag_name | .firmwares += ($new | from_entries) end
' addons.json > addons.json.tmp
mv addons.json.tmp addons.json
cat addons.json
