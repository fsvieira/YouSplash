#!/usr/bin/env bash
# Shared licence-bundling step for the packaging scripts (Linux AppImage and
# Windows portable zip). Both artefacts redistribute Qt (LGPLv3), so both must
# carry the same licence texts; only the target layout differs. Source this
# file and call bundle_licenses.

# bundle_licenses <root> <licenses-dir> <notice-dest>
#   Copies LICENSE + THIRD-PARTY.md + GPL/LGPL texts into <licenses-dir> and
#   NOTICE to <notice-dest>. Creates directories as needed. Fails (under the
#   caller's `set -e`) if any vendored file is missing.
bundle_licenses() {
  local root="$1" licdir="$2" notice_dest="$3"
  mkdir -p "$licdir" "$(dirname "$notice_dest")"
  cp "$root/LICENSE" "$licdir/LICENSE"
  cp "$root/NOTICE" "$notice_dest"
  cp "$root/THIRD-PARTY.md" "$licdir/THIRD-PARTY.md"
  cp "$root/licenses/GPL-3.0.txt" "$root/licenses/LGPL-3.0.txt" "$licdir/"
}
