#!/usr/bin/env bash
set -euo pipefail

# Optional maintenance script to permanently purge historical binary blobs
# (.onnx, .mp4, .mcap, showcase frames) from Git history using git-filter-repo.
# WARNING: This rewrites commit hashes. Run ONLY on a fresh mirror clone when
# you are ready to coordinate a history cleanup with all collaborators.

cat <<'EOF'
=== Optional Git History Slimming Guide ===
1. Install git-filter-repo:
     pip install git-filter-repo
2. Make a fresh mirror clone:
     git clone --mirror <your-repo-url> omnimorph_runtime.git
     cd omnimorph_runtime.git
3. Strip binary blobs from history (policies/MANIFEST.yaml is preserved):
     git filter-repo \
       --path-glob '*.onnx' \
       --path-glob '*.mp4' \
       --path-glob '*.mcap' \
       --path 'artifacts/sim2sim_showcase_20261024' \
       --invert-paths
4. Inspect resulting repo size:
     git count-objects -vH
5. Push rewritten history only after team sign-off.
EOF
