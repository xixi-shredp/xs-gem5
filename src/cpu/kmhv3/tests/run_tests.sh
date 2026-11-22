#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KMH_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

echo "=== Building & Running KMHv3 Core Pipeline & Primitives Unit Verification Suite ==="
make -C "${KMH_DIR}" -f Makefile.standalone test -j4
echo "=== All Unit Test Suites Completed Successfully ==="
