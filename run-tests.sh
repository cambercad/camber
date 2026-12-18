#!/usr/bin/env bash
# Run all unit tests (C# + Python). From the repo root:
#   ./run-tests.sh
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
cd "$root"

find_python() {
  if [[ -n "${PYTHON:-}" ]]; then
    printf '%s\n' "$PYTHON"
    return
  fi
  for candidate in "$root/.venv/bin/python" "$root/Geo.Python/.venv/bin/python"; do
    if [[ -x "$candidate" ]]; then
      printf '%s\n' "$candidate"
      return
    fi
  done
  if command -v python3 >/dev/null 2>&1; then
    command -v python3
    return
  fi
  if command -v python >/dev/null 2>&1; then
    command -v python
    return
  fi
  echo "Python 3.10+ not found. Put it on PATH, set PYTHON, or create .venv at the repo root." >&2
  exit 1
}

echo "== C# (dotnet test) =="
dotnet test "$root/camber.sln" --nologo

echo
echo "== Python (unittest) =="
python_dir="$root/Geo.Python/python"
test_dir="$python_dir/tests"
python="$(find_python)"
export CAMBER_PROGRESS=0
export PYTHONPATH="$python_dir:$test_dir"

# Match the Windows runner: local-only example tests are not part of the suite.
test_files="$(git ls-files --deduplicate --cached --others --exclude-standard -- 'Geo.Python/python/tests/test_*.py')"
test_modules=()
while IFS= read -r file; do
  [[ -f "$file" ]] || continue
  module="${file#Geo.Python/python/}"
  module="${module%.py}"
  test_modules+=("${module//\//.}")
done <<< "$test_files"
if [[ ${#test_modules[@]} -eq 0 ]]; then
  echo "No non-ignored Python tests found." >&2
  exit 1
fi

cd "$python_dir"
"$python" -m unittest "${test_modules[@]}" -v

echo
echo "All tests passed."
