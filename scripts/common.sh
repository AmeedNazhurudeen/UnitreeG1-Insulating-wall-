# Sourced by the other scripts. Not executable on its own.
set -euo pipefail
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cfg() { python3 "$REPO_DIR/scripts/cfg.py" "$@"; }

require_env() {
  if [[ "${CONDA_DEFAULT_ENV:-}" != "$1" ]]; then
    echo "ERROR: activate the '$1' conda env first:  conda activate $1" >&2
    exit 1
  fi
}

run() { echo "+ $*"; if [[ "${DRY_RUN:-0}" == 1 ]]; then return 0; fi; "$@"; }

# merge_flags DEFAULTS_ARRAY_NAME "$@": prints defaults (minus any --key the user also passed) then user args,
# one per line. Lets callers override any config-derived --key=value.
merge_flags() {
  local -n _defs=$1; shift
  local d k skip u
  for d in "${_defs[@]}"; do
    k="${d%%=*}"; skip=0
    for u in "$@"; do [[ "${u%%=*}" == "$k" ]] && skip=1; done
    [[ $skip == 0 ]] && printf '%s\n' "$d"
  done
  for u in "$@"; do printf '%s\n' "$u"; done
}
