#!/usr/bin/env bash
# Bash completion for riggu (sourced by scripts/env.sh). Candidates come from the CLI
# itself: riggu _complete <words before the cursor>.

_riggu_complete() {
  local cur=${COMP_WORDS[COMP_CWORD]} IFS=$'\n'
  local words=("${COMP_WORDS[@]:1:COMP_CWORD-1}")
  mapfile -t COMPREPLY < <(compgen -W "$("${COMP_WORDS[0]}" _complete "${words[@]}" 2>/dev/null)" -- "$cur")
}
complete -o default -F _riggu_complete riggu ./riggu
