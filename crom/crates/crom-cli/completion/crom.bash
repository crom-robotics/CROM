# Completion of the crom command for bash: crom itself says what each word may be.
# Loaded by the setup of the workspace; or: source <(crom completion bash)
_crom() {
  local cur=${COMP_WORDS[COMP_CWORD]} out IFS=$'\n'
  out=$(crom __complete "$((COMP_CWORD - 1))" "${COMP_WORDS[@]:1}" 2>/dev/null) || return 0
  case $out in
    @files:*)
      local ext=${out#@files:}
      COMPREPLY=($(compgen -d -- "$cur") $(compgen -f -X "!*$ext" -- "$cur"))
      compopt -o filenames 2>/dev/null ;;
    @files)
      COMPREPLY=($(compgen -f -- "$cur"))
      compopt -o filenames 2>/dev/null ;;
    @dirs)
      COMPREPLY=($(compgen -d -- "$cur"))
      compopt -o filenames 2>/dev/null ;;
    *)
      COMPREPLY=($out) ;;
  esac
}
complete -F _crom crom
