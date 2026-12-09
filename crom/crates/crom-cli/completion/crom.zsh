# Completion of the crom command for zsh: crom itself says what each word may be.
# Loaded by the setup of the workspace; or: source <(crom completion zsh)
_crom() {
  local -a out
  out=("${(@f)$(crom __complete $((CURRENT - 2)) "${(@)words[2,-1]}" 2>/dev/null)}")
  case ${out[1]} in
    @files:*) _files -g "*${out[1]#@files:}" ;;
    @files) _files ;;
    @dirs) _files -/ ;;
    *) (( ${#out} )) && [[ -n ${out[1]} ]] && compadd -Q -- "${out[@]}" ;;
  esac
}
# compinit may come after this file: register the completion once it is there.
_crom_register() {
  if (( $+functions[compdef] )); then
    compdef _crom crom
    precmd_functions=(${precmd_functions:#_crom_register})
  fi
}
if (( $+functions[compdef] )); then
  compdef _crom crom
else
  precmd_functions+=(_crom_register)
fi
