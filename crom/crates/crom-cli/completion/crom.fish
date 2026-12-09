# Completion of the crom command for fish: crom itself says what each word may be.
# crom completion fish | source   (or save it in ~/.config/fish/completions/crom.fish)
function __crom_complete
    set -l words (commandline -opc)
    set -l current (commandline -ct)
    set -l out (crom __complete (math (count $words) - 1) $words[2..-1] $current 2>/dev/null)
    switch "$out[1]"
        case '@files:*'
            # Directories to go into, and the files of that extension.
            set -l ext (string replace '@files:' '' -- $out[1])
            for f in $current*
                if test -d $f
                    echo $f/
                else if string match -q -- "*$ext" $f
                    echo $f
                end
            end
        case '@files'
            __fish_complete_path $current
        case '@dirs'
            __fish_complete_directories $current
        case '*'
            printf '%s\n' $out
    end
end
complete -c crom -f -a '(__crom_complete)'
