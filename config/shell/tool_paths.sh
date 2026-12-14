# Expose Codon and PlatformIO launchers without selecting PlatformIO's Python for ROS.
_robu_path=":${PATH}:"
while [[ "$_robu_path" == *":$HOME/.platformio/penv/bin:"* ||
         "$_robu_path" == *":$HOME/.local/bin:"* ||
         "$_robu_path" == *":$HOME/.codon/bin:"* ]]; do
    _robu_path="${_robu_path/":$HOME/.platformio/penv/bin:"/:}"
    _robu_path="${_robu_path/":$HOME/.local/bin:"/:}"
    _robu_path="${_robu_path/":$HOME/.codon/bin:"/:}"
done
_robu_path="${_robu_path#:}"
_robu_path="${_robu_path%:}"
export PATH="$HOME/.local/bin:$HOME/.codon/bin:$_robu_path"
unset _robu_path
