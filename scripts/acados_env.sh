# source me: points acados_template at the in-repo build
_root="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")/.." && pwd)"
export ACADOS_SOURCE_DIR="$_root/third_party/acados"
export DYLD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:${DYLD_LIBRARY_PATH}"
export LD_LIBRARY_PATH="$ACADOS_SOURCE_DIR/lib:${LD_LIBRARY_PATH}"
# macOS: the CLT 27.2 SDK's libSystem.tbd is rejected by the linker; use a working SDK for the generated solver build
[ "$(uname)" = Darwin ] && export SDKROOT="$(ls -d /Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs/MacOSX15.2.sdk /Library/Developer/CommandLineTools/SDKs/MacOSX26.sdk 2>/dev/null | head -1)"
