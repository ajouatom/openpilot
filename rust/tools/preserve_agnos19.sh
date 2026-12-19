#!/usr/bin/env bash
# Run once on the original C4 before its 20.8 trial. Leave the OS and the
# standard SDK untouched. Build and runtime files are kept separately.
set -euo pipefail
umask 022
[[ -f /AGNOS && $(< /VERSION) == 19.8-carrot-bt1 && $(uname -m) == aarch64 ]]
case "$(tr -d '\0\r\n' < /sys/firmware/devicetree/base/model)" in
  "comma mici"|"comma c4"|mici|c4) ;;
  *) echo 'This preparation is for the C4 trial' >&2; exit 2 ;;
esac
store=${OPENPILOT_BUILD_STORE:-/data/openpilot-build}
dest="$store/agnos19"
[[ ! -e $dest && ! -L $dest ]] || { echo "Already exists: $dest" >&2; exit 1; }
mkdir -p "$store"
[[ $(df -Pm "$store" | awk 'NR==2 { print $4 }') -ge 3072 ]] || { echo 'Insufficient free space' >&2; exit 1; }
stage=$(mktemp -d "$store/.agnos19.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
multi=aarch64-linux-gnu
lib=$stage/lib/$multi
mkdir -p "$stage"/{bin,share,lib/gcc,libexec,lib/llvm-18/lib,lib/clang,runtime} "$lib"
cp -a /usr/lib/gcc/"$multi" "$stage/lib/gcc/"
cp -a /usr/libexec/gcc "$stage/libexec/"
cp -a /usr/include "$stage/"
cp -a /usr/share/cmake-3.28 "$stage/share/"
cp -a /usr/lib/llvm-18/lib/clang/18 "$stage/lib/clang/"
for tool in gcc g++; do
  cp -L "/usr/bin/$multi-$tool-13" "$stage/bin/"
  ln -s "$multi-$tool-13" "$stage/bin/$tool"
done
ln -s gcc "$stage/bin/cc"
ln -s g++ "$stage/bin/c++"
cp -L /usr/bin/{zstd,cmake} "$stage/bin/"
cp -L /usr/lib/llvm-18/lib/libclang.so.1 "$stage/lib/llvm-18/lib/libclang.so.1"
ln -s libclang.so.1 "$stage/lib/llvm-18/lib/libclang.so"
# Retain the host tools' shared dependencies without overriding the OS loader.
ldd /usr/bin/{cmake,gcc,g++,zstd} /usr/libexec/gcc/"$multi"/13/{cc1,cc1plus,collect2} \
    /usr/lib/llvm-18/lib/libclang.so.1 |
  awk '$2 == "=>" && $3 ~ /^\// {print $3}' | sort -u |
  while read -r dep; do
    case "${dep##*/}" in libc.so.*|libm.so.*|libdl.so.*|libpthread.so.*|libresolv.so.*|librt.so.*) continue ;; esac
    cp -L "$dep" "$lib/"
  done
for name in ssl crypto; do
  ln -s "lib$name.so.3" "$lib/lib$name.so"
done
cp -L /usr/lib/"$multi"/libx264.so.164 "$stage/runtime/"
# Check the copied binaries from the relocated tree before publishing it.
export LD_LIBRARY_PATH="$lib"
"$stage/bin/zstd" --version
"$stage/bin/cmake" --version
printf 'int main(void){return 0;}\n' | "$stage/bin/gcc" -x c - -o "$stage/test-c"
printf '#include <string>\nint main(){return std::string("C4").size()!=2;}\n' |
  "$stage/bin/g++" -x c++ - -o "$stage/test-cxx"
"$stage/test-c"
"$stage/test-cxx"
rm "$stage/test-c" "$stage/test-cxx"
python3 -I -c 'import ctypes,sys; ctypes.CDLL(sys.argv[1]); ctypes.CDLL(sys.argv[2])' \
  "$stage/lib/llvm-18/lib/libclang.so" "$stage/runtime/libx264.so.164"
printf '19.8-carrot-bt1\n' > "$stage/.ready"
mv -T "$stage" "$dest"
trap - EXIT
echo "Saved C4 build tools and video codec to $dest"
