#!/bin/zsh
# SPDX-License-Identifier: MIT
# Cross-build and stage AppleDisplayExtIdd.dll (UMDF 2.33 / IddCx 1.8) for ARM64 Windows.
set -euo pipefail

driver=${0:A:h}
project_dir=${driver:h:h}
asahi_root=${AURORA_ASAHI_WORKSPACE:?set AURORA_ASAHI_WORKSPACE}
wdk=${WDK_ROOT:-$asahi_root/build/deps/wdk-arm64-26100.6584/package/c}
sdk=${SDK_ROOT:-$asahi_root/build/deps/windows-sdk-cpp-26100.6584/package/c}
compiler=${CLANG_CL:-/opt/homebrew/opt/llvm/bin/clang-cl}
linker=${LINKER:-$(command -v lld-link || echo /opt/homebrew/opt/lld/bin/lld-link)}
out=${OUT_DIR:-$project_dir/build/apple-display-ext-idd}
wdk_include=$wdk/Include/10.0.26100.0
sdk_include=$sdk/Include/10.0.26100.0
umdf_include=$wdk/Include/wdf/umdf/2.33
iddcx_include=$wdk/Include/um/iddcx/1.8
umdf_lib=$wdk/Lib/wdf/umdf/ARM64/2.33
iddcx_lib=$wdk/Lib/10.0.26100.0/um/arm64/iddcx/1.8
sdk_lib=$sdk/Lib/10.0.26100.0/um/arm64

mkdir -p "$out"
"$compiler" --target=aarch64-pc-windows-msvc /nologo /c /O2 /Z7 /W3 /GS- /Zl \
    /D_ARM64_ /DARM64 /D_WIN64 /DUMDF_VERSION_MAJOR=2 /DUMDF_VERSION_MINOR=33 \
    /DIDDCX_VERSION_MAJOR=1 /DIDDCX_VERSION_MINOR=8 \
    /I "$umdf_include" /I "$iddcx_include" /I "$wdk_include/um" /I "$wdk_include/shared" \
    /I "$sdk_include/um" /I "$sdk_include/shared" /I "$sdk_include/ucrt" \
    /I "$driver" /I "$project_dir/drivers/AppleDisplayExt" \
    "/Fo$out/AppleDisplayExtIdd.obj" -- "$driver/AppleDisplayExtIdd.c"

"$linker" /nologo /machine:ARM64 /dll /subsystem:windows,10.00 /entry:DllMain /debug \
    "/out:$out/AppleDisplayExtIdd.dll" "$out/AppleDisplayExtIdd.obj" \
    "$umdf_lib/WdfDriverStubUm.lib" "$iddcx_lib/IddCxStub.lib" \
    "$sdk_lib/kernel32.lib" "$sdk_lib/d3d11.lib" "$sdk_lib/dxgi.lib"
cp "$driver/AppleDisplayExtIdd.inx" "$out/AppleDisplayExtIdd.inf"
