#!/bin/zsh
# SPDX-License-Identifier: MIT
# Cross-build and stage AppleDisplayExt.sys (KMDF) + dispext_ctl.exe for ARM64 Windows.
set -euo pipefail

driver=${0:A:h}
project_dir=${driver:h:h}
asahi_root=${AURORA_ASAHI_WORKSPACE:?set AURORA_ASAHI_WORKSPACE}
wdk=${WDK_ROOT:-$asahi_root/build/deps/wdk-arm64-26100.6584/package/c}
sdk=${SDK_ROOT:-$asahi_root/build/deps/windows-sdk-cpp-26100.6584/package/c}
compiler=${CLANG_CL:-/opt/homebrew/opt/llvm/bin/clang-cl}
linker=${LINKER:-$(command -v lld-link || echo /opt/homebrew/opt/lld/bin/lld-link)}
out=${OUT_DIR:-$project_dir/build/apple-display-ext}
shim=$out/wdk-clang-include
wdk_include=$wdk/Include/10.0.26100.0
sdk_include=$sdk/Include/10.0.26100.0
wdf_include=$wdk/Include/wdf/kmdf/1.33
wdf_lib=$wdk/Lib/wdf/kmdf/ARM64/1.33
wdk_lib=$wdk/Lib/10.0.26100.0/km/ARM64

mkdir -p "$out" "$shim"
cp "$wdk_include/km/wdm.h" "$shim/wdm.h"
sed -i.bak 's/\&##_variable/\&_variable/' "$shim/wdm.h"

typeset -a includes flags sources objects
includes=(
    /I "$shim" /I "$wdf_include"
    /I "$wdk_include/km/crt" /I "$wdk_include/km" /I "$wdk_include/shared"
    /I "$sdk_include/shared" /I "$sdk_include/ucrt"
    /I "$driver" /I "$project_dir/drivers/AppleDisplay" /I "$project_dir/drivers/AppleDart"
    /I "$project_dir/drivers/AppleRtkit" /I "$project_dir/drivers/AppleDcp" /I "$project_dir/drivers/AppleTypeC"
)
flags=(
    --target=aarch64-pc-windows-msvc /nologo /c /O2 /Z7 /W3 /kernel /GS-
    /Zl /clang:-mgeneral-regs-only
    /D_ARM64_ /DARM64 /D_WIN64 /D_KERNEL_MODE /DPOOL_NX_OPTIN=1
    /DKMDF_VERSION_MAJOR=1 /DKMDF_VERSION_MINOR=33
    /DNTDDI_VERSION=0x0A000010 /D_WIN32_WINNT=0x0A00
)
sources=(
    "$driver/AppleDisplayExt.c"
    "$project_dir/drivers/AppleDisplay/AppleDisplayDartPlatform.c"
    "$project_dir/drivers/AppleDart/AppleDartCore.c"
    "$project_dir/drivers/AppleDart/AppleDartHandoffCore.c"
    "$project_dir/drivers/AppleDart/AppleDartInheritedLookupCore.c"
    "$project_dir/drivers/AppleDart/AppleDartT8110DomainCore.c"
    "$project_dir/drivers/AppleDart/AppleDartT8110HandoffMmioCore.c"
    "$project_dir/drivers/AppleRtkit/AppleAscCore.c"
    "$project_dir/drivers/AppleRtkit/AppleRtkitCore.c"
    "$project_dir/drivers/AppleRtkit/AppleRtkitRuntimeCore.c"
    "$project_dir/drivers/AppleRtkit/AppleAfkCore.c"
    "$project_dir/drivers/AppleRtkit/AppleAfkRuntimeCore.c"
    "$project_dir/drivers/AppleDcp/AppleDcpRtkitTransportCore.c"
    "$project_dir/drivers/AppleDcp/AppleDcpAfkTransportCore.c"
    "$project_dir/drivers/AppleDcp/AppleDcpServiceCore.c"
    "$project_dir/drivers/AppleDcp/AppleDcpIbootCore.c"
    "$project_dir/drivers/AppleDcp/AppleDcpIbootRuntimeCore.c"
    "$project_dir/drivers/AppleDcp/AppleDcpDptxCore.c"
)
objects=()
for source in $sources; do
    object=$out/${source:t:r}.obj
    "$compiler" $flags $includes "/Fo$object" -- "$source"
    objects+=("$object")
done

"$linker" /nologo /machine:ARM64 /driver /subsystem:native,10.00 /entry:FxDriverEntry /debug \
    "/out:$out/AppleDisplayExt.sys" $objects \
    "$wdf_lib/wdfdriverentry.lib" "$wdf_lib/wdfldr.lib" "$wdk_lib/ntoskrnl.lib" "$wdk_lib/hal.lib"
cp "$driver/AppleDisplayExt.inx" "$out/AppleDisplayExt.inf"
