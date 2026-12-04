#!/usr/bin/env bash
# M8 OCCT probe build — root-free sysroot at .spike/occt-sysroot (7.6.3 debs).
# Usage: ./run.sh [--link-truck]   (truck cross-read rung is a cargo test, not here)
set -euo pipefail
cd "$(dirname "$0")"
SYS="$(cd ../../.. && pwd)/.spike/occt-sysroot"
LIB="$SYS/usr/lib/x86_64-linux-gnu"
INC="$SYS/usr/include/opencascade"
[ -d "$INC" ] || { echo "missing sysroot: $INC (apt-get download the libocct-*-dev debs + extract)"; exit 1; }

# minimal TK set the shim actually uses (all-TK pulls visualization libs whose
# peers are absent from the dev-deb sysroot)
TKARGS="-lTKernel -lTKMath -lTKBRep -lTKTopAlgo -lTKGeomBase -lTKGeomAlgo \
  -lTKG3d -lTKG2d -lTKPrim -lTKBO -lTKBool -lTKFillet -lTKOffset -lTKMesh \
  -lTKSTEP -lTKSTEP209 -lTKSTEPAttr -lTKSTEPBase -lTKXSBase -lTKXDESTEP \
  -lTKXCAF -lTKCAF -lTKLCAF -lTKCDF -lTKBin -lTKBinL -lTKStd -lTKStdL"

if [ ! -f libocctshim.so ] || [ shim.cpp -nt libocctshim.so ]; then
  echo "[run.sh] compiling shim.cpp..."
  g++ -std=c++17 -O1 -fPIC shim.cpp \
    -I"$INC" \
    -shared -o libocctshim.so \
    -L"$LIB" -Wl,--no-as-needed $TKARGS -lTKernel \
    -Wl,-rpath,"$LIB"
fi

if [ ! -f probe ] || [ probe.rs -nt probe ] || [ libocctshim.so -nt probe ]; then
  echo "[run.sh] compiling probe.rs..."
  rustc -O probe.rs -o probe \
    -L. -locctshim \
    -C link-arg=-Wl,-rpath,"$(pwd)" -C link-arg=-Wl,-rpath,"$LIB"
fi

echo "[run.sh] running probe..."
export LD_LIBRARY_PATH="$LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
ART="$(cd ../../ && pwd)/spike-artifacts" ./probe
