#!/usr/bin/env bash
# Private CPython 3.12 / Linux x86_64 wheels for Newton SensorCamera on R580.
set -euo pipefail
[[ $(uname -sm) == "Linux x86_64" ]] || { echo "Requires Linux x86_64" >&2; exit 1; }
out=${1:-output/$(date +%y%m%d-%H%M%S)-optix90}
mkdir -p "$out"
cd "$out"
mkdir build dist
export TMPDIR="$PWD/build" UV_CACHE_DIR="$PWD/build/uv" PYTHONDONTWRITEBYTECODE=1
uv venv --python 3.12 build/env
py=$PWD/build/env/bin/python
uv pip install --python "$py" pybind11==3.0.1 nvidia-cuda-runtime-cu12==12.9.79 nvidia-cuda-nvcc-cu12==12.9.86 wheel==0.48.0
fetch() {
    curl -fsSL "https://codeload.github.com/NVIDIA/$1/tar.gz/refs/tags/$2" -o "build/$1.tar.gz"
    echo "$3  build/$1.tar.gz" | sha256sum -c -
    mkdir "build/$1"
    tar xzf "build/$1.tar.gz" -C "build/$1" --strip-components=1
}
fetch optix-dev v9.0.0 069a5860040ea611e7eb6317f8e3bb0f0d54a5acac744568f7290d7cb8711c05
fetch otk-pyoptix v9.1.2 876c197345e41a4ed9eb40914013dc3dac8ba6e4ee44c62d5f3af665faa344fe
fetch warp-optix v0.3.3 e6b213e5ab87d18615913e5fa6f02878f4f95ef8f465af193e95f289461599a0
mkdir build/py build/wo
cp -R build/otk-pyoptix/src/optix build/py/
cp -R build/warp-optix/warp_optix/warp_optix build/wo/
wo=build/wo/warp_optix
cp -R build/optix-dev/include "$wo/"
# Keep the extension and upstream type-layout checks. The SDK version is
# separate from the Python wrapper version.
sed -i 's/90100/90000/;s/9\.1\.0/9.0.0/g;s/py::str(upstream_version)/py::repr(upstream_version)/;s/py::str(optix_version())/py::repr(optix_version())/' build/warp-optix/src/extension.cpp
sed -i 's/(9, 1, 0)/(9, 0, 0)/;s/9\.1\.0/9.0.0/g;s/9\.1\.2/9.1.2+asp.sdk90/g' "$wo/_src/backend.py"
# The SDK 9.0 cluster API lacks two limits. Disable this unused feature.
sed -i '/m.def("getClusterProperties"/,/^    });/c\    m.def("getClusterProperties", [](const pyoptix::DeviceContext\&) { throw std::runtime_error("Cluster builds require SDK 9.1"); });' build/warp-optix/src/clusters.h
# NVRTC on 9.0 does not expose cooperative vectors. A hit changes on every
# subsample, so prevent NVRTC from hoisting its UV read out of the loop.
sed -i '/^\/\/ Cooperative vectors/i #if OPTIX_VERSION >= 90100
/^}  \/\/ namespace wp/i #endif' "$wo/_native/include/warp_optix_builtins.h"
sed -i '/_optix_hitobject_get_triangle_barycentrics,/s/asm(/asm volatile(/' "$wo/include/internal/optix_device_impl.h"
cuda=$PWD/build/env/lib/python3.12/site-packages/nvidia
flags=(-std=c++17 -O1 -fPIC -shared -fvisibility=hidden -I"$wo/include" -I"$cuda/cuda_runtime/include" -I"$cuda/cuda_nvcc/include")
read -ra inc <<< "$("$py" -m pybind11 --includes)"
ext=$("$py" -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
"${CXX:-g++}" "${flags[@]}" "${inc[@]}" build/otk-pyoptix/src/main.cpp -o "build/py/optix/_optix$ext" -L"$cuda/cuda_runtime/lib" -lcudart_static -lculibos -ldl -lrt -lpthread
"${CXX:-g++}" "${flags[@]}" "${inc[@]}" build/warp-optix/src/extension.cpp -o "$wo/_ext$ext" -ldl
pack() {
    local info="build/$1/$2-$3.dist-info"
    mkdir -p "$info/licenses"
    cp "build/$4"/{LICENSE.txt,OptiX_LICENSE.txt} "$info/licenses/"
    cp build/optix-dev/LICENSE.txt "$info/licenses/OptiX-9.0.txt"
    if [[ $1 == wo ]]; then cp -r build/warp-optix/{LICENSE.md,THIRD_PARTY_NOTICES.txt,licenses} "$info/licenses/"; fi
    printf 'Wheel-Version: 1.0\nGenerator: as-pictured\nRoot-Is-Purelib: false\nTag: cp312-cp312-linux_x86_64\n' >"$info/WHEEL"
    printf 'Metadata-Version: 2.1\nName: %s\nVersion: %s\nRequires-Python: ==3.12.*\n' "$2" "$3" >"$info/METADATA"
    if [[ $1 == wo ]]; then
        printf 'Requires-Dist: pyoptix==9.1.2+asp.sdk90\nRequires-Dist: warp-lang==1.20.1+cu12\nRequires-Dist: numpy>=1.20\n' >>"$info/METADATA"
    fi
    "$py" -m wheel pack "build/$1" -d dist
}
pack py pyoptix 9.1.2+asp.sdk90 otk-pyoptix
pack wo warp_optix 0.3.3+asp.sdk90 warp-optix
