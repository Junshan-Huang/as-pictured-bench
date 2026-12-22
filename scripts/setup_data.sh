#!/usr/bin/env bash
# Fetch third-party code and the OrganizeIt dataset (10 GB archive, ~14 GB extracted).
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p external data/raw logs
simple_rua_rev=158c013da36b5c52d252c45380495f6b0e91d845
if [ ! -d external/SimpleRUA ]; then
  git clone --no-checkout https://github.com/junshan-huang/SimpleRUA external/SimpleRUA
  git -C external/SimpleRUA checkout --detach "$simple_rua_rev"
fi
[ -d external/OrganizeIt ] || git clone https://github.com/ru-arcl/OrganizeIt external/OrganizeIt
if [ ! -d data/raw/OrganizeIt-Dataset ]; then
  hf download JunshanHuang/OrganizeIt-Dataset --repo-type dataset --local-dir data/raw/organizeit_hf
  tar -xzf data/raw/organizeit_hf/OrganizeIt-Dataset.tar.gz -C data/raw
fi
(cd data/raw/OrganizeIt-Dataset && sha256sum --check --quiet SHA256SUMS)
echo "data ready: data/raw/OrganizeIt-Dataset"
