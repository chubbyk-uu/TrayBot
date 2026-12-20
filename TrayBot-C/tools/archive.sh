#!/usr/bin/env bash
# 保留可独立构建的源文件及原始设计资料，不包含构建缓存和运行日志。
set -euo pipefail
cd "$(dirname "$0")/../.."
file=$1
[[ ! -e $file ]]
zip -q -r "$file" AGENTS.md README.md .gitattributes .gitignore restore.sh TrayBot-V1-V2.sha256 \
    TrayBot-C/{.clang-format,.gitignore,CMakeLists.txt,*.md,*.json,*.py,*.png,*.svg,*.gif,requirements*.txt,docs,include,reference,src,results,tests,tools} -x '*/__pycache__/*' '*.pyc'
unzip -tq "$file"
