#!/bin/zsh
set -euo pipefail

project_dir="${0:A:h}"
cd "$project_dir"

echo "AYEX VTOL doğrulanmış fizik uçuşu başlatılıyor..."
./scripts/run_visual_demo.sh 1
echo
echo "Uçuş tamamlandı. Bu pencereyi kapatabilirsiniz."
read -k 1 "?Kapatmak için bir tuşa basın."
echo

