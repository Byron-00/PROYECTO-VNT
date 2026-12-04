#!/usr/bin/env bash
set -eo pipefail
case "${1:-}" in
  clean|obstacles) scenario="$1" ;;
  *) echo "Uso: bash scripts/four_cars/record_four_cars.sh clean|obstacles"; exit 1 ;;
esac
source /opt/ros/humble/setup.bash
source "$HOME/F1Tenth-Repository/install/setup.bash"
source "$HOME/PROYECTO-VNT/install/setup.bash"
mkdir -p "$HOME/f1tenth_runs/bags/four_cars"
ros2 bag record -s sqlite3 \
  -o "$HOME/f1tenth_runs/bags/four_cars/${scenario}_$(date +%Y%m%d_%H%M%S)" \
  /scan /drive /ego_racecar/odom \
  /opp_scan /opp_drive /opp_racecar/odom \
  /opp2_scan /opp2_drive /opp2_racecar/odom \
  /opp3_scan /opp3_drive /opp3_racecar/odom \
  /clock /four_car/status /four_car/events /four_car/all_passed
