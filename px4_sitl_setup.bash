#!/usr/bin/env bash

# This script must be sourced so these exports land in the current shell before
# PX4 SITL is started. PX4 reads PX4_HOME_* at startup to place the simulated
# vehicle near the GV simulator origin used by this project.
if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "Run this with: source ${BASH_SOURCE[0]}"
  exit 1
fi

# Kingston-area test origin used by notes.txt and simulated_vehicle_node.
export PX4_HOME_LAT="44.2253"
export PX4_HOME_LON="-76.4951"
export PX4_HOME_ALT="0.0"
