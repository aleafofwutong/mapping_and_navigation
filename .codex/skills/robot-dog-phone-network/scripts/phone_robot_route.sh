#!/usr/bin/env bash
set -euo pipefail

robot_network="192.168.1.0/24"
robot_ssh_host="192.168.1.103"
robot_ros_host="192.168.1.105"
phone_gateway="10.96.139.233"
apply_route=false

usage() {
  echo "Usage: $0 [--apply-route]"
  echo ""
  echo "Without arguments, inspect interfaces, routing, and robot TCP ports."
  echo "--apply-route adds/replaces only the route for $robot_network."
}

case "${1:-}" in
  "") ;;
  --apply-route) apply_route=true ;;
  -h|--help)
    usage
    exit 0
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

for required_command in ip awk nc; do
  if ! command -v "$required_command" >/dev/null 2>&1; then
    echo "Required command is unavailable: $required_command" >&2
    exit 1
  fi
done

phone_usb_if="$({ ip -o route show default || true; } | awk -v gateway="$phone_gateway" '
  $1 == "default" && $2 == "via" && $3 == gateway && $4 == "dev" {
    print $5
    exit
  }
')"

if [[ -z "$phone_usb_if" ]]; then
  echo "No default route through phone gateway $phone_gateway was found." >&2
  echo "Reconnect USB tethering, then run this script again." >&2
  exit 1
fi

if [[ ! -d "/sys/class/net/$phone_usb_if" ]]; then
  echo "Detected interface disappeared during diagnosis: $phone_usb_if" >&2
  echo "The phone probably re-enumerated. Run this script again." >&2
  exit 1
fi

phone_usb_address="$(ip -o -4 addr show dev "$phone_usb_if" | awk 'NR == 1 {print $4}')"
current_route="$(ip route get "$robot_ssh_host" 2>&1 || true)"
current_if="$(awk '
  NR == 1 {
    for (field_index = 1; field_index <= NF; field_index++) {
      if ($field_index == "dev" && field_index < NF) {
        print $(field_index + 1)
        exit
      }
    }
  }
' <<<"$current_route")"

echo "Phone USB interface : $phone_usb_if"
echo "Phone USB address   : ${phone_usb_address:-unassigned}"
echo "Phone USB gateway   : $phone_gateway"
echo "Robot network       : $robot_network"
echo "Current route       : ${current_route:-unavailable}"

if $apply_route; then
  echo "Applying scoped route for $robot_network through $phone_usb_if..."
  sudo ip route replace "$robot_network" via "$phone_gateway" dev "$phone_usb_if" metric 50
  current_route="$(ip route get "$robot_ssh_host")"
  current_if="$(awk '
    NR == 1 {
      for (field_index = 1; field_index <= NF; field_index++) {
        if ($field_index == "dev" && field_index < NF) {
          print $(field_index + 1)
          exit
        }
      }
    }
  ' <<<"$current_route")"
  echo "Updated route       : $current_route"
fi

if [[ "$current_if" != "$phone_usb_if" ]]; then
  echo "WARNING: robot traffic is not using the detected phone USB interface." >&2
  echo "Rerun with --apply-route only after explicit approval." >&2
fi

probe_port() {
  local label="$1"
  local host="$2"
  local port="$3"

  if nc -vz -w 3 "$host" "$port" >/dev/null 2>&1; then
    echo "$label reachable: $host:$port"
  else
    echo "$label unreachable: $host:$port"
  fi
}

probe_port "Robot SSH" "$robot_ssh_host" 22
probe_port "ROS master" "$robot_ros_host" 11311

echo "No SSH login, ROS publication, service call, or motion command was performed."
