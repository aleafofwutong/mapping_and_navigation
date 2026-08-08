---
name: robot-dog-phone-network
description: Diagnose and restore Linux connectivity to a DeepRobotics robot when a phone provides USB tethering while its Wi-Fi is connected to the robot network. Use when SSH at 192.168.1.103 or the ROS master at 192.168.1.105:11311 is unreachable, traffic incorrectly uses the computer Wi-Fi gateway, the phone USB interface repeatedly changes among enx names, or a narrowly scoped route to 192.168.1.0/24 must be checked or applied safely.
---

# Robot Dog Phone Network

Restore the network path through phone USB tethering without relying on a fixed
Linux interface name.

## Safety Boundary

- Diagnose with read-only commands first.
- Never store or print SSH passwords.
- Never publish ROS topics, call ROS services, start navigation, or access a
  motion SDK while repairing connectivity.
- Request explicit approval before changing a route or opening an SSH session.
- Change only the route for `192.168.1.0/24`; leave default routes unchanged.
- Stop when the phone gateway cannot be identified. Do not guess an interface.

## Known Network Layout

- Robot SSH host: `192.168.1.103:22`
- Robot ROS master: `192.168.1.105:11311`
- Phone USB gateway: `10.96.139.233`
- Robot subnet: `192.168.1.0/24`
- Phone USB interfaces may be renamed after every reconnect, commonly to an
  `enx...` name.

## Workflow

1. Run the bundled script without mutation:

   ```bash
   scripts/phone_robot_route.sh
   ```

2. Confirm that it finds the current interface associated with gateway
   `10.96.139.233`.

3. Inspect `ip route get 192.168.1.103`. If it uses the computer Wi-Fi interface
   or gateway instead of the phone USB interface, explain the conflict.

4. After explicit user approval, apply only the robot-subnet route:

   ```bash
   scripts/phone_robot_route.sh --apply-route
   ```

   The script invokes `sudo ip route replace`. If privilege elevation is not
   available, report that fact; do not broaden the route or alter default routes.

5. Verify TCP reachability. A failed ICMP ping is not decisive because phones and
   robot hosts may block ICMP:

   ```bash
   nc -vz -w 5 192.168.1.103 22
   nc -vz -w 5 192.168.1.105 11311
   ```

6. Open SSH only when the user asks for login:

   ```bash
   ssh ysc@192.168.1.103
   ```

   Let SSH prompt securely. Do not place credentials in commands, files, logs,
   shell history, or skill resources.

7. For ROS validation, restrict initial checks to read-only operations such as
   `rostopic list`, `rostopic info`, and `rosnode list`. Confirm the active local
   source address before setting `ROS_IP`.

## Failure Interpretation

- `ip route get` selects `wlp...` and a non-phone gateway: the robot-subnet route
  is missing.
- `Cannot find device enx...`: the phone reconnected and received a new interface
  name. Rerun diagnosis and use the newly detected name.
- SSH and ROS ports both time out after the route is correct: check phone Wi-Fi,
  hotspot/tether forwarding, and robot addresses.
- ROS topics are listed but no messages arrive: inspect node URIs for an invalid
  hostname separately; do not treat that as a routing failure.

The route is normally temporary and may disappear after USB disconnect or reboot.
