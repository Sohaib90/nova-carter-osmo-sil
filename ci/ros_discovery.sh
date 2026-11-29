#!/usr/bin/env bash
# Sourced by every ROS task in the OSMO workflow:  source ros_discovery.sh <discovery-server-hostname>
# OSMO gives each task a DNS name ({{host:task}}); Fast DDS wants an IP in ROS_DISCOVERY_SERVER.
# The name can take a few seconds to appear after the group starts, so retry.
host="$1"
for i in $(seq 1 60); do
  ip=$(getent hosts "$host" | awk '{print $1; exit}')
  [ -n "$ip" ] && break
  sleep 2
done
if [ -z "$ip" ]; then echo "ros_discovery: cannot resolve $host" >&2; return 1 2>/dev/null || exit 1; fi
export ROS_DISCOVERY_SERVER="$ip:11811"
echo "ros_discovery: ROS_DISCOVERY_SERVER=$ROS_DISCOVERY_SERVER (domain ${ROS_DOMAIN_ID:-0}, transports ${FASTDDS_BUILTIN_TRANSPORTS:-default})"
