#!/usr/bin/env bash
# Execute a ROS command on the same host and domain as the Phase 2 launch.
set -euo pipefail

sim_domain=220
physical_domain=
while (($#)); do
    case "$1" in
        --domain-id|--physical-domain-id)
            if (($# < 2)) || [[ ! $2 =~ ^[0-9]{1,3}$ ]] || ((10#$2 > 232)); then
                printf '%s must be an integer in [0, 232]\n' "$1" >&2
                exit 2
            fi
            if [[ $1 == --domain-id ]]; then
                sim_domain=$((10#$2))
            else
                physical_domain=$((10#$2))
            fi
            shift 2
            ;;
        --)
            shift
            break
            ;;
        *)
            break
            ;;
    esac
done
if (($# == 0)); then
    printf 'Usage: %s [--domain-id ID] [--physical-domain-id ID] -- COMMAND [ARG ...]\n' "$0" >&2
    exit 2
fi
if [[ $sim_domain == "$physical_domain" ]]; then
    printf 'Simulation ROS domain %s collides with the physical robot domain\n' "$sim_domain" >&2
    exit 2
fi

export ROS_DOMAIN_ID="$sim_domain"
export ROS_LOCALHOST_ONLY=1
exec "$@"
