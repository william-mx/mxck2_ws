#!/bin/bash
# Create the customer buttons; start only Portainer and the shared MCU agent.
set -euo pipefail

workspace_dir=$(cd "$(dirname "$0")/.." && pwd)
demo_env="$workspace_dir/.devcontainer/customer-demo.env"
if [[ ! -f "$workspace_dir/install/setup.bash" ]]; then
    echo "Build this workspace with colcon inside the development container first; see README.md." >&2
    exit 1
fi
if [[ ! -x /opt/SEGGER/JLink/JLinkExe ]]; then
    echo "Install SEGGER J-Link on the Jetson using the MXcarkit host setup before starting micro." >&2
    exit 1
fi
if [[ ! -f "$demo_env" ]]; then
    cp "$demo_env.example" "$demo_env"
    echo "Set LIDAR_PORT and ROS_DOMAIN_ID in $demo_env, then run this script again." >&2
    exit 1
fi

umask 077
mkdir -p "$workspace_dir/.customer-demo"
password_file="$workspace_dir/.customer-demo/portainer-admin-password"
if [[ ! -s "$password_file" ]]; then
    python3 -c 'import secrets; print(secrets.token_urlsafe(24), end="")' > "$password_file"
fi

compose=(docker compose --env-file "$demo_env" -f "$workspace_dir/.devcontainer/docker-compose.all.yml")
"${compose[@]}" config --quiet
"${compose[@]}" --profile demo create
"${compose[@]}" up -d portainer micro

echo "Portainer: https://localhost:9443 through the customer SSH tunnel (user: admin)."
echo "Initial password: $password_file"
echo "Demo containers are ready. Start individual containers in Portainer."
