#!/bin/bash
set -e
cd "$(dirname "$0")"
docker compose -f .devcontainer/docker-compose.yml exec dev bash
