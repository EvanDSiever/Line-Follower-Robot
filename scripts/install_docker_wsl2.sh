#!/usr/bin/env bash
set -euo pipefail

# Installs Docker Engine + Compose v2 natively inside Ubuntu 26.04 WSL2.
echo "Installing Docker Engine, Docker Compose v2, and Buildx from Ubuntu repositories..."
sudo apt-get update
sudo apt-get install -y docker.io docker-compose-v2 docker-buildx

echo "Enabling and starting the Docker systemd service..."
sudo systemctl enable --now docker

echo "Adding user '${USER}' to the 'docker' group..."
sudo usermod -aG docker "${USER}"

echo ""
echo "Docker installation complete!"
echo "Next step: from Windows PowerShell, run 'wsl --shutdown' (or restart your WSL session)"
echo "so your 'docker' group membership takes effect without sudo, then verify with:"
echo "  docker run --rm hello-world"
