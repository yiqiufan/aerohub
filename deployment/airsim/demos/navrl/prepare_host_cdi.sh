#!/usr/bin/env bash
# Host prerequisite, separate from model setup. Explicit root execution only.
# Official reference: https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/cdi-support.html
set -euo pipefail
if [[ "${1:-}" != --apply ]]; then
  cat <<'PLAN'
Host CDI preparation plan (no changes made):
- If nvidia-ctk is absent, add missing NVIDIA signed apt repository/key only.
- Install nvidia-container-toolkit-base=1.20.2-1 (no GPU driver installation).
- Generate a missing /var/run/cdi/nvidia.yaml; preserve an existing specification.
- List devices. No Docker daemon restart or daemon.json modification.
Apply from a real host terminal with: sudo bash <this-script> --apply
PLAN
  exit 0
fi
if [[ "$EUID" != 0 ]]; then
  echo 'Root is required; run this script with sudo in a host terminal.' >&2
  exit 1
fi
if ! command -v nvidia-ctk >/dev/null; then
  work="$(mktemp -d /tmp/aerohub-cdi.XXXXXX)"
  trap 'rm -rf "$work"' EXIT
  key=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
  repository=/etc/apt/sources.list.d/nvidia-container-toolkit.list
  if [[ ! -e "$key" ]]; then
    curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey -o "$work/key.asc"
    gpg --batch --dearmor -o "$work/key.gpg" "$work/key.asc"
    install -m0644 "$work/key.gpg" "$key"
  fi
  if [[ ! -e "$repository" ]]; then
    curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list -o "$work/repository.raw"
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' "$work/repository.raw" > "$work/repository.list"
    install -m0644 "$work/repository.list" "$repository"
  fi
  apt-get update
  apt-get install -y --no-install-recommends nvidia-container-toolkit-base=1.20.2-1
fi
if [[ ! -e /var/run/cdi/nvidia.yaml ]]; then
  install -d -m0755 /var/run/cdi
  nvidia-ctk cdi generate --output=/var/run/cdi/nvidia.yaml
fi
nvidia-ctk --version
nvidia-ctk cdi list
