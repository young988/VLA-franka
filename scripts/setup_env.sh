#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LEROBOT_DIR="${ROOT_DIR}/lerobot"
LEROBOT_COMMIT="b07adcc5e3ce42c26a248236dbb3571f84c28c43"
PATCH_FILE="${ROOT_DIR}/patches/lerobot-0.7.1-franka-teleop.patch"

echo "[1/4] Checking Python environment..."
python --version
python - <<'PY'
import sys
if sys.version_info < (3, 12):
    raise SystemExit("Python >= 3.12 is required.")
PY

echo "[2/4] Preparing LeRobot (${LEROBOT_COMMIT:0:9})..."
if [ ! -d "${LEROBOT_DIR}/.git" ]; then
  git clone https://github.com/huggingface/lerobot.git "${LEROBOT_DIR}"
  git -C "${LEROBOT_DIR}" checkout "${LEROBOT_COMMIT}"
fi

if [ -f "${PATCH_FILE}" ]; then
  if git -C "${LEROBOT_DIR}" apply --check "${PATCH_FILE}" 2>/dev/null; then
    echo "Applying ${PATCH_FILE}..."
    git -C "${LEROBOT_DIR}" apply "${PATCH_FILE}"
  else
    echo "Patch already applied or local changes present in ${LEROBOT_DIR}; skipping git apply."
  fi
fi

echo "[3/4] Installing LeRobot and hardware dependencies..."
python -m pip install -e "${LEROBOT_DIR}[core_scripts,intelrealsense,feetech]"

echo "[4/4] Installing Franka and U-Arm plugins in editable mode..."
python -m pip install --no-deps --no-build-isolation -e "${ROOT_DIR}/lerobot_robot_franka"
python -m pip install --no-deps --no-build-isolation -e "${ROOT_DIR}/lerobot_teleoperator_uarm"
python -m pip install "pylibfranka>=0.21.3,<0.22" "pyserial>=3.5,<4" "pynput>=1.7.8,<1.9" "pytest>=8" "ruff>=0.9"

echo "Done! Verify with:"
echo "  lerobot-franka-check --features-only"
echo "  lerobot-uarm-check --mock --duration=2"
