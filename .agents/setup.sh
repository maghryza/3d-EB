#!/usr/bin/env bash
set -euo pipefail

# Idempotent environment setup for 3d-EB (3D design modelling & 3D viewer)
SUDO=""
if [ "$(id -u)" -ne 0 ] && command -v sudo >/dev/null 2>&1; then
  SUDO="sudo"
fi

# 1. System 3D modelling, headless OpenGL/X11 rendering, and Blender Python deps
APT_PACKAGES=(
  openscad
  blender
  assimp-utils
  libosmesa6
  libglu1-mesa
  libxrender1
  libxi6
  libxxf86vm1
  libxfixes3
  libxkbcommon0
  xvfb
  python3-numpy
  python3-requests
  python3-zstandard
)

MISSING_APT=()
for pkg in "${APT_PACKAGES[@]}"; do
  if ! dpkg -s "$pkg" >/dev/null 2>&1; then
    MISSING_APT+=("$pkg")
  fi
done

if [ "${#MISSING_APT[@]}" -gt 0 ]; then
  $SUDO env DEBIAN_FRONTEND=noninteractive apt-get update -qq
  $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends "${MISSING_APT[@]}"
fi

# 2. Blender wrapper using system Python so Blender's embedded Python avoids
#    pyenv/venv ABI mismatches when importing ctypes/numpy/glTF add-ons.
mkdir -p "$HOME/.local/bin"
cat <<'EOF' > "$HOME/.local/bin/blender"
#!/usr/bin/env bash
exec env -u VIRTUAL_ENV PATH="/usr/bin:/bin:$PATH" /usr/bin/blender "$@"
EOF
chmod +x "$HOME/.local/bin/blender"

# 3. Python 3D CAD, mesh modelling, visualization, and biomedical imaging venv
VENV_DIR="$HOME/.venvs/3d-eb"
mkdir -p "$HOME/.venvs"
if [ ! -x "$VENV_DIR/bin/python" ]; then
  python3 -m venv --system-site-packages "$VENV_DIR"
fi

"$VENV_DIR/bin/pip" install --no-input --quiet --upgrade pip
"$VENV_DIR/bin/pip" install --no-input --quiet \
  numpy \
  scipy \
  matplotlib \
  trimesh \
  manifold3d \
  mapbox-earcut \
  shapely \
  rtree \
  networkx \
  numpy-stl \
  build123d \
  pyvista \
  pydicom \
  nibabel \
  scikit-image \
  pygltflib

# 4. Node.js 3D viewer and glTF pipeline tools (installed under $HOME)
NPM_GLOBAL_DIR="$HOME/.npm-global"
mkdir -p "$NPM_GLOBAL_DIR"
npm config set prefix "$NPM_GLOBAL_DIR" >/dev/null 2>&1 || true

NEED_NPM_INSTALL=0
for bin in vite tsc gltf-transform serve; do
  if [ ! -x "$NPM_GLOBAL_DIR/bin/$bin" ]; then
    NEED_NPM_INSTALL=1
  fi
done
if [ ! -d "$NPM_GLOBAL_DIR/lib/node_modules/three" ] || [ ! -d "$NPM_GLOBAL_DIR/lib/node_modules/@types/three" ]; then
  NEED_NPM_INSTALL=1
fi

if [ "$NEED_NPM_INSTALL" -eq 1 ]; then
  npm install -g --no-audit --no-fund --silent \
    vite \
    typescript \
    @gltf-transform/cli \
    serve \
    three \
    @types/three
fi

# 5. Persist PATH and environment variables idempotently in ~/.bashrc
touch "$HOME/.bashrc"
sed -i '/case \$- in/,/esac/d' "$HOME/.bashrc" 2>/dev/null || true

ensure_bashrc_line() {
  local line="$1"
  grep -qxF "$line" "$HOME/.bashrc" || echo "$line" >> "$HOME/.bashrc"
}

ensure_bashrc_line 'export VIRTUAL_ENV="$HOME/.venvs/3d-eb"'
ensure_bashrc_line 'export NODE_PATH="$HOME/.npm-global/lib/node_modules${NODE_PATH:+:$NODE_PATH}"'
ensure_bashrc_line 'export PYVISTA_OFF_SCREEN=true'
ensure_bashrc_line 'export PATH="$HOME/.local/bin:$HOME/.venvs/3d-eb/bin:$HOME/.npm-global/bin:$PATH"'
