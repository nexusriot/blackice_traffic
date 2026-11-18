# Sourced by the inner build scripts: copy /src (read-only) to a scratch
# directory, minus everything that is not source. Builds never write into the
# mounted project.
stage() {
  local dest="$1"
  rm -rf "$dest" && mkdir -p "$dest"
  tar -C /src \
      --exclude=./.git --exclude=./.venv --exclude=./build --exclude=./dist \
      --exclude=./release --exclude=./.idea --exclude=./.vscode --exclude=./.serena \
      --exclude=./.ruff_cache --exclude=./.pytest_cache --exclude='*/__pycache__' \
      --exclude=./blackice_traffic --exclude='./*.deb' --exclude='./*.spec' \
      -cf - . | tar -C "$dest" -xf -
}
