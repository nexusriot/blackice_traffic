# Release build environment for the Windows installer, built on Linux.
#
# Wine runs the official Windows CPython (from the digest-pinned base in
# packaging/images.env), PyInstaller produces a genuine Windows executable,
# and NSIS — which runs natively on Linux — wraps it in an installer. Python
# packages come from the hash-pinned packaging/lock/windows.txt; the build
# itself runs with --network none.
ARG BASE
FROM ${BASE}

# apt from snapshot.debian.org at a fixed moment (packaging/images.env), so
# system packages are pinned as firmly as the Python ones.
ARG DEBIAN_SNAPSHOT
# An end-of-life release (bullseye) gets its final point release only: its
# security pool is no longer served, and nothing installed here ships in the
# artefacts — these packages exist for PyInstaller's dependency scan and the
# packaging tools.
RUN . /etc/os-release \
 && rm -f /etc/apt/sources.list.d/* \
 && snap="http://snapshot.debian.org/archive" \
 && echo "deb [check-valid-until=no] $snap/debian/${DEBIAN_SNAPSHOT} ${VERSION_CODENAME} main" > /etc/apt/sources.list \
 && if [ "$VERSION_CODENAME" != bullseye ]; then \
      echo "deb [check-valid-until=no] $snap/debian/${DEBIAN_SNAPSHOT} ${VERSION_CODENAME}-updates main" >> /etc/apt/sources.list; \
      echo "deb [check-valid-until=no] $snap/debian-security/${DEBIAN_SNAPSHOT} ${VERSION_CODENAME}-security main" >> /etc/apt/sources.list; \
    fi \
 && printf 'Acquire::Retries "5";\n' > /etc/apt/apt.conf.d/80retries

# nsis — makensis, native Linux build of the Windows installer compiler
# zip  — the portable (no-install) archive
RUN apt-get update && apt-get install -y --no-install-recommends nsis zip \
 && rm -rf /var/lib/apt/lists/*

COPY lock/windows.txt /tmp/lock.txt
RUN cp /tmp/lock.txt "$WINEPREFIX/drive_c/lock.txt" \
 && wine python -m pip install --no-cache-dir --disable-pip-version-check \
      --require-hashes --no-deps --only-binary=:all: -r "C:\\lock.txt" \
 && rm /tmp/lock.txt "$WINEPREFIX/drive_c/lock.txt" \
 && wineserver -w

ENV PYTHONDONTWRITEBYTECODE=1 \
    PIP_NO_INDEX=1 \
    WINEDEBUG=-all
