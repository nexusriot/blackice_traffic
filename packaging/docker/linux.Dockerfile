# Release build environment for the Linux binary and .deb.
#
# Everything the build needs is resolved here, when the image is built:
# a digest-pinned base (packaging/images.env) and a hash-pinned lock of every
# Python package (packaging/lock/linux.txt). The build itself then runs with
# --network none, so nothing it produces can depend on what an index served
# that day.
ARG BASE
ARG LOCK=linux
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

# binutils — PyInstaller reads ELF dependencies with objdump
# (dpkg-deb, for the .deb, ships in dpkg, which every Debian image has)
# the rest — shared libraries PyQt6's plugins link against, so PyInstaller's
#            dependency scan resolves them (they stay system libraries and are
#            declared in DEBIAN/control rather than bundled)
RUN apt-get update && apt-get install -y --no-install-recommends \
      binutils \
      libglib2.0-0 libgl1 libegl1 libxkbcommon0 libxkbcommon-x11-0 \
      libdbus-1-3 libfontconfig1 libnss3 libxcomposite1 libxdamage1 libxrandr2 \
      libxtst6 libxkbfile1 libasound2 libxcb-cursor0 libxcb-icccm4 libxcb-image0 \
      libxcb-keysyms1 libxcb-randr0 libxcb-render-util0 libxcb-shape0 libxcb-xinerama0 \
      libxcb-xkb1 \
 && rm -rf /var/lib/apt/lists/*

ARG LOCK
COPY lock/${LOCK}.txt /tmp/lock.txt
RUN pip install --no-cache-dir --disable-pip-version-check --root-user-action=ignore \
      --require-hashes --no-deps --only-binary=:all: -r /tmp/lock.txt \
 && rm /tmp/lock.txt

ENV PYTHONDONTWRITEBYTECODE=1 \
    PIP_NO_INDEX=1 \
    QT_QPA_PLATFORM=offscreen
