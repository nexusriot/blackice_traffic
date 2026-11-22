VERSION := $(shell sed -n 's/^APP_VERSION *= *"\(.*\)".*/\1/p' blackice/__init__.py)
HOST_ARCH := $(shell dpkg --print-architecture 2>/dev/null || uname -m)

.PHONY: all linux linux-arm64 windows lock venv bin deb deb-amd64 deb-arm64 test test-e2e clean distclean help

help:
	@echo "blackice_traffic build targets:"
	@echo "  make test        - run the unit suite offscreen"
	@echo "  make test-e2e    - run the end-to-end suite in a container (needs docker)"
	@echo "  make venv        - create ./.venv and install requirements.txt"
	@echo "  make bin         - build standalone binary via PyInstaller (host arch: $(HOST_ARCH))"
	@echo "  make deb         - build .deb for host arch ($(HOST_ARCH))"
	@echo "  make deb-amd64   - build amd64 .deb (must run on amd64)"
	@echo "  make deb-arm64   - build arm64 .deb (native on arm64, else emulated via docker)"
	@echo ""
	@echo "Release builds (hermetic: pinned docker images, no network during the build):"
	@echo "  make all         - every release artefact below, into release/"
	@echo "  make linux       - Linux executable + .deb ($(HOST_ARCH), glibc >= 2.31)"
	@echo "  make linux-arm64 - the same for arm64 (uConsole), emulated under qemu on x86_64: slow"
	@echo "  make windows     - Windows x64 installer (NSIS) + portable zip, built under Wine"
	@echo "  make lock        - re-resolve the hash-pinned dependency locks (needs network)"
	@echo ""
	@echo "  make clean       - remove build artifacts"
	@echo "  make distclean   - also remove ./.venv"
	@echo ""
	@echo "On a fresh machine just run 'make deb' - the build creates ./.venv itself."

test:
	QT_QPA_PLATFORM=offscreen $(or $(PYTHON),python3) -m unittest discover -s tests

# Hermetic: a private network namespace whose socket table holds only what the
# tests put there. See tests/e2e/README.md.
test-e2e:
	./tests/e2e/run.sh

# Explicit target for anyone who wants the environment without a build;
# build_linux_bin.sh creates the same .venv on demand, so it is optional.
venv: .venv/bin/python

.venv/bin/python: requirements.txt
	python3 -m venv .venv
	.venv/bin/python -m pip install --upgrade pip
	.venv/bin/python -m pip install -r requirements.txt
	@touch .venv/bin/python

bin: blackice_traffic

blackice_traffic: blackice_traffic.py $(shell find blackice -name "*.py") requirements.txt
	./build_linux_bin.sh
	cp dist/blackice_traffic ./blackice_traffic

deb: deb-$(HOST_ARCH)

deb-amd64: bin
	@if [ "$(HOST_ARCH)" != "amd64" ]; then \
		echo "ERROR: deb-amd64 must be built on an amd64 host (current: $(HOST_ARCH))"; exit 1; \
	fi
	./build_deb.sh

# On an arm64 host this is a native build; anywhere else it hands over to the
# emulated container build (make linux-arm64), which needs docker + qemu.
ifeq ($(HOST_ARCH),arm64)
deb-arm64: bin
	./build_deb_arm64.sh
else
deb-arm64: linux-arm64
	@echo "arm64 .deb is in release/ (built under qemu; host is $(HOST_ARCH))"
endif

# ---- release builds (packaging/) -------------------------------------------
# Each runs in a digest-pinned image with hash-pinned dependencies and
# --network none; the only host requirement is docker. See packaging/build.sh.

all: linux windows

linux:
	./packaging/build.sh linux

# arm64 on an x86_64 host runs the whole build under qemu (needs binfmt,
# see packaging/build.sh) and takes many times longer than the native build,
# so it is not part of `make all`.
linux-arm64:
	./packaging/build.sh linux-arm64

windows:
	./packaging/build.sh windows

lock:
	./packaging/lock.sh

clean:
	rm -rf build/ dist/ release/ .ruff_cache/ .pytest_cache/ htmlcov/ .coverage .coverage.*
	find . -path ./.venv -prune -o -type d -name __pycache__ -exec rm -rf {} +
	rm -f blackice-traffic_*.deb *.spec blackice_traffic

distclean: clean
	rm -rf .venv/
