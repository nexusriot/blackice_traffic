VERSION := $(shell sed -n 's/^APP_VERSION *= *"\(.*\)".*/\1/p' blackice/__init__.py)
HOST_ARCH := $(shell dpkg --print-architecture 2>/dev/null || uname -m)

.PHONY: all venv bin deb deb-amd64 deb-arm64 test test-e2e clean distclean help

help:
	@echo "blackice_traffic build targets:"
	@echo "  make test        - run the unit suite offscreen"
	@echo "  make test-e2e    - run the end-to-end suite in a container (needs docker)"
	@echo "  make venv        - create ./.venv and install requirements.txt"
	@echo "  make bin         - build standalone binary via PyInstaller (host arch: $(HOST_ARCH))"
	@echo "  make deb         - build .deb for host arch ($(HOST_ARCH))"
	@echo "  make deb-amd64   - build amd64 .deb (must run on amd64)"
	@echo "  make deb-arm64   - build arm64 .deb (must run on arm64)"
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

deb-arm64: bin
	@if [ "$(HOST_ARCH)" != "arm64" ]; then \
		echo "ERROR: deb-arm64 must be built on an arm64 host (current: $(HOST_ARCH))"; exit 1; \
	fi
	./build_deb_arm64.sh

clean:
	rm -rf build/ dist/ .ruff_cache/ .pytest_cache/
	find . -path ./.venv -prune -o -type d -name __pycache__ -exec rm -rf {} +
	rm -f blackice-traffic_*.deb *.spec blackice_traffic

distclean: clean
	rm -rf .venv/
