# cad-viewer Makefile
# Cross-platform Rust STL/3MF/OBJ CAD viewer (Linux / macOS / Windows)
#
# Typical Linux setup:
#   make deps-ubuntu
#   make install-rust-unix
#   # then restart shell or: . "$HOME/.cargo/env"
#   make build
#   make run CAD=/path/to/model.stl
#   sudo make install     # optional: system-wide install + desktop entry

SHELL := /bin/bash
CAD ?=
CARGO ?= cargo
PREFIX ?= /usr/local
SUDO ?= sudo
BINDIR := $(PREFIX)/bin
APPDIR := $(PREFIX)/share/applications
UNAME_S := $(shell uname -s 2>/dev/null || echo Windows)
ifeq ($(OS),Windows_NT)
UNAME_S := Windows
endif

.PHONY: help \
	install-rust-unix install-rust-windows \
	deps-ubuntu \
	build release run run-cad run-linux run-macos run-windows \
	install uninstall \
	check clippy fmt test clean

help:
	@echo "Targets:"
	@echo "  install-rust-unix      Install Rust via rustup (Linux/macOS)"
	@echo "  install-rust-windows   Install Rust via winget (Windows PowerShell)"
	@echo "  deps-ubuntu            Install Linux build deps (Ubuntu/Debian)"
	@echo "  build                  Build release binary"
	@echo "  run                    Run with no file (file dialog)"
	@echo "  run-cad                Run with a file: make run-cad CAD=/path/to/model.stl"
	@echo "  run-linux              Run on Linux. Use: make run-linux CAD=/path/to/model.stl"
	@echo "  run-macos              Run on macOS. Use: make run-macos CAD=/path/to/model.stl"
	@echo "  run-windows            Run on Windows (PowerShell). Use: make run-windows CAD=C:\\path\\model.stl"
	@echo "  install                Install to $(PREFIX) (binary, desktop entry) - Linux, uses sudo"
	@echo "  uninstall              Remove installed files from $(PREFIX) - Linux, uses sudo"
	@echo "  check                  Cargo check"
	@echo "  clippy                 Cargo clippy with -D warnings"
	@echo "  fmt                    Format code"
	@echo "  test                   Run tests"
	@echo "  clean                  Remove build artifacts"

# --- Rust toolchain ---

install-rust-unix:
	curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y
	@echo ""
	@echo "Rust installed. Run: source \"$$HOME/.cargo/env\""

install-rust-windows:
	powershell -NoProfile -Command "winget install Rustlang.Rustup"

# --- System dependencies ---

deps-ubuntu:
	sudo apt-get update
	sudo apt-get install -y \
		build-essential \
		pkg-config \
		libxkbcommon-dev \
		libwayland-dev \
		libx11-dev \
		libxcursor-dev \
		libxrandr-dev \
		libxi-dev \
		libgl1-mesa-dev \
		libegl1-mesa-dev \
		libfontconfig1-dev

# --- Build / run ---

build:
	$(CARGO) build --release

release: build

check:
	$(CARGO) check

clippy:
	$(CARGO) clippy --all-targets --locked -- -D warnings

fmt:
	$(CARGO) fmt

test:
	$(CARGO) test

run:
	$(CARGO) run --release

run-cad:
	@if [ -n "$(CAD)" ]; then \
		$(CARGO) run --release -- "$(CAD)"; \
	else \
		$(CARGO) run --release; \
	fi

run-linux:
	@if [ -n "$(CAD)" ]; then \
		$(CARGO) run --release -- "$(CAD)"; \
	else \
		$(CARGO) run --release; \
	fi

run-macos:
	@if [ -n "$(CAD)" ]; then \
		$(CARGO) run --release -- "$(CAD)"; \
	else \
		$(CARGO) run --release; \
	fi

run-windows:
	powershell -NoProfile -Command "if ('$(CAD)' -ne '') { cargo run --release -- '$(CAD)' } else { cargo run --release }"

# --- System install (Linux) ---

install: build
	$(SUDO) install -d "$(BINDIR)" "$(APPDIR)"
	$(SUDO) install -m 755 target/release/cad-viewer "$(BINDIR)/cad-viewer"
	$(SUDO) install -m 644 cad-viewer.desktop "$(APPDIR)/cad-viewer.desktop"
	@echo "Installed. Launch 'cad-viewer' or use the CAD Viewer entry in the application menu."

uninstall:
	$(SUDO) rm -f "$(BINDIR)/cad-viewer" "$(APPDIR)/cad-viewer.desktop"

clean:
	$(CARGO) clean
