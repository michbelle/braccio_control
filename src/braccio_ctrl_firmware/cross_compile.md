# Cross-compiling for the NVIDIA Jetson Nano

Target: **NVIDIA Jetson Nano** — Quad-core ARM Cortex-A57 (ARMv8-A), 64-bit.

| Property | Value |
|---|---|
| CPU | 4x ARM Cortex-A57 @ 1.42 GHz |
| Architecture | **AArch64 / ARMv8-A (64-bit)** |
| Target triple | `aarch64-linux-gnu` (C/C++) / `aarch64-unknown-linux-gnu` (Rust) |
| OS on device | Ubuntu 18.04 (L4T / JetPack 4.x), newer images exist for other boards |
| glibc on device | 2.27 (JetPack 4.x) — *must be ≥ the one you link against* |
| Endianness | little-endian |

> **Golden rule:** whatever toolchain you build with must link against a glibc
> **older or equal** to the one installed on the Nano, or the binary will fail
> with `version 'GLIBC_2.xx' not found`. Cross-compiling from a modern host
> (e.g. Ubuntu 24.04, glibc 2.39) without a sysroot is the most common pitfall.

Host machine assumed below: **x86_64 Linux (Ubuntu/Debian)**.

---

## 0. Common setup

```bash
# Host packages used by both flows
sudo apt update
sudo apt install -y \
    build-essential \
    cmake \
    git \
    rsync \
    qemu-user-static \
    binutils-aarch64-linux-gnu \
    pkg-config
```

Optional but recommended — grab a matching **sysroot** (the Nano's libraries) so
you link against the exact glibc the board runs:

```bash
JETSON_IP=192.168.1.100        # <- your Nano's address
JETSON_USER=nvidia             # <- your Nano's user
SYSROOT=$HOME/jetson-nano-sysroot

mkdir -p "$SYSROOT"
rsync -avz --delete \
    --exclude '/proc' --exclude '/sys' --exclude '/dev' \
    --exclude '/tmp'  --exclude '/run'  --exclude '/mnt' \
    "$JETSON_USER@$JETSON_IP:/" "$SYSROOT/"
```

This "poor man's sysroot" is enough for most userspace programs. If you need
CUDA / TensorRT / OpenCV4Tegra, copy `/usr/local/cuda`, `/usr/lib/aarch64-linux-gnu`
and `/usr/include` from the Nano as well — NVIDIA's L4T libraries cannot be
cross-built and must come off a real board (or the L4T rootfs tarball).

---

## 1. C / C++

### 1.1 Install the cross toolchain

```bash
sudo apt install -y gcc-aarch64-linux-gnu g++-aarch64-linux-gnu
aarch64-linux-gnu-gcc --version
```

### 1.2 Simple one-file build (no build system)

```bash
# C
aarch64-linux-gnu-gcc -O2 -march=armv8-a -mtune=cortex-a57 \
    -o hello hello.c

# C++
aarch64-linux-gnu-g++ -O2 -march=armv8-a -mtune=cortex-a57 \
    -std=c++17 -o hello hello.cpp
```

With the sysroot (recommended, see §0):

```bash
aarch64-linux-gnu-gcc -O2 -march=armv8-a -mtune=cortex-a57 \
    --sysroot="$SYSROOT" \
    -Wl,-rpath-link,"$SYSROOT/usr/lib/aarch64-linux-gnu" \
    -o hello hello.c
```

CPU tuning flags for the Cortex-A57:

```text
-march=armv8-a -mtune=cortex-a57
# optional, if you don't need to run on older ARMv8 cores:
-march=armv8-a+crc+simd -mcpu=cortex-a57
```

### 1.3 Plain Makefile

```make
# Makefile
CROSS   ?= aarch64-linux-gnu-
CC      := $(CROSS)gcc
CXX     := $(CROSS)g++
SYSROOT ?= $(HOME)/jetson-nano-sysroot

ARCHFLAGS := -march=armv8-a -mtune=cortex-a57
CFLAGS    := -O2 -Wall $(ARCHFLAGS) --sysroot=$(SYSROOT)
CXXFLAGS  := $(CFLAGS) -std=c++17
LDFLAGS   := --sysroot=$(SYSROOT) \
             -Wl,-rpath-link,$(SYSROOT)/usr/lib/aarch64-linux-gnu

hello: hello.cpp
	$(CXX) $(CXXFLAGS) -o $@ $< $(LDFLAGS)

clean:
	rm -f hello
```

```bash
make                # cross build
make CROSS=aarch64-linux-gnu- SYSROOT=   # fall back to no-sysroot build
```

### 1.4 CMake — toolchain file

Create `cmake/toolchain-jetson-nano.cmake`:

```cmake
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

# Cross toolchain
set(CMAKE_C_COMPILER   aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++)
set(CMAKE_ASM_COMPILER aarch64-linux-gnu-gcc)

# Sysroot (leave empty to build without one)
set(SYSROOT "$ENV{HOME}/jetson-nano-sysroot" CACHE PATH "Jetson Nano sysroot")
if(EXISTS "${SYSROOT}")
    set(CMAKE_SYSROOT "${SYSROOT}")
    set(CMAKE_FIND_ROOT_PATH "${SYSROOT}")
    link_directories("${SYSROOT}/usr/lib/aarch64-linux-gnu")
endif()

# Search behaviour: programs from the host, libs/headers from the target
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

# Cortex-A57 tuning
set(CMAKE_C_FLAGS_INIT   "-march=armv8-a -mtune=cortex-a57")
set(CMAKE_CXX_FLAGS_INIT "-march=armv8-a -mtune=cortex-a57")

# Static link libstdc++/libgcc so you don't need them on the Nano
# (uncomment if the board image is minimal)
# set(CMAKE_EXE_LINKER_FLAGS_INIT "-static-libgcc -static-libstdc++")
```

Build:

```bash
cmake -S . -B build-aarch64 \
    -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-jetson-nano.cmake \
    -DCMAKE_BUILD_TYPE=Release
cmake --build build-aarch64 -j"$(nproc)"
```

### 1.5 Sanity check + deploy

```bash
file build-aarch64/hello
# ELF 64-bit LSB executable, ARM aarch64, ...

readelf -h build-aarch64/hello | grep Machine   # AArch64

# Optional: run it on the host with QEMU
qemu-aarch64-static -L "$SYSROOT" build-aarch64/hello

# Copy to the board and run
scp build-aarch64/hello "$JETSON_USER@$JETSON_IP:~/"
ssh "$JETSON_USER@$JETSON_IP" "./hello"
```

### 1.6 Docker / container builds (C/C++)

```dockerfile
# Dockerfile.jetson
FROM arm64v8/ubuntu:18.04
RUN apt-get update && apt-get install -y build-essential cmake
WORKDIR /src
COPY . .
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
```

```bash
# Build the arm64 image on an x86_64 host (needs qemu-user-static + binfmt)
docker run --rm --privileged multiarch/qemu-user-static --reset -p yes
docker buildx build --platform linux/arm64 -f Dockerfile.jetson -t myapp:jetson .
```

---

## 2. Rust

Target: **`aarch64-unknown-linux-gnu`** (glibc). Use
`aarch64-unknown-linux-musl` if you want a fully static binary.

### 2.1 Install the target and the linker

```bash
# Rust target
rustup target add aarch64-unknown-linux-gnu

# The linker (same Debian cross toolchain as in §1.1)
sudo apt install -y gcc-aarch64-linux-gnu
```

### 2.2 Configure cargo

`~/.cargo/config.toml` (global) or `.cargo/config.toml` (per-project):

```toml
[target.aarch64-unknown-linux-gnu]
linker = "aarch64-linux-gnu-gcc"

# Optional: use the sysroot so you link against the Nano's glibc
[target.aarch64-unknown-linux-gnu.env]
CFLAGS_aarch64_unknown_linux_gnu = "--sysroot=/home/YOU/jetson-nano-sysroot -march=armv8-a -mtune=cortex-a57"
LDFLAGS_aarch64_unknown_linux_gnu = "--sysroot=/home/YOU/jetson-nano-sysroot"
```

For crates with C dependencies (e.g. `openssl-sys`, `libzmq-sys`, `zenoh`'s
native bits), also point `pkg-config` at the sysroot:

```bash
export PKG_CONFIG_ALLOW_CROSS=1
export PKG_CONFIG_SYSROOT_DIR="$SYSROOT"
export PKG_CONFIG_PATH="$SYSROOT/usr/lib/aarch64-linux-gnu/pkgconfig:$SYSROOT/usr/share/pkgconfig"
```

### 2.3 Build

```bash
# Debug
cargo build --target aarch64-unknown-linux-gnu

# Release, Cortex-A57 tuned
RUSTFLAGS="-C target-cpu=cortex-a57" \
    cargo build --release --target aarch64-unknown-linux-gnu
```

Strip and check:

```bash
aarch64-linux-gnu-strip target/aarch64-unknown-linux-gnu/release/myapp
file target/aarch64-unknown-linux-gnu/release/myapp
# ELF 64-bit LSB executable, ARM aarch64, dynamically linked, interpreter /lib/ld-linux-aarch64.so.1
```

### 2.4 Static binary with musl (no glibc version issues)

```bash
rustup target add aarch64-unknown-linux-musl
sudo apt install -y musl-tools                 # host musl (for other targets)
# or use the musl cross toolchain:
#   https://github.com/musl-cross/musl-cross-make / musl.cc prebuilt toolchains

cargo build --release --target aarch64-unknown-linux-musl
```

Set `linker = "aarch64-linux-musl-gcc"` in `config.toml` if you install the
prebuilt musl cross toolchain. Result is a fully static binary — just `scp` it.

### 2.5 `cross` — zero-config alternative

[`cross`](https://github.com/cross-rs/cross) uses Docker images with the right
toolchain and sysroot preinstalled:

```bash
cargo install cross --git https://github.com/cross-rs/cross

# needs Docker + qemu binfmt support
docker run --rm --privileged multiarch/qemu-user-static --reset -p yes

cross build --release --target aarch64-unknown-linux-gnu
cross test  --target aarch64-unknown-linux-gnu     # runs tests under QEMU
```

### 2.6 Deploy & run

```bash
BIN=target/aarch64-unknown-linux-gnu/release/myapp

scp "$BIN" "$JETSON_USER@$JETSON_IP:~/"
ssh "$JETSON_USER@$JETSON_IP" "./myapp"
```

---

## 3. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `version 'GLIBC_2.34' not found` | Built against newer glibc than the Nano's 2.27. Rebuild using the sysroot (§0), or build on/for musl (static). |
| `error adding symbols: file in wrong format` | Native compiler used by mistake. Check `CMAKE_CROSSCOMPILING`, `--target`, and the `linker` in `.cargo/config.toml`. |
| Missing `-lxxx` at link time | Library only exists on the Nano. Copy it into the sysroot, or `rsync` the sysroot from the board (§0). |
| Rust crate with `build.rs` fails to find a C library | Set `PKG_CONFIG_*` env vars (§2.2) and make sure the sysroot has the `-dev` headers. |
| `qemu-aarch64: No such file or directory` | Missing interpreter path — always pass `-L "$SYSROOT"` to qemu-user. |
| Binary runs but SIGILL | Wrong `-march`: use `-march=armv8-a` at minimum; `-mcpu=cortex-a57` is safe on the Nano. |
| CUDA / TensorRT link errors | NVIDIA L4T libs can't be cross-compiled. Link against the copies from the board's sysroot, or build that part natively on the Nano. |

Useful checks:

```bash
# What glibc symbols does my binary need?
objdump -T myapp | grep GLIBC | sort -u | tail -5

# What glibc does the Nano have?
ssh "$JETSON_USER@$JETSON_IP" "ldd --version | head -1"
```

---

## 4. Quick reference

| | C / C++ | Rust |
|---|---|---|
| Target triple | `aarch64-linux-gnu` | `aarch64-unknown-linux-gnu` |
| Compiler/linker | `aarch64-linux-gnu-gcc` / `g++` | `rustc` + `aarch64-linux-gnu-gcc` linker |
| Enable target | `apt install gcc-aarch64-linux-gnu g++-aarch64-linux-gnu` | `rustup target add aarch64-unknown-linux-gnu` |
| Build command | `cmake -DCMAKE_TOOLCHAIN_FILE=cmake/toolchain-jetson-nano.cmake` | `cargo build --release --target aarch64-unknown-linux-gnu` |
| CPU flags | `-march=armv8-a -mtune=cortex-a57` | `RUSTFLAGS="-C target-cpu=cortex-a57"` |
| Static option | `-static-libgcc -static-libstdc++` / full `-static` | `--target aarch64-unknown-linux-musl` |
| One-shot tool | Docker `--platform linux/arm64` | `cross` |
| Deploy | `scp` / `rsync` | `scp` / `rsync` |

Verify every artifact before shipping it:

```bash
file myapp && readelf -h myapp | grep -E 'Machine|Class'
```