#!/bin/sh
# Called from the robotics-lab checkout by the run-*.sh entry points.
set -eu
group=$1
shift

configure_cargo() {
    if command -v cargo >/dev/null 2>&1; then
        return
    fi
    toolchain="$PWD/../robotics-core/.toolchain"
    if [ -x "$HOME/.cargo/bin/cargo" ]; then
        export PATH="$HOME/.cargo/bin:$PATH"
    elif [ -x "$toolchain/standalone/bin/cargo" ]; then
        export PATH="$toolchain/standalone/bin:$PATH"
        export CARGO_HOME="${CARGO_HOME:-$toolchain/cargo}"
    elif [ -x "$toolchain/cargo/bin/cargo" ]; then
        export PATH="$toolchain/cargo/bin:$PATH"
        export CARGO_HOME="${CARGO_HOME:-$toolchain/cargo}"
        export RUSTUP_HOME="${RUSTUP_HOME:-$toolchain/rustup}"
    fi
}

unset ROBOLAB_SAFETY_INCLUDE ROBOLAB_SAFETY_DIGEST
case "$group" in
    navigation|studio|headers)
        export OPENBLAS_NUM_THREADS=1
        if [ -z "${ROBOLAB_SAFETY+x}" ] && [ -f ../robotics-safety/pyproject.toml ]; then
            ROBOLAB_SAFETY=../robotics-safety
        fi
        if [ -n "${ROBOLAB_SAFETY:-}" ]; then
            safety=$ROBOLAB_SAFETY
            if [ ! -f "$safety/pyproject.toml" ] || [ ! -s "$safety/include/robotics_safety/planar.hpp" ]; then
                echo "Expected a robotics-safety checkout with include/robotics_safety/planar.hpp at $safety" >&2
                exit 2
            fi
            safety=$(CDPATH= cd -P "$safety" && pwd)
            export ROBOLAB_SAFETY_INCLUDE="$safety/include"
            header="$ROBOLAB_SAFETY_INCLUDE/robotics_safety/planar.hpp"
            if command -v sha256sum >/dev/null 2>&1; then
                digest=$(sha256sum < "$header")
            else
                digest=$(shasum -a 256 < "$header")
            fi
            export ROBOLAB_SAFETY_DIGEST="${digest%% *}"
            set -- --with "$safety" "$@"
        fi
        ;;
esac

case "$group" in
    navigation|studio|beliefs)
        if [ -n "${ROBOTICS_TRANSPORT:-}" ]; then
            # Skip the Rust build when the caller provides a compatible wheel.
            uv sync --project stack --locked --group "$group" --no-install-package robotics-transport
            exec uv run --project stack --no-sync --with "$ROBOTICS_TRANSPORT" "$@"
        fi
        configure_cargo
        ;;
esac
exec uv run --project stack --locked --group "$group" "$@"
