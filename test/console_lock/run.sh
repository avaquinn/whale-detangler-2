#!/usr/bin/env sh
# Host test of the real console.cpp: the passphrase lock, its lockout, and which commands it gates.
# Needs any C++17 compiler. With no compiler installed:  python -m pip install ziglang
# then run with CXX="python -m ziglang c++" ./run.sh
set -e
cd "$(dirname "$0")"
CXX=${CXX:-g++}
# fixed test passphrase, so the result does not depend on the value in config.h
$CXX -std=c++17 -O1 -Wall -Ifake -I../.. '-DCONSOLE_PASSPHRASE="change-me"' console_lock_test.cpp firmware_stub.cpp ../../console.cpp -o console_lock_test.exe
./console_lock_test.exe
