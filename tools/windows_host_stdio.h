#pragma once
// Host harnesses assert exact serial bytes. Windows CRT text mode would turn
// firmware CRLF into CR-CR-LF. Match Linux stdout semantics for host tests only.
// This header is injected only by the local LLVM-MinGW host configuration.
#ifdef _WIN32
#include <stdio.h>
#include <io.h>
#include <fcntl.h>
__attribute__((constructor)) static void rb_host_binary_stdout() {
    _setmode(_fileno(stdout), _O_BINARY);
}
#endif
