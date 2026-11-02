/*
 * glibc >= 2.38 redirects strtoull() to __isoc23_strtoull() when C23
 * semantics are requested. lib_pqcontrol.a (closed, prebuilt against a
 * glibc 2.38 sysroot) references __isoc23_strtoull@GLIBC_2.38, which the
 * board's system glibc (Ubuntu 22.04, glibc 2.35) does not provide, forcing
 * test_pqt to run under the isolated /opt/glibc-2.38 loader.
 *
 * Defining the symbol here binds the reference at link time, so the binary
 * keeps GLIBC_2.34 as its highest version requirement and runs with the
 * system loader directly.
 *
 * The only C23 behaviour difference is accepting "0b" binary literals for
 * base 0/2; PQTool only parses decimal/hex values, so plain strtoull is a
 * drop-in replacement. This file must be compiled without -std=c2x/gnu2x
 * so our own strtoull call is NOT redirected to the same symbol.
 */
#include <stdlib.h>

unsigned long long __isoc23_strtoull(const char *nptr, char **endptr, int base)
{
    return strtoull(nptr, endptr, base);
}
