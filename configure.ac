AC_PREREQ([2.69])
AC_INIT([gfsk8modem], [1.0])
AC_CONFIG_SRCDIR([src/JS8.cpp])
AC_CONFIG_AUX_DIR([build-aux])
AC_CONFIG_MACRO_DIRS([m4])
AM_INIT_AUTOMAKE([foreign subdir-objects -Wall])

AC_PROG_CXX
AC_PROG_RANLIB
AM_PROG_AR

# ── Required: kissfft-float ───────────────────────────────────────────────────
PKG_CHECK_MODULES([KISSFFT], [kissfft-float], [],
    [AC_MSG_ERROR([kissfft-float not found; install with: sudo apt install libkissfft-dev])])

# ── Optional: portaudio-2.0 (for js8rx) ──────────────────────────────────────
PKG_CHECK_MODULES([PORTAUDIO], [portaudio-2.0],
    [have_portaudio=yes],
    [have_portaudio=no
     AC_MSG_WARN([portaudio-2.0 not found; js8rx will not be built (install portaudio19-dev)])])
AM_CONDITIONAL([HAVE_PORTAUDIO], [test "x$have_portaudio" = "xyes"])

AC_CONFIG_FILES([Makefile])
AC_OUTPUT

AS_ECHO("
gfsk8modem configuration:
  kissfft  (required): yes
  portaudio / js8rx:   $have_portaudio
")
