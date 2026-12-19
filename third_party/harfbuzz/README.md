# HarfBuzz (not vendored)

The native build shapes text with HarfBuzz 14.6.0 (<https://github.com/harfbuzz/harfbuzz>, "Old MIT" licence –
`COPYING`, kept here because the packages carry it).  CMakeLists.txt takes the machine's HarfBuzz on Linux
(pkg-config) or fetches the release tarball (SHA-256 checked) and builds its single source `src/harfbuzz.cc`
with its own font functions – Windows, macOS, Android, and `-DFS_FETCH_HARFBUZZ=ON`.
