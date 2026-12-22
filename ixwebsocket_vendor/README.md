# ixwebsocket_vendor

Vendor package for [IXWebSocket](https://github.com/machinezone/IXWebSocket), a C++ WebSocket
client and server, used by [`audio2_websocket`](../audio2_websocket/README.md). It builds a
pinned release (v13.0.0) as a static library with its CMake package configuration, so
`find_package(ixwebsocket)` and the target `ixwebsocket::ixwebsocket` work downstream.

It is built without TLS and without zlib, so it needs no other library: it speaks `ws://`, not
`wss://`, and does not compress messages. It is compiled as position-independent code, so it can
be linked into a shared library such as a plugin, which then needs no IXWebSocket library at run
time.

IXWebSocket is under the BSD 3-Clause license, installed as
`share/ixwebsocket_vendor/LICENSE.IXWebSocket`.
