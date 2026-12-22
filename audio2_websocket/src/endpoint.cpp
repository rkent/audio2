// Copyright (c) 2026 R. Kent James <kent@caspia.com>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "endpoint.hpp"

#include <cctype>
#include <string>

namespace audio2_websocket
{

namespace
{

constexpr const char * WS_SCHEME = "ws://";
constexpr const char * SERVE_SCHEME = "serve://";

bool starts_with(const std::string & text, const std::string & prefix)
{
  return text.compare(0, prefix.size(), prefix) == 0;
}

}  // namespace

std::string Endpoint::address() const
{
  const bool ipv6 = host.find(':') != std::string::npos;
  return (ipv6 ? "[" + host + "]" : host) + ":" + std::to_string(port);
}

std::string Endpoint::url() const
{
  return std::string(WS_SCHEME) + address() + path + (query.empty() ? "" : "?" + query);
}

void split_uri(const std::string & uri, std::string & path, std::string & query)
{
  const auto mark = uri.find('?');
  path = uri.substr(0, mark);
  query = mark == std::string::npos ? "" : uri.substr(mark + 1);
  if (path.empty()) {
    path = "/";
  }
}

std::optional<std::string> query_value(const std::string & query, const std::string & name)
{
  std::size_t start = 0;
  while (start <= query.size()) {
    auto end = query.find('&', start);
    if (end == std::string::npos) {
      end = query.size();
    }
    const std::string pair = query.substr(start, end - start);
    const auto equals = pair.find('=');
    if (pair.substr(0, equals) == name) {
      return equals == std::string::npos ? std::string() : pair.substr(equals + 1);
    }
    start = end + 1;
  }
  return std::nullopt;
}

std::optional<std::string> parse_endpoint(const std::string & text, Endpoint & endpoint)
{
  Endpoint parsed;
  std::string rest;
  if (starts_with(text, WS_SCHEME)) {
    rest = text.substr(std::string(WS_SCHEME).size());
  } else if (starts_with(text, SERVE_SCHEME)) {
    parsed.serve = true;
    rest = text.substr(std::string(SERVE_SCHEME).size());
  } else {
    return "\"" + text + "\" is not a websocket endpoint: ws://HOST:PORT/PATH to connect to a "
           "server, or serve://HOST:PORT/PATH to serve one";
  }

  // The authority, host:port, ends at the path or query
  const auto authority_end = rest.find_first_of("/?");
  const std::string authority = rest.substr(0, authority_end);
  std::string path_and_query = authority_end == std::string::npos ? "" :
    rest.substr(authority_end);
  std::string port_text;
  if (!authority.empty() && authority[0] == '[') {
    const auto close = authority.find(']');
    if (close == std::string::npos) {
      return "\"" + text + "\" has an unclosed [ in its address";
    }
    parsed.host = authority.substr(1, close - 1);
    if (close + 1 < authority.size()) {
      if (authority[close + 1] != ':') {
        return "\"" + text + "\" has text after its ] that is not a port";
      }
      port_text = authority.substr(close + 2);
    }
  } else {
    const auto colon = authority.rfind(':');
    parsed.host = authority.substr(0, colon);
    if (colon != std::string::npos) {
      port_text = authority.substr(colon + 1);
    }
  }
  if (parsed.host.empty()) {
    if (!parsed.serve) {
      return "\"" + text + "\" has no host to connect to";
    }
    parsed.host = "127.0.0.1";
  }
  if (port_text.empty()) {
    if (parsed.serve) {
      return "\"" + text + "\" has no port to serve on";
    }
    parsed.port = 80;
  } else {
    if (port_text.size() > 5) {
      return "\"" + text + "\" has an invalid port";
    }
    int port = 0;
    for (const char c : port_text) {
      if (!std::isdigit(static_cast<unsigned char>(c))) {
        return "\"" + text + "\" has an invalid port";
      }
      port = port * 10 + (c - '0');
    }
    if (port < 1 || port > 65535) {
      return "\"" + text + "\" has an invalid port";
    }
    parsed.port = port;
  }
  split_uri(path_and_query, parsed.path, parsed.query);
  if (parsed.path[0] != '/') {
    parsed.path = "/" + parsed.path;
  }
  if (parsed.serve && !parsed.query.empty()) {
    return "\"" + text + "\": a serve:// endpoint has no query";
  }
  endpoint = parsed;
  return std::nullopt;
}

}  // namespace audio2_websocket
