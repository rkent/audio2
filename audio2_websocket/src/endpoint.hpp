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

// The endpoints of the websocket transport:
//
//   ws://HOST:PORT/PATH       connect to a WebSocket server at that URL (PORT 80 if not given)
//   serve://HOST:PORT/PATH    serve WebSocket connections to PATH on PORT, at the address HOST
//                             (127.0.0.1 if empty, as in serve://:8765/speech)
//
// PATH is / if not given. A ws:// URL may have a query (?name=value), sent as it is.
#ifndef ENDPOINT_HPP_
#define ENDPOINT_HPP_

#include <optional>
#include <string>

namespace audio2_websocket
{

struct Endpoint
{
  // A server of this process, rather than a connection to one
  bool serve = false;
  std::string host;
  int port = 0;
  // The path, from its /, without a query
  std::string path = "/";
  // The query, without its ?; empty if none
  std::string query;

  // ws://host:port/path?query, for a connection
  std::string url() const;
  // host:port, which names a server
  std::string address() const;
};

// The endpoint a string names. Returns why, for one that is not an endpoint.
std::optional<std::string> parse_endpoint(const std::string & text, Endpoint & endpoint);

// Split a request URI, /path?query, into its path and query
void split_uri(const std::string & uri, std::string & path, std::string & query);

// The value of name in a query (a=1&b=2), or nullopt if it has none. Values are not
// percent-decoded.
std::optional<std::string> query_value(const std::string & query, const std::string & name);

}  // namespace audio2_websocket

#endif  // ENDPOINT_HPP_
