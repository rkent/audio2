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

#ifndef LIB__CURL_HANDLES_HPP_
#define LIB__CURL_HANDLES_HPP_

// Internal to the audio2_stream library; not installed. Owners of curl's handles, and a pool of
// easy handles kept for reuse by the HTTP template engines.

#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "audio2_stream/visibility_control.hpp"

namespace audio2_stream::http
{

struct AUDIO2_STREAM_PUBLIC CurlEasyCleanup
{
  void operator()(void * curl) const;
};
struct AUDIO2_STREAM_PUBLIC CurlSlistFree
{
  void operator()(void * list) const;
};
struct AUDIO2_STREAM_PUBLIC CurlMimeFree
{
  void operator()(void * mime) const;
};

// A curl easy handle (a CURL *), cleaned up when destroyed
using CurlEasy = std::unique_ptr<void, CurlEasyCleanup>;
// A header list (a curl_slist *), freed when destroyed
using CurlSlist = std::unique_ptr<void, CurlSlistFree>;
// A form (a curl_mime *), freed when destroyed. Free it before its easy handle is reused.
using CurlMime = std::unique_ptr<void, CurlMimeFree>;

// Add header (a "Name: value" line) to list. Returns false, leaving list as it was, if curl
// cannot.
AUDIO2_STREAM_PUBLIC
bool append_header(CurlSlist & list, const std::string & header);

// Easy handles kept between requests. A handle keeps its connections open after a request, so
// the next request to the same server skips connecting, and with https the TLS handshake. That
// saves a round trip or more per request, noticeable with a distant server. Thread-safe: a
// handle serves one request at a time, so requests made at once each get their own.
class AUDIO2_STREAM_PUBLIC CurlPool
{
public:
  // An easy handle in use, returned to the pool when destroyed
  class AUDIO2_STREAM_PUBLIC Lease
  {
public:
    Lease(const Lease &) = delete;
    Lease & operator=(const Lease &) = delete;
    ~Lease();

    // The handle (a CURL *), or nullptr if curl could not create one
    void * get() const {return handle_.get();}

private:
    friend class CurlPool;
    Lease(CurlPool & pool, CurlEasy handle)
    : pool_(pool), handle_(std::move(handle)) {}

    CurlPool & pool_;
    CurlEasy handle_;
  };

  // An idle handle, or a new one. Its options are curl's defaults.
  Lease acquire();

private:
  // Reset the handle's options, keeping its connections, and keep it for the next request
  void release(CurlEasy handle);

  std::mutex mutex_;
  std::vector<CurlEasy> idle_;
};

}  // namespace audio2_stream::http

#endif  // LIB__CURL_HANDLES_HPP_
