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

#include "curl_handles.hpp"

#include <curl/curl.h>

#include <string>
#include <utility>

namespace audio2_stream::http
{

void CurlEasyCleanup::operator()(void * curl) const
{
  curl_easy_cleanup(static_cast<CURL *>(curl));
}

void CurlSlistFree::operator()(void * list) const
{
  curl_slist_free_all(static_cast<curl_slist *>(list));
}

void CurlMimeFree::operator()(void * mime) const
{
  curl_mime_free(static_cast<curl_mime *>(mime));
}

bool append_header(CurlSlist & list, const std::string & header)
{
  curl_slist * appended = curl_slist_append(static_cast<curl_slist *>(list.get()),
      header.c_str());
  if (!appended) {
    return false;
  }
  // curl returns the list's head: list itself, or if list was empty, a new list to own
  if (!list) {
    list.reset(appended);
  }
  return true;
}

CurlPool::Lease::~Lease()
{
  if (handle_) {
    pool_.release(std::move(handle_));
  }
}

CurlPool::Lease CurlPool::acquire()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!idle_.empty()) {
      CurlEasy handle = std::move(idle_.back());
      idle_.pop_back();
      return Lease(*this, std::move(handle));
    }
  }
  return Lease(*this, CurlEasy(curl_easy_init()));
}

void CurlPool::release(CurlEasy handle)
{
  // The options set for the last request point to its headers, form and reply, which are
  // gone. curl_easy_reset() clears them, but keeps the handle's open connections.
  curl_easy_reset(static_cast<CURL *>(handle.get()));
  std::lock_guard<std::mutex> lock(mutex_);
  idle_.push_back(std::move(handle));
}

}  // namespace audio2_stream::http
