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

#include <gtest/gtest.h>

#include <iostream>
#include <sstream>
#include <string>

#include "SchemaErrorFilter.hpp"

using audio2_sherpa_stt::SchemaErrorFilter;

namespace
{

// What comes out of a SchemaErrorFilter for text written to it, as std::cerr writes it: in
// pieces, each flushed (std::cerr is unit buffered)
std::string filtered(const std::string & text)
{
  std::ostringstream out;
  SchemaErrorFilter filter(out.rdbuf());
  std::ostream stream(&filter);
  stream << std::unitbuf << text;
  stream.flush();
  return out.str();
}

}  // namespace

TEST(SchemaErrorFilter, PassesOtherLines)
{
  EXPECT_EQ(filtered("hello\nworld\n"), "hello\nworld\n");
  EXPECT_EQ(filtered("\n\nSchema\nSchema errors\n"), "\n\nSchema\nSchema errors\n");
  EXPECT_EQ(filtered("error: Schema error: x\n"), "error: Schema error: x\n");
}

TEST(SchemaErrorFilter, DropsSchemaErrorsAndTheEmptyLineAfter)
{
  const std::string error =
    "Schema error: Trying to register schema with name Abs (domain:  version: 1) from file "
    "./onnx/defs/math/old.cc line 2747, but it is already registered from file "
    "./onnx/defs/math/old.cc line 2747\n\n";
  EXPECT_EQ(filtered(error + error + "after\n"), "after\n");
  EXPECT_EQ(filtered("before\n" + error + "\nafter\n"), "before\n\nafter\n");
  EXPECT_EQ(filtered("Schema error: x\nnext\n"), "next\n");
}

TEST(SchemaErrorFilter, PassesPiecesAsWritten)
{
  std::ostringstream out;
  SchemaErrorFilter filter(out.rdbuf());
  std::ostream stream(&filter);
  stream << std::unitbuf;
  stream << "Loading";
  EXPECT_EQ(out.str(), "Loading");
  stream << " model" << std::endl;
  EXPECT_EQ(out.str(), "Loading model\n");
  // Held while it may yet be a schema error
  stream << "Schema";
  EXPECT_EQ(out.str(), "Loading model\n");
  stream << " error: dropped" << std::endl << std::endl;
  stream << "Schemas" << std::endl;
  EXPECT_EQ(out.str(), "Loading model\nSchemas\n");
}

TEST(SchemaErrorFilter, FiltersStdCerr)
{
  std::ostringstream out;
  std::streambuf * original = std::cerr.rdbuf(out.rdbuf());
  audio2_sherpa_stt::filter_schema_errors();
  audio2_sherpa_stt::filter_schema_errors();  // once only
  std::cerr << "Schema error: " << "x" << std::endl << std::endl << "kept" << std::endl;
  std::cerr.rdbuf(original);
  EXPECT_EQ(out.str(), "kept\n");
}
