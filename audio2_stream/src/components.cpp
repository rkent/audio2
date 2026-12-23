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


// The audio2_stream nodes as composable components, for a component container, where nodes that
// stream audio to each other can pass their chunks without copying (intra-process communication).
//
// audio2_node, which runs the play and capture nodes with echo cancellation between them, has no
// component: the two nodes share the echo reference, which only that program connects.

#include "rclcpp_components/register_node_macro.hpp"
#include "nodes/audio2_capture_node.hpp"
#include "nodes/audio2_play_node.hpp"
#include "nodes/audio2_play_remote_node.hpp"
#include "nodes/audio2_record_node.hpp"
#include "nodes/audio2_stt_node.hpp"
#include "nodes/audio2_tts_node.hpp"

// The components' names, as `ros2 component load` and launch files give them
namespace audio2_stream
{
using PlayNode = ::Audio2PlayNode;
using CaptureNode = ::Audio2CaptureNode;
using PlayRemoteNode = ::Audio2PlayRemoteNode;
using RecordNode = ::Audio2RecordNode;
using SttNode = ::Audio2SttNode;
using TtsNode = ::Audio2TtsNode;
}  // namespace audio2_stream

RCLCPP_COMPONENTS_REGISTER_NODE(audio2_stream::PlayNode)
RCLCPP_COMPONENTS_REGISTER_NODE(audio2_stream::CaptureNode)
RCLCPP_COMPONENTS_REGISTER_NODE(audio2_stream::PlayRemoteNode)
RCLCPP_COMPONENTS_REGISTER_NODE(audio2_stream::RecordNode)
RCLCPP_COMPONENTS_REGISTER_NODE(audio2_stream::SttNode)
RCLCPP_COMPONENTS_REGISTER_NODE(audio2_stream::TtsNode)
