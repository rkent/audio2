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

// The audio transport "websocket": streams of chunks over WebSocket connections, one binary
// message a chunk (wire_format.hpp), to and from browsers and other programs that need not run
// ROS. An endpoint either connects to a server (ws://HOST:PORT/PATH) or serves (serve://...):
// see endpoint.hpp. Writers and listeners may be of either kind:
//
// - A served path takes chunks from every client connected to it, for the listeners of that
//   path, and sends the chunks of its writers to every client connected to it.
// - A connection sends its writers' chunks to the server, and gives its listeners the chunks the
//   server sends. It reconnects by itself when it is lost.
//
// Servers and connections stay open, once opened, as long as the transport, so that clients
// stay connected between streams. Chunks are lost, not queued without limit, while a connection
// is down or its peer too slow: a connection holds what is written while it connects, up to
// MAX_PENDING and PENDING_AGE.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "audio2_stream/AudioTransport.hpp"
#include "endpoint.hpp"
#include "ixwebsocket/IXNetSystem.h"
#include "ixwebsocket/IXWebSocket.h"
#include "ixwebsocket/IXWebSocketServer.h"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "wire_format.hpp"

namespace audio2_websocket
{

namespace
{

using audio2_stream::ChunkCallback;
using audio2_stream::ChunkEvent;

// The largest message taken
constexpr uint64_t MAX_MESSAGE_BYTES = 16u << 20;
// Bytes a connection may hold unsent before chunks are dropped: some seconds of audio
constexpr std::size_t MAX_CLIENT_BACKLOG = 1u << 20;
// What a connection holds while it connects or reconnects, the newest kept: at most this many
// bytes, written at most PENDING_AGE ago, so that little of what it sends late is stale
constexpr std::size_t MAX_PENDING = 512u << 10;
constexpr auto PENDING_AGE = std::chrono::seconds(2);
// Bytes a server may hold unsent before chunks are dropped
constexpr std::size_t MAX_SERVER_BACKLOG = 4u << 20;
// How long a server waits for a slow client to take a chunk before it drops the client
constexpr int SEND_TIMEOUT_S = 2;
// No pings from servers: a lost client is found when a send to it times out
constexpr int PING_INTERVAL_S = -1;
// Policy violation: a connection to a path that is not served, or without the token
constexpr uint16_t CLOSE_POLICY = 1008;

// What a transport's servers and connections share: the node's settings
struct Context
{
  rclcpp::Logger logger;
  rclcpp::Clock::SharedPtr clock;
  SampleEncoding encoding = SampleEncoding::S16LE;
  std::string token;
};

// A listener's callback. Called by connection threads, so not at once, and not once stopped.
struct Listening
{
  std::mutex mutex;
  bool active = true;
  ChunkCallback on_chunk;

  void deliver(const ChunkEvent & chunk)
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (active) {
      on_chunk(chunk);
    }
  }

  // Wait for a call in progress, and make no more
  void stop()
  {
    std::lock_guard<std::mutex> lock(mutex);
    active = false;
  }
};

// Decode a message for listeners, logging why if it cannot be
bool decode(const Context & context, const std::string & message, ChunkEvent & chunk)
{
  if (auto err = decode_message(message, context.clock->now(), chunk)) {
    static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
    RCLCPP_ERROR_THROTTLE(context.logger, throttle_clock, 5000,
      "websocket: dropping a message that is not an audio chunk: %s", err->c_str());
    return false;
  }
  return true;
}

// A WebSocket server, at one address, that every transport of the process shares
class ServerHub
{
public:
  // The server at endpoint's address, started if it is not yet. Its settings (the token) are
  // those of the first transport to open it.
  static std::shared_ptr<ServerHub> open(
    const Endpoint & endpoint,
    const std::shared_ptr<const Context> & context, std::string & error)
  {
    static std::mutex registry_mutex;
    static std::map<std::string, std::weak_ptr<ServerHub>> registry;
    std::lock_guard<std::mutex> lock(registry_mutex);
    auto & entry = registry[endpoint.address()];
    if (auto hub = entry.lock()) {
      return hub;
    }
    std::shared_ptr<ServerHub> hub(new ServerHub(endpoint, context));
    if (auto err = hub->start()) {
      error = *err;
      return nullptr;
    }
    entry = hub;
    return hub;
  }

  ~ServerHub()
  {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      stopping_ = true;
    }
    queue_cv_.notify_all();
    // Closes the clients, and waits for their threads: no message is handled after this
    server_.stop();
    if (sender_.joinable()) {
      sender_.join();
    }
  }

  ServerHub(const ServerHub &) = delete;
  ServerHub & operator=(const ServerHub &) = delete;

  // Let clients connect to path to receive what writers send there
  void serve_writer(const std::string & path)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    writer_paths_.insert(path);
  }

  std::shared_ptr<Listening> add_listener(const std::string & path, ChunkCallback on_chunk)
  {
    auto listening = std::make_shared<Listening>();
    listening->on_chunk = std::move(on_chunk);
    std::lock_guard<std::mutex> lock(mutex_);
    listeners_.emplace(path, listening);
    return listening;
  }

  void remove_listener(const std::string & path, const std::shared_ptr<Listening> & listening)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto [first, last] = listeners_.equal_range(path);
      for (auto it = first; it != last; ++it) {
        if (it->second == listening) {
          listeners_.erase(it);
          break;
        }
      }
    }
    listening->stop();
  }

  // Send a message to every client of path, from the server's sending thread. Dropped if too
  // much is waiting to be sent.
  void send(const std::string & path, std::string message)
  {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (queued_bytes_ + message.size() > MAX_SERVER_BACKLOG) {
        static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(context_->logger, throttle_clock, 5000,
          "websocket: dropping audio for %s%s: its clients are not taking it fast enough",
          endpoint_.address().c_str(), path.c_str());
        return;
      }
      queued_bytes_ += message.size();
      queue_.emplace_back(path, std::move(message));
    }
    queue_cv_.notify_one();
  }

private:
  struct Client
  {
    std::weak_ptr<ix::WebSocket> socket;
    std::string path;
  };

  ServerHub(const Endpoint & endpoint, std::shared_ptr<const Context> context)
  : endpoint_(endpoint), context_(std::move(context)),
    server_(endpoint.port, endpoint.host, ix::SocketServer::kDefaultTcpBacklog,
      ix::SocketServer::kDefaultMaxConnections, ix::WebSocketServer::kDefaultHandShakeTimeoutSecs,
      endpoint.host.find(':') != std::string::npos ? AF_INET6 : AF_INET,
      PING_INTERVAL_S, SEND_TIMEOUT_S)
  {}

  std::optional<std::string> start()
  {
    server_.setMaxMessageSize(MAX_MESSAGE_BYTES);
    server_.disablePerMessageDeflate();
    server_.setLogCallback([logger = context_->logger](ix::LogLevel level,
      const std::string & message) {
        if (level == ix::LogLevel::Error) {
          RCLCPP_WARN(logger, "websocket server: %s", message.c_str());
        } else {
          RCLCPP_DEBUG(logger, "websocket server: %s", message.c_str());
        }
      });
    server_.setOnConnectionCallback([this](std::weak_ptr<ix::WebSocket> weak,
      std::shared_ptr<ix::ConnectionState> state) {
        auto socket = weak.lock();
        if (!socket) {
          return;
        }
        socket->setOnMessageCallback([this, weak, state](const ix::WebSocketMessagePtr & msg) {
          on_message(weak, *state, msg);
          });
      });
    const auto [listening, error] = server_.listen();
    if (!listening) {
      return "cannot serve on " + endpoint_.address() + ": " + error;
    }
    server_.start();
    sender_ = std::thread([this]() {send_loop();});
    RCLCPP_INFO(context_->logger, "websocket: serving audio chunks on %s",
      endpoint_.address().c_str());
    return std::nullopt;
  }

  void on_message(
    const std::weak_ptr<ix::WebSocket> & weak, ix::ConnectionState & state,
    const ix::WebSocketMessagePtr & msg)
  {
    const std::string & id = state.getId();
    switch (msg->type) {
      case ix::WebSocketMessageType::Open: {
          std::string path, query;
          split_uri(msg->openInfo.uri, path, query);
          auto socket = weak.lock();
          if (!socket) {
            return;
          }
          if (!context_->token.empty() && query_value(query, "token") != context_->token) {
            RCLCPP_WARN(context_->logger, "websocket: refusing %s, to %s%s: wrong or no token",
              state.getRemoteIp().c_str(), endpoint_.address().c_str(), path.c_str());
            socket->close(CLOSE_POLICY, "wrong or no token");
            return;
          }
          std::lock_guard<std::mutex> lock(mutex_);
          if (!writer_paths_.count(path) && !listeners_.count(path)) {
            RCLCPP_WARN(context_->logger, "websocket: refusing %s, to %s%s: nothing is served "
              "there", state.getRemoteIp().c_str(), endpoint_.address().c_str(), path.c_str());
            socket->close(CLOSE_POLICY, "no audio is served at " + path);
            return;
          }
          clients_[id] = Client{weak, path};
          RCLCPP_INFO(context_->logger, "websocket: %s connected to %s%s",
            state.getRemoteIp().c_str(), endpoint_.address().c_str(), path.c_str());
          break;
        }
      case ix::WebSocketMessageType::Message: {
          if (!msg->binary) {
            return;
          }
          std::vector<std::shared_ptr<Listening>> targets;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            auto client = clients_.find(id);
            if (client == clients_.end()) {
              return;
            }
            auto [first, last] = listeners_.equal_range(client->second.path);
            for (auto it = first; it != last; ++it) {
              targets.push_back(it->second);
            }
          }
          ChunkEvent chunk;
          if (targets.empty() || !decode(*context_, msg->str, chunk)) {
            return;
          }
          // Called without the hub's lock, so a callback may write
          for (const auto & listening : targets) {
            listening->deliver(chunk);
          }
          break;
        }
      case ix::WebSocketMessageType::Close: {
          std::lock_guard<std::mutex> lock(mutex_);
          if (clients_.erase(id)) {
            RCLCPP_INFO(context_->logger, "websocket: %s disconnected from %s",
              state.getRemoteIp().c_str(), endpoint_.address().c_str());
          }
          break;
        }
      case ix::WebSocketMessageType::Error:
        RCLCPP_WARN(context_->logger, "websocket: connection from %s to %s: %s",
          state.getRemoteIp().c_str(), endpoint_.address().c_str(),
          msg->errorInfo.reason.c_str());
        break;
      default:
        break;
    }
  }

  void send_loop()
  {
    while (true) {
      std::pair<std::string, std::string> item;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait(lock, [this]() {return stopping_ || !queue_.empty();});
        if (stopping_) {
          return;
        }
        item = std::move(queue_.front());
        queue_.pop_front();
        queued_bytes_ -= item.second.size();
      }
      std::vector<std::shared_ptr<ix::WebSocket>> sockets;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto & [id, client] : clients_) {
          if (client.path == item.first) {
            if (auto socket = client.socket.lock()) {
              sockets.push_back(std::move(socket));
            }
          }
        }
      }
      // A send waits for a slow client, up to SEND_TIMEOUT_S
      for (const auto & socket : sockets) {
        if (socket->getReadyState() == ix::ReadyState::Open) {
          socket->sendBinary(item.second);
        }
      }
    }
  }

  const Endpoint endpoint_;
  const std::shared_ptr<const Context> context_;
  ix::WebSocketServer server_;
  std::mutex mutex_;
  std::multimap<std::string, std::shared_ptr<Listening>> listeners_;
  std::set<std::string> writer_paths_;
  // Clients that may send and receive, by connection id
  std::map<std::string, Client> clients_;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<std::pair<std::string, std::string>> queue_;
  std::size_t queued_bytes_ = 0;
  bool stopping_ = false;
  std::thread sender_;
};

// A connection to a WebSocket server, kept open: reconnected when lost
class ClientConnection
{
public:
  ClientConnection(std::string url, std::shared_ptr<const Context> context)
  : url_(std::move(url)), context_(std::move(context))
  {
    socket_.setUrl(url_);
    socket_.setMaxMessageSize(MAX_MESSAGE_BYTES);
    socket_.disablePerMessageDeflate();
    socket_.enableAutomaticReconnection();
    socket_.setMinWaitBetweenReconnectionRetries(100);
    socket_.setMaxWaitBetweenReconnectionRetries(2000);
    socket_.setOnMessageCallback([this](const ix::WebSocketMessagePtr & msg) {on_message(msg);});
    socket_.start();
  }

  ~ClientConnection()
  {
    // Waits for the connection's thread: no message is handled after this
    socket_.stop();
  }

  ClientConnection(const ClientConnection &) = delete;
  ClientConnection & operator=(const ClientConnection &) = delete;

  // Send a message without waiting for it to be sent. While the connection is down, messages
  // are held, up to MAX_PENDING bytes and PENDING_AGE (the oldest dropped), and sent when it is
  // up. Dropped if
  // too much is waiting to be sent.
  void send(std::string message)
  {
    static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
    std::lock_guard<std::mutex> lock(send_mutex_);
    if (!open_) {
      const auto now = std::chrono::steady_clock::now();
      pending_bytes_ += message.size();
      pending_.emplace_back(now, std::move(message));
      bool dropped = false;
      while (!pending_.empty() &&
        (pending_bytes_ > MAX_PENDING || now - pending_.front().first > PENDING_AGE))
      {
        pending_bytes_ -= pending_.front().second.size();
        pending_.pop_front();
        dropped = true;
      }
      if (dropped) {
        RCLCPP_WARN_THROTTLE(context_->logger, throttle_clock, 5000,
          "websocket: dropping audio for %s: not connected", url_.c_str());
      }
      return;
    }
    if (socket_.bufferedAmount() + message.size() > MAX_CLIENT_BACKLOG) {
      RCLCPP_WARN_THROTTLE(context_->logger, throttle_clock, 5000,
        "websocket: dropping audio for %s: the server is not taking it fast enough",
        url_.c_str());
      return;
    }
    socket_.sendBinary(message);
  }

  std::shared_ptr<Listening> add_listener(ChunkCallback on_chunk)
  {
    auto listening = std::make_shared<Listening>();
    listening->on_chunk = std::move(on_chunk);
    std::lock_guard<std::mutex> lock(mutex_);
    listeners_.push_back(listening);
    return listening;
  }

  void remove_listener(const std::shared_ptr<Listening> & listening)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      std::erase(listeners_, listening);
    }
    listening->stop();
  }

private:
  void on_message(const ix::WebSocketMessagePtr & msg)
  {
    switch (msg->type) {
      case ix::WebSocketMessageType::Open: {
          RCLCPP_INFO(context_->logger, "websocket: connected to %s", url_.c_str());
          // What was held while connecting goes first
          std::lock_guard<std::mutex> lock(send_mutex_);
          for (const auto & [written, message] : pending_) {
            socket_.sendBinary(message);
          }
          pending_.clear();
          pending_bytes_ = 0;
          open_ = true;
          break;
        }
      case ix::WebSocketMessageType::Close: {
          RCLCPP_INFO(context_->logger, "websocket: disconnected from %s (%u %s)", url_.c_str(),
            static_cast<unsigned>(msg->closeInfo.code), msg->closeInfo.reason.c_str());
          std::lock_guard<std::mutex> lock(send_mutex_);
          open_ = false;
          break;
        }
      case ix::WebSocketMessageType::Error: {
          static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_THROTTLE(context_->logger, throttle_clock, 10000,
            "websocket: cannot connect to %s: %s; retrying", url_.c_str(),
            msg->errorInfo.reason.c_str());
          break;
        }
      case ix::WebSocketMessageType::Message: {
          if (!msg->binary) {
            return;
          }
          std::vector<std::shared_ptr<Listening>> targets;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            targets = listeners_;
          }
          ChunkEvent chunk;
          if (targets.empty() || !decode(*context_, msg->str, chunk)) {
            return;
          }
          for (const auto & listening : targets) {
            listening->deliver(chunk);
          }
          break;
        }
      default:
        break;
    }
  }

  const std::string url_;
  const std::shared_ptr<const Context> context_;
  std::mutex mutex_;
  std::vector<std::shared_ptr<Listening>> listeners_;
  // Guards what follows
  std::mutex send_mutex_;
  bool open_ = false;
  // Messages written while the connection was down, with when
  std::deque<std::pair<std::chrono::steady_clock::time_point, std::string>> pending_;
  std::size_t pending_bytes_ = 0;
  ix::WebSocket socket_;
};

class ServerWriter : public audio2_stream::ChunkWriter
{
public:
  ServerWriter(std::shared_ptr<ServerHub> hub, std::string path, SampleEncoding encoding)
  : hub_(std::move(hub)), path_(std::move(path)), encoding_(encoding) {}

  std::optional<std::string> write(const ChunkEvent & chunk) override
  {
    std::string message;
    if (auto err = encode_message(chunk, encoding_, message)) {
      return err;
    }
    hub_->send(path_, std::move(message));
    return std::nullopt;
  }

private:
  std::shared_ptr<ServerHub> hub_;
  std::string path_;
  SampleEncoding encoding_;
};

class ClientWriter : public audio2_stream::ChunkWriter
{
public:
  ClientWriter(std::shared_ptr<ClientConnection> connection, SampleEncoding encoding)
  : connection_(std::move(connection)), encoding_(encoding) {}

  std::optional<std::string> write(const ChunkEvent & chunk) override
  {
    std::string message;
    if (auto err = encode_message(chunk, encoding_, message)) {
      return err;
    }
    connection_->send(std::move(message));
    return std::nullopt;
  }

private:
  std::shared_ptr<ClientConnection> connection_;
  SampleEncoding encoding_;
};

class ServerListener : public audio2_stream::ChunkListener
{
public:
  ServerListener(std::shared_ptr<ServerHub> hub, std::string path, ChunkCallback on_chunk)
  : hub_(std::move(hub)), path_(std::move(path)),
    listening_(hub_->add_listener(path_, std::move(on_chunk))) {}

  ~ServerListener() override {hub_->remove_listener(path_, listening_);}

  ServerListener(const ServerListener &) = delete;
  ServerListener & operator=(const ServerListener &) = delete;

private:
  std::shared_ptr<ServerHub> hub_;
  std::string path_;
  std::shared_ptr<Listening> listening_;
};

class ClientListener : public audio2_stream::ChunkListener
{
public:
  ClientListener(std::shared_ptr<ClientConnection> connection, ChunkCallback on_chunk)
  : connection_(std::move(connection)),
    listening_(connection_->add_listener(std::move(on_chunk))) {}

  ~ClientListener() override {connection_->remove_listener(listening_);}

  ClientListener(const ClientListener &) = delete;
  ClientListener & operator=(const ClientListener &) = delete;

private:
  std::shared_ptr<ClientConnection> connection_;
  std::shared_ptr<Listening> listening_;
};

}  // namespace

class WebSocketTransport : public audio2_stream::AudioTransport
{
public:
  ~WebSocketTransport() override
  {
    // The servers and connections close before the network system they use
    clients_.clear();
    servers_.clear();
    if (net_initialized_) {
      ix::uninitNetSystem();
    }
  }

  std::optional<std::string> initialize(rclcpp::Node & node, const std::string & name) override
  {
    auto context = std::make_shared<Context>(Context{node.get_logger(), node.get_clock(),
          SampleEncoding::S16LE, ""});
    try {
      // Declared once: initialization is retried after a failure
      auto declare = [&node, &name](const std::string & parameter, const std::string & value,
        const std::string & description) {
          if (node.has_parameter(name + "." + parameter)) {
            return node.get_parameter(name + "." + parameter).as_string();
          }
          rcl_interfaces::msg::ParameterDescriptor desc;
          desc.read_only = true;
          desc.description = description;
          return node.declare_parameter(name + "." + parameter, value, desc);
        };
      const std::string encoding = declare("encoding", "s16le",
          "How the samples of the chunks sent are encoded: s16le (16-bit integers) or f32le "
          "(32-bit floats)");
      context->token = declare("token", "",
          "If not empty, served paths take only clients whose URL has the query token=<this>, "
          "and connections add it to their URLs");
      const auto parsed = parse_sample_encoding(encoding);
      if (!parsed) {
        return name + ".encoding must be s16le or f32le, not \"" + encoding + "\"";
      }
      context->encoding = *parsed;
    } catch (const std::exception & e) {
      return std::string(e.what());
    }
    if (!net_initialized_) {
      if (!ix::initNetSystem()) {
        return std::string("cannot start the network system");
      }
      net_initialized_ = true;
    }
    context_ = context;
    return std::nullopt;
  }

  std::optional<std::string> open_writer(
    const std::string & endpoint,
    std::unique_ptr<audio2_stream::ChunkWriter> & writer) override
  {
    Endpoint parsed;
    if (auto err = prepare(endpoint, parsed)) {
      return err;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (parsed.serve) {
      std::string error;
      auto hub = server(parsed, error);
      if (!hub) {
        return error;
      }
      hub->serve_writer(parsed.path);
      writer = std::make_unique<ServerWriter>(hub, parsed.path, context_->encoding);
    } else {
      writer = std::make_unique<ClientWriter>(client(parsed), context_->encoding);
    }
    return std::nullopt;
  }

  std::optional<std::string> listen(
    const std::string & endpoint, ChunkCallback on_chunk,
    std::unique_ptr<audio2_stream::ChunkListener> & listener) override
  {
    if (!on_chunk) {
      return std::string("no callback");
    }
    Endpoint parsed;
    if (auto err = prepare(endpoint, parsed)) {
      return err;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (parsed.serve) {
      std::string error;
      auto hub = server(parsed, error);
      if (!hub) {
        return error;
      }
      listener = std::make_unique<ServerListener>(hub, parsed.path, std::move(on_chunk));
    } else {
      listener = std::make_unique<ClientListener>(client(parsed), std::move(on_chunk));
    }
    return std::nullopt;
  }

private:
  std::optional<std::string> prepare(const std::string & endpoint, Endpoint & parsed) const
  {
    if (!context_) {
      return std::string("the transport is not initialized");
    }
    if (auto err = parse_endpoint(endpoint, parsed)) {
      return err;
    }
    if (!parsed.serve && !context_->token.empty() && !query_value(parsed.query, "token")) {
      parsed.query += (parsed.query.empty() ? "" : "&") + std::string("token=") +
        context_->token;
    }
    return std::nullopt;
  }

  // Called with mutex_ held
  std::shared_ptr<ServerHub> server(const Endpoint & endpoint, std::string & error)
  {
    auto & hub = servers_[endpoint.address()];
    if (!hub) {
      hub = ServerHub::open(endpoint, context_, error);
      if (!hub) {
        servers_.erase(endpoint.address());
        return nullptr;
      }
    }
    return hub;
  }

  // Called with mutex_ held
  std::shared_ptr<ClientConnection> client(const Endpoint & endpoint)
  {
    auto & connection = clients_[endpoint.url()];
    if (!connection) {
      connection = std::make_shared<ClientConnection>(endpoint.url(), context_);
    }
    return connection;
  }

  std::shared_ptr<const Context> context_;
  bool net_initialized_ = false;
  std::mutex mutex_;
  // Kept open as long as the transport
  std::map<std::string, std::shared_ptr<ServerHub>> servers_;
  std::map<std::string, std::shared_ptr<ClientConnection>> clients_;
};

}  // namespace audio2_websocket

PLUGINLIB_EXPORT_CLASS(audio2_websocket::WebSocketTransport, audio2_stream::AudioTransport)
