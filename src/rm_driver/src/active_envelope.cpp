// Copyright (c) 2024 Shanghai Artificial Intelligence Laboratory
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "rm_driver/active_envelope.hpp"
#include <json/json.h>
#include <chrono>
#include <sstream>
#include <boost/asio/ip/tcp.hpp>
#include "rm_driver/keepout.hpp"

namespace rm_driver
{
namespace
{
Json::Value exchange(
  const ActiveEnvelope & controller, const Json::Value & request,
  bool allow_missing_ack = false)
{
  boost::asio::ip::tcp::iostream stream;
  stream.expires_after(std::chrono::seconds(1));
  stream.connect(
    boost::asio::ip::tcp::endpoint(
      boost::asio::ip::make_address(controller.address), controller.port));
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";
  stream << Json::writeString(writer, request) << "\r\n" << std::flush;
  require_guard(static_cast<bool>(stream), "active envelope request failed");
  char line[4096];
  if (!stream.getline(line, sizeof(line))) {
    // Some Gen3 builds apply a temporary envelope without acknowledging it.
    // The caller must verify every sphere through a separate read before enabling motion.
    if (allow_missing_ack && stream.gcount() == 0 &&
      stream.error() == boost::asio::error::timed_out)
    {
      return Json::Value();
    }
    throw std::runtime_error("active envelope response unavailable");
  }
  Json::Value reply;
  Json::CharReaderBuilder reader;
  reader["rejectDupKeys"] = true;
  reader["failIfExtra"] = true;
  std::istringstream input(line);
  std::string error;
  require_guard(
    Json::parseFromStream(reader, input, &reply, &error) &&
    reply.isObject() && reply["command"] == request["command"],
    "invalid active envelope response");
  return reply;
}

int millimetres(float metres)
{
  const double value = static_cast<double>(metres) * 1000.;
  require_guard(
    std::abs(value) <= std::numeric_limits<int>::max() &&
    std::abs(value - std::round(value)) < 1e-4, "envelope requires whole millimetres");
  return static_cast<int>(std::round(value));
}
}  // namespace

rm_envelope_balls_list_t ActiveEnvelope::read() const
{
  Json::Value request;
  request["command"] = "get_tool_envelope";
  const auto reply = exchange(*this, request);
  const auto & list = reply["list"];
  require_guard(
    !reply.isMember("get_state") && list.isArray() && list.size() <= 5,
    "invalid active envelope list");
  rm_envelope_balls_list_t balls{};
  for (const auto & entry : list) {
    require_guard(
      entry.isObject() && entry["x"].isInt() && entry["y"].isInt() &&
      entry["z"].isInt() && entry["radius"].isInt() && entry["radius"].asInt() > 0,
      "invalid active envelope sphere");
    auto & b = balls.balls[balls.size++];
    b.x = entry["x"].asInt() / 1000.f;
    b.y = entry["y"].asInt() / 1000.f;
    b.z = entry["z"].asInt() / 1000.f;
    b.radius = entry["radius"].asInt() / 1000.f;
  }
  return balls;
}

void ActiveEnvelope::install(const rm_envelope_balls_list_t & balls) const
{
  Json::Value request;
  request["command"] = "set_tool_envelope";
  for (int i = 0; i < balls.size; ++i) {
    const auto & b = balls.balls[i];
    Json::Value entry;
    entry["name"] = b.name;
    entry["x"] = millimetres(b.x);
    entry["y"] = millimetres(b.y);
    entry["z"] = millimetres(b.z);
    entry["radius"] = millimetres(b.radius);
    request["list"].append(entry);
  }
  const auto reply = exchange(*this, request, true);
  require_guard(
    reply.isNull() || reply["set_state"] == Json::Value(true),
    "active envelope installation rejected");
}
}  // namespace rm_driver
