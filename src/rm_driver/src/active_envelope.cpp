#include "rm_driver/active_envelope.hpp"
#include "rm_driver/keepout.hpp"
#include <boost/asio/ip/tcp.hpp>
#include <json/json.h>
#include <chrono>
#include <sstream>

namespace rm_driver {
namespace {
Json::Value exchange(const ActiveEnvelope &controller, const Json::Value &request,
                     bool allow_missing_ack = false) {
    boost::asio::ip::tcp::iostream stream;
    stream.expires_after(std::chrono::seconds(1));
    stream.connect(boost::asio::ip::tcp::endpoint(
        boost::asio::ip::make_address(controller.address), controller.port));
    Json::StreamWriterBuilder writer;
    writer["indentation"] = "";
    stream << Json::writeString(writer, request) << "\r\n" << std::flush;
    require_guard(bool(stream), "active envelope request failed");
    char line[4096];
    if (!stream.getline(line, sizeof(line))) {
        // Some Gen3 builds apply a temporary envelope without acknowledging it.
        // The caller must verify every sphere through a separate read before enabling motion.
        if (allow_missing_ack && stream.gcount() == 0 &&
            stream.error() == boost::asio::error::timed_out) return {};
        throw std::runtime_error("active envelope response unavailable");
    }
    Json::Value reply;
    Json::CharReaderBuilder reader;
    reader["rejectDupKeys"] = true;
    reader["failIfExtra"] = true;
    std::istringstream input(line);
    std::string error;
    require_guard(Json::parseFromStream(reader, input, &reply, &error) &&
                  reply.isObject() && reply["command"] == request["command"],
                  "invalid active envelope response");
    return reply;
}

int millimetres(float metres) {
    const double value = double(metres) * 1000.;
    require_guard(std::abs(value) <= std::numeric_limits<int>::max() &&
                  std::abs(value - std::round(value)) < 1e-4, "envelope requires whole millimetres");
    return static_cast<int>(std::round(value));
}
}

rm_envelope_balls_list_t ActiveEnvelope::read() const {
    Json::Value request;
    request["command"] = "get_tool_envelope";
    const auto reply = exchange(*this, request);
    const auto &list = reply["list"];
    require_guard(!reply.isMember("get_state") && list.isArray() && list.size() <= 5,
                  "invalid active envelope list");
    rm_envelope_balls_list_t balls{};
    for (const auto &entry : list) {
        require_guard(entry.isObject() && entry["x"].isInt() && entry["y"].isInt() &&
                      entry["z"].isInt() && entry["radius"].isInt() && entry["radius"].asInt() > 0,
                      "invalid active envelope sphere");
        auto &b = balls.balls[balls.size++];
        b.x = entry["x"].asInt() / 1000.f;
        b.y = entry["y"].asInt() / 1000.f;
        b.z = entry["z"].asInt() / 1000.f;
        b.radius = entry["radius"].asInt() / 1000.f;
    }
    return balls;
}

void ActiveEnvelope::install(const rm_envelope_balls_list_t &balls) const {
    Json::Value request;
    request["command"] = "set_tool_envelope";
    for (int i = 0; i < balls.size; ++i) {
        const auto &b = balls.balls[i];
        Json::Value entry;
        entry["name"] = b.name;
        entry["x"] = millimetres(b.x);
        entry["y"] = millimetres(b.y);
        entry["z"] = millimetres(b.z);
        entry["radius"] = millimetres(b.radius);
        request["list"].append(entry);
    }
    const auto reply = exchange(*this, request, true);
    require_guard(reply.isNull() || reply["set_state"] == Json::Value(true),
                  "active envelope installation rejected");
}
}
