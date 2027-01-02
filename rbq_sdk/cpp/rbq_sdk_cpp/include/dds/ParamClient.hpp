#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <rbq_sdk/dds/ServiceClient.hpp>
#include <rbq_sdk/idl/ros2/GetParametersSrv_.hpp>
#include <rbq_sdk/idl/ros2/SetParametersSrv_.hpp>

namespace rbq_sdk {

/// One value for SetParam / SetService, or one read back by GetParam (rcl_interfaces/ParameterValue).
class Param {
public:
    using Raw = rcl_interfaces::msg::dds_::ParameterValue_;
    enum Type : uint8_t { NotSet = 0, Bool = 1, Integer = 2, Double = 3, String = 4 };

    Param() = default;
    Param(bool b) { raw_.type(Bool); raw_.bool_value(b); }
    template <typename T, std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<T, bool>, int> = 0>
    Param(T n) { raw_.type(Integer); raw_.integer_value(int64_t(n)); }
    Param(double d) { raw_.type(Double); raw_.double_value(d); }
    Param(const char* s) : Param(std::string(s)) {}   // not bool: a string literal would otherwise turn into true
    Param(std::string s) { raw_.type(String); raw_.string_value(std::move(s)); }
    explicit Param(const Raw& raw) : raw_(raw) {}

    Type type() const { return Type(raw_.type()); }
    /// false = the robot does not know the name, has no value for it, or did not answer
    bool isSet() const { return raw_.type() != NotSet; }
    bool toBool() const { return raw_.bool_value(); }
    int64_t toInt() const { return raw_.type() == Double ? int64_t(raw_.double_value()) : raw_.integer_value(); }
    double toDouble() const { return raw_.type() == Integer ? double(raw_.integer_value()) : raw_.double_value(); }
    const std::string& toString() const { return raw_.string_value(); }
    const Raw& raw() const { return raw_; }

private:
    Raw raw_;
};

struct ParamResult {
    std::string name;
    bool ok = false;
    std::string reason;   ///< why it failed, e.g. "unknown parameter", "out of range (0..100)" — empty when ok
};

/**
 * The robot's named settings and actions — the same names as the ROS 2 services
 * /rbq/<group>/set_param, get_param and set_service (docs: SDK › ROS 2 › Services).
 *
 *   rbq_sdk::ParamClient audio("audio");
 *   audio.SetParam("speaker_volume", 60);
 *   audio.SetService("play", "hello.wav");
 *   const auto v = audio.GetParam({"playing", "speaker_volume"});   // v[0].toBool(), v[1].toInt()
 *
 * group: "motion", "vision", "camera", "ptz" or "audio". Each call waits for the robot's answer (SetTimeout,
 * default 3 s). One result per name, in order — one name failing does not stop the others.
 */
class ParamClient {
public:
    using Entries = std::vector<std::pair<std::string, Param>>;

    explicit ParamClient(const std::string& group)
        : group_(group),
          setParam_("/rbq/" + group + "/set_param"),
          getParam_("/rbq/" + group + "/get_param"),
          setService_("/rbq/" + group + "/set_service")
    {}

    void SetTimeout(std::chrono::milliseconds timeout) { timeout_ = timeout; }

    /// Set values — numbers and text
    std::vector<ParamResult> SetParam(const Entries& entries) { return set(setParam_, entries); }
    ParamResult SetParam(const std::string& name, const Param& value) { return SetParam(Entries{{name, value}}).front(); }

    /// Run actions and switch features — mostly bool; one-shot actions take true only
    std::vector<ParamResult> SetService(const Entries& entries) { return set(setService_, entries); }
    ParamResult SetService(const std::string& name, const Param& value) { return SetService(Entries{{name, value}}).front(); }

    /// Read values, one per name in order
    std::vector<Param> GetParam(const std::vector<std::string>& names)
    {
        rcl_interfaces::srv::dds_::GetParameters_Request_ req;
        req.names(names);
        const auto res = getParam_.call(req, timeout_);
        std::vector<Param> out;
        for (size_t i = 0; i < names.size(); ++i)
            out.push_back(res && i < res->values().size() ? Param(res->values()[i]) : Param());
        return out;
    }

private:
    template <typename Client>
    std::vector<ParamResult> set(Client& client, const Entries& entries)
    {
        rcl_interfaces::srv::dds_::SetParameters_Request_ req;
        for (const auto& [name, value] : entries) {
            rcl_interfaces::msg::dds_::Parameter_ p;
            p.name(name);
            p.value(value.raw());
            req.parameters().push_back(p);
        }
        const auto res = client.call(req, timeout_);
        std::vector<ParamResult> out;
        for (size_t i = 0; i < entries.size(); ++i) {
            ParamResult r;
            r.name = entries[i].first;
            if (!res) {
                r.reason = "no reply - is /rbq/" + group_ + " running on the robot?";
            } else if (i < res->results().size()) {
                r.ok     = res->results()[i].successful();
                r.reason = res->results()[i].reason();
            } else {
                r.reason = "no result";
            }
            out.push_back(r);
        }
        return out;
    }

    std::string group_;
    std::chrono::milliseconds timeout_{3000};
    ServiceClient<rcl_interfaces::srv::dds_::SetParameters_Request_, rcl_interfaces::srv::dds_::SetParameters_Response_> setParam_;
    ServiceClient<rcl_interfaces::srv::dds_::GetParameters_Request_, rcl_interfaces::srv::dds_::GetParameters_Response_> getParam_;
    ServiceClient<rcl_interfaces::srv::dds_::SetParameters_Request_, rcl_interfaces::srv::dds_::SetParameters_Response_> setService_;
};

} // namespace rbq_sdk
