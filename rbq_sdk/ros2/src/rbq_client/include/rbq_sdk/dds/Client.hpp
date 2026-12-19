#pragma once

// ROS 2 (rclcpp) transport for SportClient and ArmClient. The C++ SDK has the same class over bare CycloneDDS
// (rbq_sdk/cpp/rbq_sdk_cpp/include/dds/Client.hpp); this package installs the C++ SDK's own SportClient.hpp and
// ArmClient.hpp on top of this file, so a ROS 2 program calls them with exactly the C++ code and the two never drift.
// Keep the public part the same as the C++ one: the RPC_* codes, Call, CallNoReply, SetTimeout, SetNoReply, NoReply,
// GetApiVersion and the protected RegistApi / SetApiVersion.
//
// Wire: /api/<service>/request and /response (DDS rt/api/<service>/…) with api/msg/Request and Response — the same
// channel and type (api::msg::dds_::Request_) as the C++ and Python SDKs. Each client has its own node and spins it
// on its own thread, so a call gets its answer whether or not the program spins its nodes.

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <api/msg/request.hpp>
#include <api/msg/response.hpp>

namespace rbq_sdk {

// Unitree-compatible RPC error codes (mirror unitree_sdk2py.rpc.internal).
constexpr int32_t RPC_OK                       = 0;
constexpr int32_t RPC_ERR_UNKNOWN              = 3001;
constexpr int32_t RPC_ERR_CLIENT_SEND          = 3102;
constexpr int32_t RPC_ERR_CLIENT_API_NOT_REG   = 3103;
constexpr int32_t RPC_ERR_CLIENT_API_TIMEOUT   = 3104;
constexpr int32_t RPC_ERR_CLIENT_API_NOT_MATCH = 3105;

// IDs <= 100 are internal/reserved and skip the api map check.
constexpr int32_t RPC_INTERNAL_API_ID_MAX = 100;

class Client {
public:
    using Request_  = ::api::msg::Request;
    using Response_ = ::api::msg::Response;

    explicit Client(const std::string& service_name, bool enable_lease = false)
        : service_name_(service_name), enable_lease_(enable_lease)
    {
        if (!rclcpp::ok()) rclcpp::init(0, nullptr);   // a program that never called rclcpp::init
        static std::atomic<int> count{0};
        node_ = rclcpp::Node::make_shared("rbq_" + service_name_ + "_client_" + std::to_string(::getpid()) + "_" +
                                          std::to_string(count++));
        // Reliable + keep last, like the robot's server (and the C++ SDK's service QoS).
        const auto qos = rclcpp::QoS(rclcpp::KeepLast(8)).reliable();
        const std::string base = "/api/" + service_name_;
        pub_ = node_->create_publisher<Request_>(base + "/request", qos);
        sub_ = node_->create_subscription<Response_>(
            base + "/response", qos, [this](Response_::ConstSharedPtr r) { OnResponse(*r); });
        exec_.add_node(node_);
        spin_ = std::thread([this] { exec_.spin(); });
    }

    virtual ~Client() {
        exec_.cancel();               // stop callbacks before pending_ goes away
        if (spin_.joinable()) spin_.join();
        exec_.remove_node(node_);
    }

    Client(const Client&) = delete;
    Client& operator=(const Client&) = delete;

    void SetTimeout(float seconds)         { timeout_us_ = static_cast<int64_t>(seconds * 1e6); }
    void SetTimeout(int64_t microseconds)  { timeout_us_ = microseconds; }

    // false (default) = every call waits for the answer, like Unitree. true = calls without an output buffer
    // are fire-and-forget (streaming over Wi-Fi). The with-data Call(..., data) always waits.
    void SetNoReply(bool no_reply) { no_reply_default_ = no_reply; }
    bool NoReply() const           { return no_reply_default_; }

    const std::string& GetApiVersion() const { return api_version_; }

    // Waits for the answer. Returns response.header.status.code, or one of RPC_ERR_* on local error / timeout.
    int32_t Call(int32_t api_id, const std::string& parameter, std::string& data) {
        return CallBlocking(api_id, parameter, data);
    }

    // Honors SetNoReply: fire-and-forget when true, otherwise the with-data overload with the answer dropped.
    int32_t Call(int32_t api_id, const std::string& parameter) {
        if (no_reply_default_) return CallNoReply(api_id, parameter);
        std::string discarded;
        return CallBlocking(api_id, parameter, discarded);
    }

    // Fire-and-forget — sets policy.noreply = true; returns RPC_OK once written.
    int32_t CallNoReply(int32_t api_id, const std::string& parameter) {
        int32_t priority = 0;
        if (!CheckApi(api_id, priority)) return RPC_ERR_CLIENT_API_NOT_REG;
        Request_ req;
        FillHeader(req, NextId(), api_id, priority, /*no_reply=*/true);
        req.parameter = parameter;
        return Publish(req) ? RPC_OK : RPC_ERR_CLIENT_SEND;
    }

protected:
    void SetApiVersion(const std::string& v) { api_version_ = v; }

    void RegistApi(int32_t api_id, int32_t priority = 0) {
        std::lock_guard<std::mutex> lk(api_mx_);
        api_map_[api_id] = priority;
    }

private:
    struct Pending {
        std::condition_variable cv;
        bool ready{false};
        Response_ response;
    };

    int32_t CallBlocking(int32_t api_id, const std::string& parameter, std::string& data) {
        int32_t priority = 0;
        if (!CheckApi(api_id, priority)) return RPC_ERR_CLIENT_API_NOT_REG;

        const int64_t id = NextId();
        auto pending = std::make_shared<Pending>();
        {
            std::lock_guard<std::mutex> lk(pending_mx_);
            pending_.emplace(id, pending);
        }

        Request_ req;
        FillHeader(req, id, api_id, priority, /*no_reply=*/false);
        req.parameter = parameter;

        // Right after start-up the robot's service is not discovered yet: a request written then is lost. Wait for
        // both directions to match first, within the same timeout — as the C++ and Python SDKs do.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::microseconds(timeout_us_.load());
        while (!ServerMatched() && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));

        if (!Publish(req)) {
            std::lock_guard<std::mutex> lk(pending_mx_);
            pending_.erase(id);
            return RPC_ERR_CLIENT_SEND;
        }

        std::unique_lock<std::mutex> lk(pending_mx_);
        const bool got = pending->cv.wait_for(
            lk, std::chrono::microseconds(timeout_us_.load()), [&] { return pending->ready; });
        pending_.erase(id);

        if (!got) return RPC_ERR_CLIENT_API_TIMEOUT;
        if (pending->response.header.identity.api_id != api_id) return RPC_ERR_CLIENT_API_NOT_MATCH;
        data = pending->response.data;
        return static_cast<int32_t>(pending->response.header.status.code);
    }

    bool Publish(const Request_& req) {
        try {
            pub_->publish(req);
            return true;
        } catch (const std::exception&) {   // context shut down
            return false;
        }
    }

    bool ServerMatched() const {
        return pub_->get_subscription_count() > 0 && sub_->get_publisher_count() > 0;
    }

    bool CheckApi(int32_t api_id, int32_t& priority) {
        if (api_id <= RPC_INTERNAL_API_ID_MAX) {
            priority = 0;
            return true;
        }
        std::lock_guard<std::mutex> lk(api_mx_);
        auto it = api_map_.find(api_id);
        if (it == api_map_.end()) return false;
        priority = it->second;
        return true;
    }

    void OnResponse(const Response_& r) {
        std::lock_guard<std::mutex> lk(pending_mx_);
        auto it = pending_.find(r.header.identity.id);
        if (it == pending_.end()) return;
        it->second->response = r;
        it->second->ready = true;
        it->second->cv.notify_all();
    }

    static int64_t NextId() {
        using namespace std::chrono;
        return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
    }

    static void FillHeader(Request_& req, int64_t id, int32_t api_id, int32_t priority, bool no_reply) {
        req.header.identity.id     = id;
        req.header.identity.api_id = api_id;
        req.header.lease.id        = 0;
        req.header.policy.priority = priority;
        req.header.policy.noreply  = no_reply;
    }

    std::string service_name_;
    bool        enable_lease_;
    std::string api_version_;

    std::mutex api_mx_;
    std::unordered_map<int32_t, int32_t> api_map_;

    std::mutex pending_mx_;
    std::unordered_map<int64_t, std::shared_ptr<Pending>> pending_;

    std::atomic<int64_t> timeout_us_{1'000'000};   // 1 s, matches Unitree default
    std::atomic<bool>    no_reply_default_{false};

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<Request_>::SharedPtr pub_;
    rclcpp::Subscription<Response_>::SharedPtr sub_;
    rclcpp::executors::SingleThreadedExecutor exec_;
    std::thread spin_;
};

} // namespace rbq_sdk
