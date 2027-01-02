#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>

#include "Publisher.hpp"
#include "Subscriber.hpp"
#include "Settings.hpp"

namespace rbq_sdk {

/**
 * ROS2 service client over bare DDS — the other half of ServiceServer, wire-compatible with rmw_cyclonedds.
 *
 * Service "/rbq/motion/set_param" maps to topics "rq/rbq/motion/set_paramRequest" / "rr/rbq/motion/set_paramReply".
 * Req/Res carry the rmw request header (rmw_client_guid, rmw_sequence_id); call() fills it and takes only the
 * reply that echoes this client's guid and that call's sequence number — other clients share the reply topic.
 */
template <typename Req, typename Res>
class ServiceClient {
public:
    explicit ServiceClient(const std::string& service_name)
        : state_(std::make_shared<State>()),
          pub_("rq" + service_name + "Request", srv_writer_qos()),
          sub_([st = state_](const Res& res) { st->onReply(res); },
               "rr" + service_name + "Reply", srv_reader_qos())
    {}

    /// Send req and wait for its reply. Right after start-up the service is not discovered yet, so this first waits
    /// for both directions to match — within the same timeout. std::nullopt = no reply (service not running, timeout).
    std::optional<Res> call(Req req, std::chrono::milliseconds timeout = std::chrono::milliseconds(3000))
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (!matched() && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));

        std::unique_lock<std::mutex> lk(state_->mx);
        const int64_t seq = ++state_->seq;
        req.rmw_client_guid(state_->guid);
        req.rmw_sequence_id(seq);
        state_->replies[seq] = std::nullopt;
        lk.unlock();
        const bool sent = pub_.write(req);
        lk.lock();
        if (sent) state_->cv.wait_until(lk, deadline, [&] { return state_->replies[seq].has_value(); });
        std::optional<Res> out = std::move(state_->replies[seq]);
        state_->replies.erase(seq);
        return out;
    }

private:
    struct State {
        std::mutex mx;
        std::condition_variable cv;
        const uint64_t guid = (uint64_t(std::random_device{}()) << 32) | std::random_device{}();
        int64_t seq = 0;
        std::map<int64_t, std::optional<Res>> replies;   ///< calls waiting, by sequence number

        void onReply(const Res& res)
        {
            std::lock_guard<std::mutex> lk(mx);
            if (res.rmw_client_guid() != guid) return;            // another client's reply
            const auto it = replies.find(res.rmw_sequence_id());
            if (it == replies.end()) return;                      // came after its call timed out
            it->second = res;
            cv.notify_all();
        }
    };

    bool matched()
    {
        if (!pub_.hasSubscribers()) return false;
        try {
            return sub_.reader().subscription_matched_status().current_count() > 0;
        } catch (...) {
            return false;
        }
    }

    std::shared_ptr<State> state_;   ///< declared first: the reply callback holds it, not this
    Publisher<Req> pub_;
    Subscriber<Res> sub_;
};

} // namespace rbq_sdk
