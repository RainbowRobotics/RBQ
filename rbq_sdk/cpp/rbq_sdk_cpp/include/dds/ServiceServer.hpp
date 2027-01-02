#pragma once

#include <algorithm>
#include <cstring>
#include <functional>
#include <iterator>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <dds/dds.h>

#include "Publisher.hpp"
#include "Subscriber.hpp"
#include "Settings.hpp"

namespace rbq_sdk {

/**
 * ROS2 service server over bare DDS, wire-compatible with rmw_cyclonedds clients.
 *
 * Service "/rbq/estop" maps to topics "rq/rbq/estopRequest" / "rr/rbq/estopReply".
 * Req/Res IDL types must carry leading rmw_client_guid/rmw_sequence_id members
 * (the 16-byte rmw request header); Reply echoes them so the handler never does.
 *
 * The handler runs on the DDS listener thread. Call the Reply inline for a
 * synchronous response, or move it into a deferred context (e.g. a Qt queued
 * lambda) — it shares ownership of the writer, so late replies are safe.
 *
 * A request can arrive before this side has discovered the client's reply reader, and
 * DDS drops a reply written then. Such a reply is written again once a reader of the
 * participant that sent the request is matched. A client may see a reply twice.
 */
template <typename Req, typename Res>
class ServiceServer {
public:
    using Reply   = std::function<void(Res)>;
    using Handler = std::function<void(const Req&, const Reply&)>;

    ServiceServer() = default;

    ServiceServer(const std::string& service_name, Handler handler)
        : replies_(std::make_shared<Replies>("rr" + service_name + "Reply")),
          sub_(std::make_shared<Subscriber<Req>>(Subscriber<Req>::withSample(
              [replies = replies_, handler = std::move(handler)](dds::sub::DataReader<Req>& reader,
                                                                 const dds::sub::SampleRef<Req>& sample) {
                  const Req& req = sample.data();
                  Reply reply = [replies,
                                 client = participantOf(dds_get_matched_publication_data(
                                     reader.delegate()->get_ddsc_entity(),
                                     sample.info().publication_handle().delegate().handle())),
                                 guid = req.rmw_client_guid(),
                                 seq  = req.rmw_sequence_id()](Res res) {
                      res.rmw_client_guid(guid);
                      res.rmw_sequence_id(seq);
                      replies->send(client, res);
                  };
                  handler(req, reply);
              },
              "rq" + service_name + "Request", srv_reader_qos())))
    {}

private:
    /// The participant an endpoint belongs to — what a client's request writer and reply reader have in common.
    /// All zero when the endpoint is already gone. C API: cyclonedds-cxx 0.10 throws "not supported" for these.
    static dds_guid_t participantOf(dds_builtintopic_endpoint_t* endpoint)
    {
        dds_guid_t key{};
        if (endpoint) {
            key = endpoint->participant_key;
            dds_builtintopic_free_endpoint(endpoint);
        }
        return key;
    }

    struct Replies : dds::pub::NoOpDataWriterListener<Res> {
        struct Waiting { dds_guid_t client; Res res; };
        static constexpr size_t kMaxWaiting = 100;   ///< a client that never makes a reader must not grow this forever

        Publisher<Res>     pub;
        std::mutex         mx;
        std::list<Waiting> waiting;

        explicit Replies(const std::string& topic_name) : pub(topic_name, srv_writer_qos())
        {
            pub.writer().listener(this, dds::core::status::StatusMask::publication_matched());
        }

        // Detach first, waiting for a callback in flight. cyclonedds-cxx 0.10 DataWriter::close() clears its listener pointer
        // while callbacks still start (null call), and waits for them holding the lock canReceive() needs (deadlock).
        ~Replies() { dds_set_listener(pub.writer().delegate()->get_ddsc_entity(), nullptr); }

        void send(const dds_guid_t& client, const Res& res)
        {
            {
                std::lock_guard<std::mutex> lk(mx);   // held across check and push: a match in between would be missed
                if (!canReceive(client)) {
                    waiting.push_back({client, res});
                    if (waiting.size() > kMaxWaiting) waiting.pop_front();
                }
            }
            pub.write(res);   // even when kept: the client's reader may be in another participant, matched already
        }

        void on_publication_matched(dds::pub::DataWriter<Res>&,
                                    const dds::core::status::PublicationMatchedStatus&) override
        {
            std::list<Waiting> ready;
            {
                std::lock_guard<std::mutex> lk(mx);
                for (auto it = waiting.begin(); it != waiting.end();) {
                    const auto next = std::next(it);
                    if (canReceive(it->client)) ready.splice(ready.end(), waiting, it);
                    it = next;
                }
            }
            for (const auto& w : ready) pub.write(w.res);
        }

        bool canReceive(const dds_guid_t& client)
        {
            static const dds_guid_t kGone{};
            if (!std::memcmp(&client, &kGone, sizeof client)) return true;   // unknown: write at once, as for anyone
            const dds_entity_t writer = pub.writer().delegate()->get_ddsc_entity();
            std::vector<dds_instance_handle_t> readers(32);
            int n;
            while ((n = dds_get_matched_subscriptions(writer, readers.data(), readers.size())) > int(readers.size()))
                readers.resize(n);
            return std::any_of(readers.begin(), readers.begin() + std::max(n, 0), [&](dds_instance_handle_t h) {
                const dds_guid_t key = participantOf(dds_get_matched_subscription_data(writer, h));
                return !std::memcmp(&key, &client, sizeof key);
            });
        }
    };

    std::shared_ptr<Replies>         replies_;   ///< declared first: outlives sub_'s callbacks via shared Reply
    std::shared_ptr<Subscriber<Req>> sub_;
};

} // namespace rbq_sdk
