// Self-check of the ROS 2 transport (include/rbq_sdk/dds/Client.hpp) under the C++ SDK's SportClient and ArmClient:
// a fake robot service in this process answers /api/<service>/request on /api/<service>/response.
//   colcon test --packages-select rbq_client   (or run build/rbq_client/rbq_client_selftest)
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rbq_sdk/dds/ArmClient.hpp>
#include <rbq_sdk/dds/SportClient.hpp>

using api::msg::Request;
using api::msg::Response;

static int failures = 0;
#define CHECK(cond)                                                                   \
    do {                                                                              \
        if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++failures; } \
        else std::printf("ok   %s\n", #cond);                                         \
    } while (0)

// Answers every request except StopMove (1003, left unanswered for the timeout case). GetState returns a small map.
struct FakeRobot {
    rclcpp::Node::SharedPtr node = rclcpp::Node::make_shared("rbq_client_selftest_robot");
    std::mutex mx;
    Request last;
    int seen = 0;
    std::vector<rclcpp::Subscription<Request>::SharedPtr> subs;
    std::vector<rclcpp::Publisher<Response>::SharedPtr> pubs;

    void serve(const std::string& service) {
        const auto qos = rclcpp::QoS(rclcpp::KeepLast(8)).reliable();
        auto pub = node->create_publisher<Response>("/api/" + service + "/response", qos);
        pubs.push_back(pub);
        subs.push_back(node->create_subscription<Request>(
            "/api/" + service + "/request", qos, [this, pub](Request::ConstSharedPtr r) {
                {
                    std::lock_guard<std::mutex> lk(mx);
                    last = *r;
                    ++seen;
                }
                if (r->header.policy.noreply || r->header.identity.api_id == rbq_sdk::ROBOT_SPORT_API_ID_STOPMOVE) return;
                Response res;
                res.header.identity = r->header.identity;
                res.header.status.code = 0;
                if (r->header.identity.api_id == rbq_sdk::ROBOT_SPORT_API_ID_GETSTATE)
                    res.data = R"({"fsm_name":"STANDING","is_standing":"1"})";
                pub->publish(res);
            }));
    }
    Request snapshot(int& n) {
        std::lock_guard<std::mutex> lk(mx);
        n = seen;
        return last;
    }
};

int main()
{
    // A domain of its own: on a CI runner or dev PC a running sim's Network also answers /api/sport/request on domain 0.
    setenv("ROS_DOMAIN_ID", std::to_string(50 + ::getpid() % 50).c_str(), 1);
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    rclcpp::init(0, nullptr);
    FakeRobot robot;
    robot.serve("sport");
    robot.serve("arm");
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(robot.node);
    std::thread spin([&] { exec.spin(); });

    {
        rbq_sdk::SportClient sport;
        sport.SetTimeout(3.0f);   // the first call also waits for discovery
        CHECK(sport.GetApiVersion() == rbq_sdk::ROBOT_SPORT_API_VERSION);
        CHECK(sport.StandUp() == rbq_sdk::RPC_OK);

        int n = 0;
        CHECK(sport.Move(0.3f, 0.0f, -0.2f) == rbq_sdk::RPC_OK);
        Request r = robot.snapshot(n);
        CHECK(r.header.identity.api_id == rbq_sdk::ROBOT_SPORT_API_ID_MOVE);
        const auto j = nlohmann::json::parse(r.parameter, nullptr, /*allow_exceptions=*/false);   // empty when nothing came
        CHECK(j.is_object() && std::abs(j.value("x", 0.0f) - 0.3f) < 1e-6 && std::abs(j.value("z", 0.0f) + 0.2f) < 1e-6);
        CHECK(r.header.policy.noreply == false);

        std::map<std::string, std::string> state;
        CHECK(sport.GetState(state) == rbq_sdk::RPC_OK);
        CHECK(state["fsm_name"] == "STANDING" && state["is_standing"] == "1");

        std::string data;
        CHECK(sport.Call(1099, "{}", data) == rbq_sdk::RPC_ERR_CLIENT_API_NOT_REG);   // not registered → never sent

        sport.SetTimeout(0.3f);
        CHECK(sport.StopMove() == rbq_sdk::RPC_ERR_CLIENT_API_TIMEOUT);              // the fake never answers 1003

        sport.SetNoReply(true);
        CHECK(sport.Damp() == rbq_sdk::RPC_OK);   // returns once written
        for (int i = 0; i < 100; ++i) {
            r = robot.snapshot(n);
            if (r.header.identity.api_id == rbq_sdk::ROBOT_SPORT_API_ID_DAMP) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        CHECK(r.header.identity.api_id == rbq_sdk::ROBOT_SPORT_API_ID_DAMP && r.header.policy.noreply == true);
    }

    {
        rbq_sdk::ArmClient arm;
        arm.SetTimeout(3.0f);
        CHECK(arm.AutoStart() == rbq_sdk::RPC_OK);
        int n = 0;
        CHECK(robot.snapshot(n).header.identity.api_id == rbq_sdk::ROBOT_ARM_API_ID_AUTOSTART);
    }

    exec.cancel();
    spin.join();
    rclcpp::shutdown();
    std::printf(failures ? "%d failed\n" : "all passed\n", failures);
    return failures ? 1 : 0;
}
