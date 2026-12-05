// PTZ camera tour — the named settings and actions of /rbq/ptz/{set_param,set_service,get_param} and the detection
// topic /rbq/ptz/events (docs: SDK › ROS 2 › Services › PTZ and Topics › PTZ). Same steps as python/example/ptz/rbq_ptz.py.
// Only the PTZ head and its zoom camera move. The robot's legs do not.
//
//   rbq_ptz <networkInterface> [--follow]
//
//   1. read the head and camera state  2. centre, then aim at pan 20 deg / tilt 5 deg and zoom to 4x
//   3. save one full-resolution photo  4. motion detection on, print /rbq/ptz/events for 20 s, off again
//   5. with --follow: follow the box in the middle of the picture for 15 s  6. back to the centre
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/ParamClient.hpp>
#include <rbq_sdk/dds/Subscriber.hpp>
#include <rbq_sdk/idl/ros2/String_.hpp>

namespace {
constexpr double kDeg = M_PI / 180.0;

void check(const std::vector<rbq_sdk::ParamResult> &results)
{
    for (const auto &r : results)
        if (!r.ok) std::printf("  %s: refused (%s)\n", r.name.c_str(), r.reason.c_str());
}

void printState(rbq_sdk::ParamClient &ptz)
{
    const auto v = ptz.GetParam({"pan", "tilt", "zoom", "tracking"});
    if (!v[0].isSet()) { std::printf("   (no answer — is the PTZ head on and Ptz running?)\n"); return; }
    static const char *kTrack[] = {"idle", "following", "lost"};
    const int64_t t = v[3].toInt();
    std::printf("   pan %+.1f deg, tilt %+.1f deg, zoom %.1fx, follow %s\n", v[0].toDouble() / kDeg, v[1].toDouble() / kDeg,
                v[2].toDouble(), (t >= 0 && t <= 2) ? kTrack[t] : "?");
}

void sleepS(int s) { std::this_thread::sleep_for(std::chrono::seconds(s)); }
} // namespace

int main(int argc, char **argv)
{
    if (argc < 2) {
        std::printf("usage: %s <networkInterface> [--follow]\n", argv[0]);
        return 1;
    }
    const bool follow = argc > 2 && std::string(argv[2]) == "--follow";
    rbq_sdk::ChannelFactory::Instance().Init(/*domainId=*/0, argv[1]);
    rbq_sdk::ParamClient ptz("ptz");

    std::printf("1. state\n");
    printState(ptz);

    std::printf("2. centre, then aim and zoom\n");
    check(ptz.SetService({{"return_center", true}}));
    sleepS(3);
    check(ptz.SetParam({{"pan", 20 * kDeg}, {"tilt", 5 * kDeg}, {"zoom", 4.0}}));
    sleepS(4);
    printState(ptz);

    std::printf("3. photo (robot photo folder)\n");
    check(ptz.SetService({{"snapshot", true}}));

    std::printf("4. motion detection for 20 s — move something in front of the camera\n");
    int seen = 0;
    rbq_sdk::Subscriber<std_msgs::msg::dds_::String_> events(
        [&seen](const std_msgs::msg::dds_::String_ &m) { ++seen; std::printf("   detected: %s\n", m.data().c_str()); },
        "rt/rbq/ptz/events");
    check(ptz.SetService({{"detect_motion", true}}));
    sleepS(20);
    check(ptz.SetService({{"detect_motion", false}}));
    std::printf("   %d detection(s)\n", seen);

    if (follow) {
        std::printf("5. follow the middle of the picture for 15 s\n");
        check(ptz.SetParam({{"track_x1", 0.4}, {"track_y1", 0.35}, {"track_x2", 0.6}, {"track_y2", 0.65}}));
        for (int i = 0; i < 15; ++i) { sleepS(1); printState(ptz); }
        check(ptz.SetService({{"track_stop", true}}));
    }

    std::printf("6. back to the centre\n");
    check(ptz.SetService({{"return_center", true}}));
    return 0;
}
