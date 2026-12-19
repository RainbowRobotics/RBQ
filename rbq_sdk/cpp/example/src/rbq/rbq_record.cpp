// Snapshot, video recording and the black box — the app's capture buttons (/rbq/vision, /rbq/motion set_service).
// The files stay on the robot: list and download them over REST (/api/snapshot/list, /api/video/list, /api/blackbox/list).
#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/ParamClient.hpp>

static void report(const rbq_sdk::ParamResult &r)
{
    std::cout << r.name << ": " << (r.ok ? "ok" : "failed - " + r.reason) << "\n";
}

int main(int argc, char *argv[])
{
    if (argc < 3) {
        std::cout << "Usage: rbq_record <interface> snapshot\n"
                     "       rbq_record <interface> video <seconds>\n"
                     "       rbq_record <interface> blackbox\n"
                     "  interface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)\n";
        return 1;
    }
    rbq_sdk::ChannelFactory::Instance().Init(/*domainId=*/0, argv[1]);
    const std::string verb = argv[2];

    if (verb == "snapshot") {
        rbq_sdk::ParamClient vision("vision");
        report(vision.SetService("snapshot", true));
    } else if (verb == "video" && argc >= 4) {
        rbq_sdk::ParamClient vision("vision");
        vision.SetTimeout(std::chrono::seconds(8));   // starting and stopping the encoders takes a few seconds
        const auto start = vision.SetService("video_record", true);
        report(start);
        if (!start.ok) return 2;
        std::this_thread::sleep_for(std::chrono::seconds(std::stoi(argv[3])));
        report(vision.SetService("video_record", false));
    } else if (verb == "blackbox") {
        rbq_sdk::ParamClient motion("motion");
        report(motion.SetService("blackbox_save", true));   // robot state and the cameras' last seconds
    } else {
        std::cout << "unknown command: " << verb << "\n";
        return 1;
    }
    return 0;
}
