// Obstacle avoidance settings — the app's obstacle panel (/rbq/vision set_param·set_service) — and the switch
// itself (/rbq/motion set_service obstacle_avoid, after auto_start). The robot does not report the settings back.
#include <iostream>
#include <string>

#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/ParamClient.hpp>

static void report(const rbq_sdk::ParamResult &r)
{
    std::cout << r.name << ": " << (r.ok ? "ok" : "failed - " + r.reason) << "\n";
}

int main(int argc, char *argv[])
{
    if (argc < 6) {
        std::cout <<
            "Usage: rbq_obstacle <interface> <margin m> <range m> <stop|avoid> <mapping on|off> [on|off]\n"
            "\n"
            "  margin   distance kept from obstacles, 0.2-0.5 m\n"
            "  range    how far to the side the path may go round an obstacle, 0.5-1.0 m\n"
            "  stop     stop in front of an obstacle; avoid = walk round it\n"
            "  mapping  keep a map of obstacles seen behind the cameras' view\n"
            "  on|off   also turn obstacle avoidance on or off (needs control started)\n"
            "\n"
            "Example: rbq_obstacle eth0 0.3 0.8 avoid on on\n";
        return 1;
    }
    rbq_sdk::ChannelFactory::Instance().Init(/*domainId=*/0, argv[1]);
    rbq_sdk::ParamClient vision("vision");

    for (const auto &r : vision.SetParam({{"obstacle.margin", std::stod(argv[2])}, {"obstacle.range", std::stod(argv[3])}}))
        report(r);
    for (const auto &r : vision.SetService({{"obstacle.stop_mode", std::string(argv[4]) == "stop"},
                                            {"obstacle.mapping", std::string(argv[5]) == "on"}}))
        report(r);
    if (argc >= 7) {
        rbq_sdk::ParamClient motion("motion");
        report(motion.SetService("obstacle_avoid", std::string(argv[6]) == "on"));
    }
    return 0;
}
