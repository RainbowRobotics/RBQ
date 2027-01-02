// Software version, serial number, what is fitted, and the trip counters — /rbq/motion/get_param.
// With "reset a" or "reset b" it also clears that trip counter, like the app (/rbq/motion/set_service trip_reset).
#include <iostream>
#include <string>
#include <vector>

#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/ParamClient.hpp>

int main(int argc, char *argv[])
{
    if (argc < 2) {
        std::cout << "Usage: rbq_robot_info <interface> [reset a|b]\n"
                     "  interface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)\n";
        return 1;
    }
    rbq_sdk::ChannelFactory::Instance().Init(/*domainId=*/0, argv[1]);
    rbq_sdk::ParamClient motion("motion");

    if (argc >= 4 && std::string(argv[2]) == "reset") {
        const auto r = motion.SetService("trip_reset", std::string(argv[3]));
        std::cout << "trip_reset " << argv[3] << ": " << (r.ok ? "ok" : "failed - " + r.reason) << "\n";
    }

    const std::vector<std::string> names = {
        "system.version", "system.serial",
        "feature.arm", "feature.wheel", "feature.slam", "feature.option", "feature.simulation",
        "trip.total.distance_m", "trip.total.time_s", "trip.total.steps",
        "trip.a.distance_m", "trip.b.distance_m",
    };
    const auto v = motion.GetParam(names);
    if (!v[0].isSet()) {
        std::cout << "No answer — is the robot software running, and is this the robot's network?\n";
        return 2;
    }
    std::cout << "version   " << v[0].toString() << "\n"
              << "serial    " << v[1].toString() << "\n"
              << "arm       " << (v[2].toString().empty() ? "none" : v[2].toString()) << "\n"
              << "wheel     " << (v[3].toBool() ? "yes" : "no") << "\n"
              << "slam      " << (v[4].toBool() ? "yes" : "no") << "\n"
              << "option    " << (v[5].toString().empty() ? "none" : v[5].toString()) << "\n"
              << "simulator " << (v[6].toBool() ? "yes" : "no") << "\n"
              << "total     " << v[7].toDouble() << " m, " << v[8].toInt() << " s, " << v[9].toInt() << " steps\n"
              << "trip A    " << v[10].toDouble() << " m\n"
              << "trip B    " << v[11].toDouble() << " m\n";
    return 0;
}
