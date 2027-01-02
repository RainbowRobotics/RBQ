// External CAN port (can2) on/off and mode — the same as the app's Settings › External CAN port, through the
// ext_can.* names of /rbq/motion/set_param and get_param. CAN FD robots only. Frames: rbq_can_port.
// Refused ("not owner") while a device holds control in the operator app; "the arm is attached on can2" with an arm.
#include <chrono>
#include <iostream>
#include <string>

#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/ParamClient.hpp>

static void show(rbq_sdk::ParamClient &motion)
{
    const auto v = motion.GetParam({"ext_can.enabled", "ext_can.active", "ext_can.fd", "ext_can.bitrate", "ext_can.dbitrate",
                                    "ext_can.reject"});
    if (!v[0].isSet()) {
        std::cout << "no answer - check the interface, and that the robot is a CAN FD robot with this software\n";
        return;
    }
    std::cout << "port " << (v[0].toBool() ? "on" : "off (arm and in-house devices)") << ", frames " << (v[1].toBool() ? "flowing" : "stopped");
    if (v[0].toBool())
        std::cout << ", " << (v[2].toBool() ? "CAN FD " : "classic CAN ") << v[3].toInt() << " bps"
                  << (v[2].toBool() ? " / data " + std::to_string(v[4].toInt()) + " bps" : "");
    std::cout << ", last change result " << v[5].toInt() << " (0 ok, 1 invalid value, 2 arm attached, 3 link failed)\n";
}

int main(int argc, char *argv[])
{
    const std::string mode = argc > 2 ? argv[2] : "";
    if (argc < 2 || (mode == "classic" && argc < 4) || (mode == "fd" && argc < 5) ||
        (!mode.empty() && mode != "off" && mode != "classic" && mode != "fd")) {
        std::cout <<
            "Usage: rbq_can_port_config <interface>                               show the port\n"
            "       rbq_can_port_config <interface> off                           give can2 back to the arm\n"
            "       rbq_can_port_config <interface> classic <bitrate>             open as classic CAN\n"
            "       rbq_can_port_config <interface> fd <bitrate> <data bitrate>   open as CAN FD\n"
            "\n"
            "  bitrate       125000, 250000, 500000 or 1000000\n"
            "  data bitrate  1000000, 2000000, 4000000 or 5000000 (not below bitrate)\n"
            "\n"
            "Example: rbq_can_port_config eth0 classic 500000\n";
        return 1;
    }
    rbq_sdk::ChannelFactory::Instance().Init(/*domainId=*/0, argv[1]);
    rbq_sdk::ParamClient motion("motion");
    motion.SetTimeout(std::chrono::seconds(10));   // the robot answers after it has relinked can2 (about a second)

    if (!mode.empty()) {
        rbq_sdk::ParamClient::Entries e{{"ext_can.enabled", mode != "off"}};
        if (mode != "off") {
            e.push_back({"ext_can.fd", mode == "fd"});
            e.push_back({"ext_can.bitrate", std::stoi(argv[3])});
            if (mode == "fd") e.push_back({"ext_can.dbitrate", std::stoi(argv[4])});
        }
        // Send every ext_can.* name in one call — the robot applies them together, once
        const auto r = motion.SetParam(e);
        std::cout << (r.front().ok ? "applied" : "failed - " + r.front().reason) << "\n";
    }
    show(motion);
    return 0;
}
