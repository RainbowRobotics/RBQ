// Read, set and run any of the robot's named settings and actions — the same names as the ROS 2 services
// /rbq/<group>/{get_param,set_param,set_service}. The name lists are in the docs (SDK › ROS 2 › Services).
#include <iostream>
#include <string>
#include <vector>

#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/ParamClient.hpp>

static void printUsage()
{
    std::cout <<
        "Usage: rbq_param <interface> <group> get <name>...\n"
        "       rbq_param <interface> <group> set <name>=<value>...\n"
        "       rbq_param <interface> <group> service <name>=<value>...\n"
        "\n"
        "  interface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)\n"
        "  group      motion, vision, camera, ptz or audio\n"
        "  value      true / false, an integer, a number with a dot, or text (\"\" = empty text)\n"
        "\n"
        "Examples:\n"
        "  rbq_param eth0 motion get system.version trip.total.distance_m feature.arm\n"
        "  rbq_param eth0 audio set speaker_volume=60 output=robot\n"
        "  rbq_param eth0 vision service snapshot=true\n";
}

// true/false -> bool, 12 -> integer, 0.5 -> double, anything else -> text
static rbq_sdk::Param parseValue(const std::string &s)
{
    if (s == "true") return true;
    if (s == "false") return false;
    if (s == "\"\"") return std::string();
    try {
        size_t used = 0;
        if (s.find_first_of(".eE") == std::string::npos) {
            const long long n = std::stoll(s, &used);
            if (used == s.size()) return n;
        } else {
            const double d = std::stod(s, &used);
            if (used == s.size()) return d;
        }
    } catch (...) {}
    return s;
}

static std::string show(const rbq_sdk::Param &v)
{
    switch (v.type()) {
    case rbq_sdk::Param::Bool:    return v.toBool() ? "true" : "false";
    case rbq_sdk::Param::Integer: return std::to_string(v.toInt());
    case rbq_sdk::Param::Double:  return std::to_string(v.toDouble());
    case rbq_sdk::Param::String:  return "\"" + v.toString() + "\"";
    default:                      return "(not set)";
    }
}

int main(int argc, char *argv[])
{
    if (argc < 5) {
        printUsage();
        return 1;
    }
    const std::string verb = argv[3];
    rbq_sdk::ChannelFactory::Instance().Init(/*domainId=*/0, argv[1]);
    rbq_sdk::ParamClient client(argv[2]);

    if (verb == "get") {
        const std::vector<std::string> names(argv + 4, argv + argc);
        const auto values = client.GetParam(names);
        for (size_t i = 0; i < names.size(); ++i) std::cout << names[i] << " = " << show(values[i]) << "\n";
        return 0;
    }
    if (verb != "set" && verb != "service") {
        printUsage();
        return 1;
    }
    rbq_sdk::ParamClient::Entries entries;
    for (int i = 4; i < argc; ++i) {
        const std::string arg = argv[i];
        const size_t eq = arg.find('=');
        if (eq == std::string::npos) {
            std::cerr << "expected <name>=<value>: " << arg << "\n";
            return 1;
        }
        entries.emplace_back(arg.substr(0, eq), parseValue(arg.substr(eq + 1)));
    }
    const auto results = verb == "set" ? client.SetParam(entries) : client.SetService(entries);
    int failed = 0;
    for (const auto &r : results) {
        std::cout << r.name << ": " << (r.ok ? "ok" : "failed - " + r.reason) << "\n";
        failed += r.ok ? 0 : 1;
    }
    return failed == 0 ? 0 : 2;
}
