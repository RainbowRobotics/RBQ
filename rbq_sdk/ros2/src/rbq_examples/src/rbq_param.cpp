// Read, set and run the robot's named settings and actions over the ROS 2 services /rbq/<group>/{get_param,
// set_param,set_service} — the same names and command line as the C++ and Python SDK examples (rbq_param).
//   ros2 run rbq_examples rbq_param motion get system.version trip.total.distance_m
//   ros2 run rbq_examples rbq_param audio set speaker_volume=60
//   ros2 run rbq_examples rbq_param vision service snapshot=true
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>

using rcl_interfaces::msg::ParameterType;
using rcl_interfaces::msg::ParameterValue;

// true/false -> bool, 12 -> integer, 0.5 -> double, anything else -> text ("" = empty text)
static ParameterValue parseValue(const std::string &s)
{
    ParameterValue v;
    if (s == "true" || s == "false") {
        v.type = ParameterType::PARAMETER_BOOL;
        v.bool_value = s == "true";
        return v;
    }
    try {
        size_t used = 0;
        if (s.find_first_of(".eE") == std::string::npos) {
            const long long n = std::stoll(s, &used);
            if (used == s.size()) { v.type = ParameterType::PARAMETER_INTEGER; v.integer_value = n; return v; }
        } else {
            const double d = std::stod(s, &used);
            if (used == s.size()) { v.type = ParameterType::PARAMETER_DOUBLE; v.double_value = d; return v; }
        }
    } catch (...) {}
    v.type = ParameterType::PARAMETER_STRING;
    v.string_value = s == "\"\"" ? std::string() : s;
    return v;
}

static std::string show(const ParameterValue &v)
{
    switch (v.type) {
    case ParameterType::PARAMETER_BOOL:    return v.bool_value ? "true" : "false";
    case ParameterType::PARAMETER_INTEGER: return std::to_string(v.integer_value);
    case ParameterType::PARAMETER_DOUBLE:  return std::to_string(v.double_value);
    case ParameterType::PARAMETER_STRING:  return "\"" + v.string_value + "\"";
    default:                               return "(not set)";
    }
}

template <typename Srv>
static typename Srv::Response::SharedPtr call(const rclcpp::Node::SharedPtr &node, const std::string &service,
                                              typename Srv::Request::SharedPtr req)
{
    auto client = node->create_client<Srv>(service);
    if (!client->wait_for_service(std::chrono::seconds(3))) {
        std::cerr << service << " not found — is the robot software running, and RMW/ROS_DOMAIN_ID set as in the docs?\n";
        return nullptr;
    }
    auto future = client->async_send_request(req);
    if (rclcpp::spin_until_future_complete(node, future, std::chrono::seconds(10)) != rclcpp::FutureReturnCode::SUCCESS) {
        std::cerr << service << ": no reply\n";
        return nullptr;
    }
    return future.get();
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    const auto args = rclcpp::remove_ros_arguments(argc, argv);
    if (args.size() < 4 || (args[2] != "get" && args[2] != "set" && args[2] != "service")) {
        std::cout << "Usage: rbq_param <group> get <name>...\n"
                     "       rbq_param <group> set <name>=<value>...\n"
                     "       rbq_param <group> service <name>=<value>...\n"
                     "  group  motion, vision, camera, ptz or audio\n";
        rclcpp::shutdown();
        return 1;
    }
    auto node = rclcpp::Node::make_shared("rbq_param");
    const std::string base = "/rbq/" + args[1];
    int rc = 0;

    if (args[2] == "get") {
        auto req = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
        req->names.assign(args.begin() + 3, args.end());
        if (auto res = call<rcl_interfaces::srv::GetParameters>(node, base + "/get_param", req)) {
            for (size_t i = 0; i < req->names.size() && i < res->values.size(); ++i)
                std::cout << req->names[i] << " = " << show(res->values[i]) << "\n";
        } else {
            rc = 2;
        }
    } else {
        auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
        for (size_t i = 3; i < args.size(); ++i) {
            const size_t eq = args[i].find('=');
            if (eq == std::string::npos) { std::cerr << "expected <name>=<value>: " << args[i] << "\n"; rclcpp::shutdown(); return 1; }
            rcl_interfaces::msg::Parameter p;
            p.name  = args[i].substr(0, eq);
            p.value = parseValue(args[i].substr(eq + 1));
            req->parameters.push_back(p);
        }
        const std::string service = base + (args[2] == "set" ? "/set_param" : "/set_service");
        if (auto res = call<rcl_interfaces::srv::SetParameters>(node, service, req)) {
            for (size_t i = 0; i < req->parameters.size() && i < res->results.size(); ++i) {
                std::cout << req->parameters[i].name << ": "
                          << (res->results[i].successful ? "ok" : "failed - " + res->results[i].reason) << "\n";
                if (!res->results[i].successful) rc = 2;
            }
        } else {
            rc = 2;
        }
    }
    rclcpp::shutdown();
    return rc;
}
