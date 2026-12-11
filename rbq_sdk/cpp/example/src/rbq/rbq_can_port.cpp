#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <thread>

#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/Publisher.hpp>
#include <rbq_sdk/dds/Subscriber.hpp>
#include <rbq_sdk/idl/rbq/CanFrame_.hpp>
#include <rbq_sdk/idl/rbq/CanState_.hpp>

using namespace rbq_msgs::msg::dds_;

static void printUsage()
{
    std::cout <<
        "Usage: rbq_can_port <interface>\n"
        "\n"
        "  interface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)\n"
        "\n"
        "Sends one frame 0x123 on the external CAN port, then prints what the bus sends for 10 s.\n"
        "Turn the port on first: operator app Settings > External CAN port, or /rbq/motion/set_param ext_can.enabled.\n";
}

int main(int argc, char *argv[])
{
    if (argc < 2) {
        printUsage();
        return 1;
    }

    rbq_sdk::ChannelFactory::Instance().Init(/*domainId=*/0, argv[1]);

    // frames come in bursts - keep more than the default 8 samples
    auto readerQos = rbq_sdk::default_reader_qos();
    readerQos << dds::core::policy::History::KeepLast(64) << dds::core::policy::ResourceLimits(64, 1, 64);
    auto writerQos = rbq_sdk::default_writer_qos();
    writerQos << dds::core::policy::History::KeepLast(64) << dds::core::policy::ResourceLimits(64, 1, 64);

    rbq_sdk::Publisher<CanFrame_> pubTx("rt/rbq/can/tx", writerQos);

    std::atomic<bool> got{false}, active{false};
    std::atomic<unsigned> bitrate{0};
    rbq_sdk::Subscriber<CanState_> subState([&](const CanState_ &s) {
        active  = s.active();
        bitrate = s.bitrate();
        got     = true;
    }, "rt/rbq/can/state");
    rbq_sdk::Subscriber<CanFrame_> subRx([](const CanFrame_ &f) {
        std::printf("rx %s%03X [%zu]", (f.flags() & 4) ? "x" : "", f.id(), f.data().size());
        for (uint8_t b : f.data()) std::printf(" %02X", b);
        std::printf("\n");
    }, "rt/rbq/can/rx", readerQos);

    // DDS discovery, then the 10 Hz state
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    if (!got) {
        std::cout << "[rbq_can_port] no state on rt/rbq/can/state (Network not running?)" << std::endl;
        return 1;
    }
    if (!active) {
        std::cout << "[rbq_can_port] the port is off - turn it on in the operator app (Settings > External CAN port) or with ext_can.enabled" << std::endl;
        return 1;
    }
    std::cout << "[rbq_can_port] port open at " << bitrate.load() << " bps" << std::endl;

    CanFrame_ f;
    f.id(0x123);
    f.flags(0);
    f.data({0x01, 0x02, 0x03, 0x04});
    pubTx.write(f);
    std::cout << "[rbq_can_port] sent 123 [4] 01 02 03 04 - printing received frames for 10 s" << std::endl;

    std::this_thread::sleep_for(std::chrono::seconds(10));
    return 0;
}
