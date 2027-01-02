// The robot's sound — volume, output device, playing a clip and recording the robot microphone (/rbq/audio/*).
// Clips are the files the app uploads or records; their paths are listed by REST GET /api/audio/list.
#include <chrono>
#include <iostream>
#include <string>
#include <thread>

#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/ParamClient.hpp>

static void printUsage()
{
    std::cout <<
        "Usage: rbq_audio <interface> status\n"
        "       rbq_audio <interface> volume <speaker 0-100> [mic 0-100]\n"
        "       rbq_audio <interface> output <robot|ptz>\n"
        "       rbq_audio <interface> play <clip path> [loop]\n"
        "       rbq_audio <interface> stop\n"
        "       rbq_audio <interface> record <seconds>\n"
        "\n"
        "  interface  CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)\n";
}

static void report(const rbq_sdk::ParamResult &r)
{
    std::cout << r.name << ": " << (r.ok ? "ok" : "failed - " + r.reason) << "\n";
}

static void status(rbq_sdk::ParamClient &audio)
{
    const auto v = audio.GetParam({"speaker_volume", "mic_volume", "output", "input", "speaker_present",
                                   "mic_present", "playing", "playing_path", "recording", "recording_path"});
    if (!v[0].isSet()) {
        std::cout << "No answer — is the robot's vision software running?\n";
        return;
    }
    std::cout << "speaker " << v[0].toInt() << " %  (" << v[2].toString() << (v[4].toBool() ? "" : ", no speaker") << ")\n"
              << "mic     " << v[1].toInt() << " %  (" << v[3].toString() << (v[5].toBool() ? "" : ", no mic") << ")\n"
              << "playing " << (v[6].toBool() ? v[7].toString() : "-") << "\n"
              << "record  " << (v[8].toBool() ? v[9].toString() : "-") << "\n";
}

int main(int argc, char *argv[])
{
    if (argc < 3) {
        printUsage();
        return 1;
    }
    rbq_sdk::ChannelFactory::Instance().Init(/*domainId=*/0, argv[1]);
    rbq_sdk::ParamClient audio("audio");
    const std::string verb = argv[2];

    if (verb == "status") {
        status(audio);
    } else if (verb == "volume" && argc >= 4) {
        rbq_sdk::ParamClient::Entries e = {{"speaker_volume", std::stoi(argv[3])}};
        if (argc >= 5) e.emplace_back("mic_volume", std::stoi(argv[4]));
        for (const auto &r : audio.SetParam(e)) report(r);
    } else if (verb == "output" && argc >= 4) {
        report(audio.SetParam("output", std::string(argv[3])));
    } else if (verb == "play" && argc >= 4) {
        const bool loop = argc >= 5 && std::string(argv[4]) == "loop";
        report(audio.SetService(loop ? "play_loop" : "play", std::string(argv[3])));
    } else if (verb == "stop") {
        report(audio.SetService("play", std::string()));   // empty path = stop
    } else if (verb == "record" && argc >= 4) {
        const auto start = audio.SetService("record", true);
        report(start);
        if (!start.ok) return 2;
        std::this_thread::sleep_for(std::chrono::seconds(std::stoi(argv[3])));
        const std::string path = audio.GetParam({"recording_path"})[0].toString();
        report(audio.SetService("record", false));
        std::cout << "saved " << path << " (REST GET /api/audio/file?path=... to download)\n";
    } else {
        printUsage();
        return 1;
    }
    return 0;
}
