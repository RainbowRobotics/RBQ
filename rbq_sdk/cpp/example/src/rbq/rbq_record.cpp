// Snapshot, video recording and the black box — the app's capture buttons (/rbq/vision, /rbq/motion set_service).
// The files stay on the robot. With a folder, `video` also downloads what it recorded, over the robot's REST server
// (port 8080: /api/video/list and /api/video/file; snapshots are under /api/snapshot, the black box under /api/blackbox).
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <thread>

#include <rbq_sdk/dds/ChannelFactory.hpp>
#include <rbq_sdk/dds/ParamClient.hpp>
#include <rbq_sdk/nlohmann/json.hpp>

static bool report(const rbq_sdk::ParamResult &r)
{
    std::cout << r.name << ": " << (r.ok ? "ok" : "failed - " + r.reason) << "\n";
    return r.ok;
}

static std::string env(const char *name, const char *otherwise)
{
    const char *v = std::getenv(name);
    return v && *v ? v : otherwise;
}

/// GET from the robot into a file, true when complete. The settings go in on stdin, so the password shows up in no process list.
static bool curl(const std::string &path, const std::string &saveAs, bool resume)
{
    const std::string host = env("RBQ_HOST", "192.168.0.10"), pin = env("RBQ_PIN", "");
    const bool local = host == "127.0.0.1" || host == "localhost";
    if (!local && pin.empty()) {
        std::cerr << "set RBQ_PIN to the robot's key (docs/software/web-api.md, HTTPS)\n";
        return false;
    }
    std::ostringstream config;
    config << "url = " << std::quoted((local ? "http://" : "https://") + host + ":8080" + path) << "\n"
           << "user = " << std::quoted(env("RBQ_USER", "rb") + ":" + env("RBQ_PASS", "")) << "\n"
           << "output = " << std::quoted(saveAs) << "\n"
           << "connect-timeout = 5\nspeed-limit = 1\nspeed-time = 30\n";              // give up after 30 s without a byte
    if (!local) config << "insecure\npinnedpubkey = " << std::quoted(pin) << "\n";   // the certificate is self-made: the key checks the robot
    if (resume) config << "continue-at = \"-\"\n";                                   // carry on where an earlier try stopped
    FILE *p = popen("curl -fsS -K -", "w");
    if (!p) return false;
    const std::string text = config.str();
    fwrite(text.data(), 1, text.size(), p);
    return pclose(p) == 0;
}

/// Wait until the robot has finished the file, then fetch it — picking up where it stopped if the link drops.
static bool download(const std::string &path, const std::filesystem::path &folder)
{
    std::filesystem::create_directories(folder);
    const auto list = folder / ".list.json";
    double seconds = 0;
    bool there = false, usable = false;
    for (int i = 0; !usable && (there || i < 10); ++i) {   // hours of video take the robot many minutes — it gives up by itself, so wait as long as it says so
        if (i) std::this_thread::sleep_for(std::chrono::seconds(1));
        if (!curl("/api/video/list", list.string(), false)) return false;
        std::ifstream in(list);
        const auto listed = nlohmann::json::parse(in);
        there = false;
        for (const auto &f : listed.at("files"))
            if (f.at("path") == path) {
                there = true;
                usable = !f.value("recording", false);
                seconds = f.value("duration", 0.0);   // left out when the robot's storage is nearly full; the file still plays
            }
    }
    std::filesystem::remove(list);
    if (!usable) {
        std::cout << path << ": the robot did not finish the file\n";
        return false;
    }
    const auto saveAs = folder / std::filesystem::path(path).filename();
    for (int i = 0; i < 10; ++i) {
        if (curl("/api/video/file?path=" + path, saveAs.string(), true)) {
            std::cout << saveAs.string() << ": " << seconds << " s, " << std::filesystem::file_size(saveAs) / 1000000 << " MB\n";
            return true;
        }
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }
    return false;
}

static bool record(int seconds, const rbq_sdk::Param &view, const std::string &folder)
{
    rbq_sdk::ParamClient vision("vision");
    vision.SetTimeout(std::chrono::seconds(8));   // starting and stopping the encoders takes a few seconds
    if (!report(vision.SetService("video_record", view))) return false;
    bool on = true;
    for (int i = 0; i < seconds && on; ++i) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        const auto now = vision.GetParam({"recording", "recording_seconds", "recording_error"});
        on = !now[0].isSet() || now[0].toBool();
        if (on) std::cout << "recording " << now[1].toInt() << " s\r" << std::flush;
        else std::cout << "stopped by the robot - " << now[2].toString() << "\n";   // storage or no video
    }
    if (on) {
        std::cout << "\n";
        report(vision.SetService("video_record", false));
    }
    bool ok = true;
    std::istringstream paths(vision.GetParam({"recording_path"})[0].toString());
    for (std::string path; std::getline(paths, path, ',');) {
        std::cout << "on the robot: " << path << "\n";
        if (!folder.empty()) ok = download(path, folder) && ok;
    }
    return ok;
}

int main(int argc, char *argv[])
{
    const std::map<std::string, rbq_sdk::Param> views{{"front", 1}, {"rear", 2}, {"zoom", 31}, {"thermal", 32}, {"both", true}};
    if (argc < 3) {
        std::cout << "Usage: rbq_record <interface> snapshot\n"
                     "       rbq_record <interface> video <seconds> [front|rear|zoom|thermal|both] [folder]\n"
                     "       rbq_record <interface> blackbox\n"
                     "  interface      CycloneDDS interface, e.g. lo (on the robot) or eth0 (another host)\n"
                     "  zoom, thermal  the PTZ camera payload; zoom is the camera's own 1080p video. Default: both = front and rear\n"
                     "Downloading into [folder] needs curl and:\n"
                     "  RBQ_PASS  the robot's web account password (RBQ_USER: the account, default rb)\n"
                     "  RBQ_HOST  the robot's address, default 192.168.0.10 (127.0.0.1 on the robot or with the simulator)\n"
                     "  RBQ_PIN   the robot's key, sha256//... - not needed for 127.0.0.1. How to read it: docs/software/web-api.md, HTTPS\n";
        return 1;
    }
    rbq_sdk::ChannelFactory::Instance().Init(/*domainId=*/0, argv[1]);
    const std::string verb = argv[2];
    const auto view = views.find(argc >= 5 ? argv[4] : "both");

    if (verb == "snapshot") {
        rbq_sdk::ParamClient vision("vision");
        report(vision.SetService("snapshot", true));
    } else if (verb == "video" && argc >= 4 && view != views.end()) {
        return record(std::stoi(argv[3]), view->second, argc >= 6 ? argv[5] : "") ? 0 : 2;
    } else if (verb == "blackbox") {
        rbq_sdk::ParamClient motion("motion");
        report(motion.SetService("blackbox_save", true));   // robot state and cameras, 30 s before to 30 s after
    } else {
        std::cout << "unknown command or camera - run without arguments for the usage\n";
        return 1;
    }
    return 0;
}
