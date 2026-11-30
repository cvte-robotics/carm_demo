/**
 * @file takeover_demo.cpp
 * @author huangyujun@cvte.com
 * @brief 接管遥操作 demo 运行入口实现（双臂 / 四臂通用）
 * @copyright Copyright (c) 2026 CVTE
 */
#include "takeover_demo.h"

#include <jsoncpp/json/json.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <thread>

namespace {

volatile sig_atomic_t g_running = 1;
volatile sig_atomic_t g_stop_play = 0;

constexpr char kPlayKey = 'p';
constexpr char kStopKey = 's';
constexpr char kEstopKey = ' ';

struct termios g_orig_termios;
bool g_raw_mode = false;

void signalHandler(int signal) {
    if (signal == SIGINT || signal == SIGTERM) {
        std::cout << "\n捕获到信号 " << signal << ", 准备退出..." << std::endl;
        g_running = 0;
    }
}

void enterRawMode() {
    if (g_raw_mode) return;
    tcgetattr(STDIN_FILENO, &g_orig_termios);
    struct termios raw = g_orig_termios;
    raw.c_lflag &= ~(ICANON | ECHO);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 1;
    tcsetattr(STDIN_FILENO, TCSAFLUSH, &raw);
    g_raw_mode = true;
}

void leaveRawMode() {
    if (!g_raw_mode) return;
    tcsetattr(STDIN_FILENO, TCSAFLUSH, &g_orig_termios);
    g_raw_mode = false;
}

char waitForAnswer() {
    char c = 0;
    for (int i = 0; i < 100 && g_running; ++i) {
        if (read(STDIN_FILENO, &c, 1) > 0) return c;
    }
    return 'n';
}

Json::Value parseJsonLine(const std::string& line) {
    Json::CharReaderBuilder builder;
    Json::Value v;
    std::string errs;
    std::istringstream iss(line);
    if (!Json::parseFromStream(builder, iss, &v, &errs)) return Json::nullValue;
    return v;
}

bool extractArmTarget(const Json::Value& arm,
                      std::vector<double>& joint,
                      std::vector<double>& gripper) {
    joint.clear();
    gripper.clear();
    if (!arm.isObject() || !arm.isMember("reality")) return false;
    const Json::Value& r = arm["reality"];
    if (!r.isObject() || !r.isMember("pose") || !r["pose"].isArray()) return false;
    for (const auto& v : r["pose"]) joint.push_back(v.asDouble());
    if (joint.size() < 6) return false;

    if (arm.isMember("gripper") && arm["gripper"].isObject() &&
        arm["gripper"].isMember("gripper_pos"))
        gripper.push_back(arm["gripper"]["gripper_pos"].asDouble());
    return true;
}

/// 读取 rec.jsonl，把录制到的关节角 + 夹爪位置作为模拟推理信号注入。
class ReplayInjector {
public:
    ReplayInjector(CArmTakeoverTeleop& teleop, const std::string& path, int arm_count)
            : teleop_(teleop), path_(path), arm_count_(arm_count) {}

    /// 统计帧数并把各臂移动到播放路径初始位置
    bool initialize();

    /// 播放一遍（阻塞）：逐帧注入，直到播完或收到结束请求
    void playOnce();

private:
    CArmTakeoverTeleop& teleop_;
    std::string path_;
    int arm_count_;
    int total_frames_ = 0;
};

bool ReplayInjector::initialize() {
    std::ifstream in(path_);
    if (!in.is_open()) {
        std::cout << "[回放] 无法打开文件: " << path_ << std::endl;
        return false;
    }

    total_frames_ = 0;
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty()) ++total_frames_;
    }
    in.clear();
    in.seekg(0, std::ios::beg);

    while (std::getline(in, line)) {
        if (line.empty()) continue;
        Json::Value rec = parseJsonLine(line);
        if (rec == Json::nullValue) continue;

        Json::Value state = (rec.isObject() && rec.isMember("state")) ? rec["state"] : rec;
        const Json::Value& arms = state["arm"];
        if (!arms.isArray() || arms.empty()) continue;

        int n = std::min<int>(arms.size(), arm_count_);
        bool ok = true;
        for (int i = 0; i < n; ++i) {
            std::vector<double> joint, gripper;
            if (!extractArmTarget(arms[i], joint, gripper)) {
                ok = false;
                break;
            }
            if (!teleop_.moveJ(i, joint)) {
                std::cout << "[回放] 臂对" << i << " 移动到初始位置失败" << std::endl;
                ok = false;
                break;
            }
        }
        return ok;
    }

    std::cout << "[回放] 播放文件没有有效帧" << std::endl;
    return false;
}

void ReplayInjector::playOnce() {
    std::ifstream in(path_);
    if (!in.is_open()) {
        std::cout << "[回放] 无法打开文件: " << path_ << std::endl;
        return;
    }

    std::string line;
    double prev_t = -1.0;
    int processed = 0;
    auto last_print = std::chrono::steady_clock::now();
    while (g_running && !g_stop_play && std::getline(in, line)) {
        if (line.empty()) continue;
        ++processed;

        Json::Value rec = parseJsonLine(line);
        if (rec == Json::nullValue) continue;

        Json::Value state = (rec.isObject() && rec.isMember("state")) ? rec["state"] : rec;
        double t = (rec.isObject() && rec.isMember("t")) ? rec["t"].asDouble() : 0.0;

        if (prev_t >= 0.0 && t > prev_t) {
            double dt = t - prev_t;
            if (dt > 1.0) dt = 1.0;
            auto deadline = std::chrono::steady_clock::now() +
                            std::chrono::microseconds(static_cast<long long>(dt * 1e6));
            while (g_running && !g_stop_play && std::chrono::steady_clock::now() < deadline) {
                usleep(20000);
            }
        }
        prev_t = t;

        const Json::Value& arms = state["arm"];
        if (!arms.isArray()) continue;
        int n = std::min<int>(arms.size(), arm_count_);
        for (int i = 0; i < n; ++i) {
            std::vector<double> joint, gripper;
            if (extractArmTarget(arms[i], joint, gripper))
                teleop_.pushInferenceTarget(i, joint, gripper);
        }

        auto now = std::chrono::steady_clock::now();
        if (now - last_print >= std::chrono::seconds(1)) {
            double remain = (total_frames_ > 0)
                                    ? 100.0 * (1.0 - static_cast<double>(processed) / total_frames_)
                                    : 0.0;
            if (remain < 0.0) remain = 0.0;
            std::cout << "[回放] 剩余 " << static_cast<int>(remain) << "%" << std::endl;
            last_print = now;
        }
    }

    std::cout << (g_stop_play ? "[回放] 已结束播放" : "[回放] 播放结束") << std::endl;
}

/// p 启动一个回放线程，s 结束并回收；同一时刻最多一个。
class PlaybackManager {
public:
    explicit PlaybackManager(std::shared_ptr<ReplayInjector> injector) : injector_(injector) {}
    ~PlaybackManager() { stop(); }

    bool start() {
        if (running_.load()) return false;
        if (thread_.joinable()) thread_.join();
        g_stop_play = 0;
        running_ = true;
        thread_ = std::thread([this] {
            injector_->playOnce();
            running_ = false;
        });
        return true;
    }

    void stop() {
        g_stop_play = 1;
        if (thread_.joinable()) thread_.join();
    }

private:
    std::shared_ptr<ReplayInjector> injector_;
    std::thread thread_;
    std::atomic<bool> running_{false};
};

}  // namespace

int runTakeoverDemo(const CArmTakeoverTeleop::Config& cfg,
                    int arm_count,
                    const std::string& replay_path) {
    struct sigaction sa;
    sa.sa_handler = signalHandler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    if (sigaction(SIGINT, &sa, nullptr) == -1 || sigaction(SIGTERM, &sa, nullptr) == -1) {
        std::cerr << "无法注册信号处理器" << std::endl;
        return 1;
    }

    CArmTakeoverTeleop teleop(cfg);
    if (!teleop.initialize()) return 1;

    std::shared_ptr<ReplayInjector> injector;
    if (!replay_path.empty()) {
        injector = std::make_shared<ReplayInjector>(teleop, replay_path, arm_count);
        if (!injector->initialize()) {
            std::cout << "[回放] 初始化失败（无法移动到初始位置），退出" << std::endl;
            teleop.shutdown();
            return 1;
        }
    }

    std::unique_ptr<PlaybackManager> playback;
    if (injector) playback = std::make_unique<PlaybackManager>(injector);

    if (!teleop.switchToTeleop()) return 1;

    std::thread input([&teleop, &playback] {
        enterRawMode();
        char ch = 0;
        while (g_running) {
            if (read(STDIN_FILENO, &ch, 1) <= 0) {
                usleep(10000);
                continue;
            }
            if (ch == 'q') {
                g_running = 0;
                break;
            } else if (ch == '1') {
                teleop.switchToTeleop();
            } else if (ch == '2') {
                if (teleop.inferenceSignalRunning()) {
                    std::cout << "[警告] 推理信号仍在运行，切换可能导致机械臂跑飞。" << std::endl;
                    std::cout << "确认开始？(y/n): " << std::flush;
                    char ans = waitForAnswer();
                    if (ans == 'y' || ans == 'Y')
                        teleop.switchToInference();
                    else
                        std::cout << "[推理] 已取消切换" << std::endl;
                } else {
                    teleop.switchToInference();
                }
            } else if (ch == kPlayKey) {
                if (!playback) {
                    std::cout << "[播放] 未启用回放（请用 --replay PATH）" << std::endl;
                } else if (teleop.state() == CArmTakeoverTeleop::State::kInference) {
                    std::cout << (playback->start() ? "[播放] 开始播放" : "[播放] 已在播放中")
                              << std::endl;
                } else {
                    std::cout << "[播放] 请先按 2 进入推理模式" << std::endl;
                }
            } else if (ch == kStopKey) {
                if (playback) {
                    std::cout << "[播放] 结束播放" << std::endl;
                    playback->stop();
                }
            } else if (ch == kEstopKey) {
                std::cout << "[急停] 切回遥操" << std::endl;
                teleop.switchToTeleop();
            }
        }
        leaveRawMode();
    });

    std::cout << "1=遥操 2=推理 " << kPlayKey << "=播放 " << kStopKey << "=结束播放 " << kEstopKey
              << "=急停 q=退出" << std::endl;
    if (!replay_path.empty()) std::cout << "回放文件: " << replay_path << std::endl;

    while (g_running && !teleop.hasError()) usleep(100000);

    g_running = 0;
    if (input.joinable()) input.join();
    if (playback) playback->stop();
    teleop.shutdown();

    return 0;
}
