/**
 * @file demo_takeover_dual.cpp
 * @author huangyujun@cvte.com
 * @brief 双臂接管遥操作 demo（1 主臂 + 1 从臂）
 * @copyright Copyright (c) 2026 CVTE
 */
#include <getopt.h>

#include <iostream>
#include <string>

#include "takeover_demo.h"

static void printUsage(const char* program_name) {
    std::cout << "用法: " << program_name << " [选项]" << std::endl;
    std::cout << "  -i, --master-ip IP     主臂 IP (默认: 10.42.0.102)" << std::endl;
    std::cout << "  -s, --slave-ip IP      从臂 IP (默认: 10.42.0.101)" << std::endl;
    std::cout << "  -f, --force FORCE      夹持力 (默认: 30.0)" << std::endl;
    std::cout << "  -r, --mirror MIRROR    镜像遥操 (默认: 0)" << std::endl;
    std::cout << "  -p, --replay PATH      回放 rec.jsonl 作为模拟推理信号" << std::endl;
    std::cout << "  -h, --help             帮助" << std::endl;
}

int main(int argc, char* argv[]) {
    CArmTakeoverTeleop::Config cfg;
    cfg.pairs = {{"10.42.0.102", "10.42.0.101"}};
    cfg.pairs[0].master_gripper_open = 0.04;
    cfg.pairs[0].slave_gripper_open = 0.04;
    std::string replay_path;

    static struct option long_options[] = {{"master-ip", required_argument, 0, 'i'},
                                           {"slave-ip", required_argument, 0, 's'},
                                           {"force", required_argument, 0, 'f'},
                                           {"mirror", required_argument, 0, 'r'},
                                           {"replay", required_argument, 0, 'p'},
                                           {"help", no_argument, 0, 'h'},
                                           {0, 0, 0, 0}};

    int c;
    while ((c = getopt_long(argc, argv, "i:s:f:r:p:h", long_options, nullptr)) != -1) {
        switch (c) {
        case 'i':
            cfg.pairs[0].master_ip = optarg;
            break;
        case 's':
            cfg.pairs[0].slave_ip = optarg;
            break;
        case 'f': {
            double f = std::stod(optarg);
            if (f > 0.0)
                cfg.clamping_force = f;
            else
                std::cout << "夹持力必须大于0夹爪才能移动" << std::endl;
        } break;
        case 'r':
            cfg.mirror_control = (std::stoi(optarg) != 0);
            break;
        case 'p':
            replay_path = optarg;
            break;
        case 'h':
            printUsage(argv[0]);
            return 0;
        default:
            printUsage(argv[0]);
            return 1;
        }
    }

    return runTakeoverDemo(cfg, 1, replay_path);
}
