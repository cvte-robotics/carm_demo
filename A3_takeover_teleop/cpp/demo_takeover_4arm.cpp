/**
 * @file demo_takeover_4arm.cpp
 * @author huangyujun@cvte.com
 * @brief 四臂接管遥操作 demo（2 主臂 + 2 从臂）
 * @copyright Copyright (c) 2026 CVTE
 */
#include <getopt.h>

#include <iostream>
#include <string>

#include "takeover_demo.h"

static void printUsage(const char* program_name) {
    std::cout << "用法: " << program_name << " [选项]" << std::endl;
    std::cout << "  -i, --master1-ip IP    主臂1 IP (默认: 10.42.0.102)" << std::endl;
    std::cout << "  -s, --slave1-ip IP     从臂1 IP (默认: 10.42.0.101)" << std::endl;
    std::cout << "  -M, --master2-ip IP    主臂2 IP (默认: 10.42.0.104)" << std::endl;
    std::cout << "  -S, --slave2-ip IP     从臂2 IP (默认: 10.42.0.103)" << std::endl;
    std::cout << "  -f, --force FORCE      夹持力 (默认: 30.0)" << std::endl;
    std::cout << "  -r, --mirror MIRROR    镜像遥操 (默认: 0)" << std::endl;
    std::cout << "  -p, --replay PATH      回放 rec.jsonl 作为模拟推理信号" << std::endl;
    std::cout << "  -h, --help             帮助" << std::endl;
}

int main(int argc, char* argv[]) {
    CArmTakeoverTeleop::Config cfg;
    cfg.pairs = {{"10.42.0.102", "10.42.0.101"}, {"10.42.0.104", "10.42.0.103"}};
    std::string replay_path;

    static struct option long_options[] = {{"master1-ip", required_argument, 0, 'i'},
                                           {"slave1-ip", required_argument, 0, 's'},
                                           {"master2-ip", required_argument, 0, 'M'},
                                           {"slave2-ip", required_argument, 0, 'S'},
                                           {"force", required_argument, 0, 'f'},
                                           {"mirror", required_argument, 0, 'r'},
                                           {"replay", required_argument, 0, 'p'},
                                           {"help", no_argument, 0, 'h'},
                                           {0, 0, 0, 0}};

    int c;
    while ((c = getopt_long(argc, argv, "i:s:M:S:f:r:p:h", long_options, nullptr)) != -1) {
        switch (c) {
        case 'i':
            cfg.pairs[0].master_ip = optarg;
            break;
        case 's':
            cfg.pairs[0].slave_ip = optarg;
            break;
        case 'M':
            cfg.pairs[1].master_ip = optarg;
            break;
        case 'S':
            cfg.pairs[1].slave_ip = optarg;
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

    return runTakeoverDemo(cfg, 2, replay_path);
}
