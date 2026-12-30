// 项目 7 · 通过 Go2 的 DDS 拍照服务保存 JPEG。
// 调用方式为 go2_photo 网卡名 [输出目录] [拍照张数]。
// 每次请求都返回一张压缩照片，写盘时直接保留相机给出的字节。
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/go2/video/video_client.hpp>

#include <net/if.h>
#include <unistd.h>

#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

namespace fs = std::filesystem;  // 缩短后续文件系统调用的写法

// 把一张有效响应写入独立文件。index 是本轮拍摄序号，从 1 开始。
void save_jpeg(const fs::path& directory, int index, const std::vector<uint8_t>& bytes)
{
    // JPEG 的起始标志为 FF D8。先排除空响应和明显错误的文件头。
    // 这里只检查格式标志，图像是否完整还要由解码器判断。
    if (bytes.size() < 4 || bytes[0] != 0xff || bytes[1] != 0xd8) {
        throw std::runtime_error("VideoClient returned an empty or non-JPEG response");
    }
    // 用本地时间记录拍摄时刻，便于与视频文件的采集时间对照。
    const std::time_t now = std::time(nullptr);
    std::tm local_time{};
    localtime_r(&now, &local_time);  // 写入调用方提供的时间结构
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &local_time);  // 年月日和时分秒
    // 时间精确到秒，额外加入进程号和序号，减少同秒拍摄引起的重名。
    const fs::path path = directory / (std::string(stamp) + "_" + std::to_string(getpid())
                                        + "_" + std::to_string(index) + ".jpg");
    // wbx 用二进制方式独占创建文件，遇到同名照片会保留原文件。
    std::FILE* file = std::fopen(path.c_str(), "wbx");  // 路径已存在时打开失败
    if (!file) {
        throw std::system_error(errno, std::generic_category(), path.string());
    }
    // 按单字节写入，让返回值直接表示已经写出的字节数。
    // 关闭文件时还会刷新缓冲区，因此要同时检查写入和关闭结果。
    const auto written = std::fwrite(bytes.data(), 1, bytes.size(), file);
    const int closed = std::fclose(file);  // 关闭时检查缓冲数据能否落盘
    if (written != bytes.size() || closed != 0) {
        // 只清理本次创建的残缺照片，以免后续把它当成有效样本。
        fs::remove(path);
        throw std::runtime_error("Could not finish writing " + path.string());
    }
    std::cout << "Saved " << path << " (" << bytes.size() << " bytes)" << std::endl;
}

// 入口负责校验参数、建立 DDS 通道并控制连续拍照的节奏。
int main(int argc, char** argv)
{
    // 帮助信息可以在未连接 Go2 时查看，此分支不初始化 SDK。
    const bool help = argc == 2 && std::string_view(argv[1]) == "--help";
    if (help || argc < 2 || argc > 4) {
        std::cout << "Usage: go2_photo INTERFACE [OUTPUT_DIR=photos] [COUNT=1]\n";
        return help ? 0 : 2;  // 区分主动查看帮助和参数错误
    }
    int count = 1;  // 默认单拍
    // 张数省略时只拍一张。指定张数时，整个参数都必须是正整数。
    if (argc == 4) {
        const std::string_view arg(argv[3]);
        const auto end = arg.data() + arg.size();
        // from_chars 返回解析停止的位置，例如 3abc 只会解析到数字 3。
        const auto parsed = std::from_chars(arg.data(), end, count);
        if (parsed.ec != std::errc{} || parsed.ptr != end || count < 1) {  // 同时检查溢出、尾随字符和范围
            std::cerr << "COUNT must be a positive integer.\n";
            return 2;
        }
    }
    // 传给 SDK 的是系统内的网卡名，例如 eth0。
    // 先查网卡索引，有助于把网卡拼写错误和相机超时区分开。
    if (if_nametoindex(argv[1]) == 0) {
        std::cerr << "Unknown network interface: " << argv[1] << ". Check ip -br addr.\n";
        return 2;
    }

    try {
        // 输出目录可以包含多级子目录。先确认能创建目录，再请求照片。
        const fs::path directory = argc >= 3 ? argv[2] : "photos";
        fs::create_directories(directory);
        // 使用 Go2 默认的 DDS 域 0，绑定命令行指定的有线网卡。
        // 必须先初始化通道工厂，再创建并初始化视频客户端。
        unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);
        unitree::robot::go2::VideoClient client;
        client.SetTimeout(1.0f);  // 单次请求的超时为 1 秒
        client.Init();

        // 外层循环按照片张数计数；内层重试不消耗新的拍照序号。
        for (int i = 0; i < count; ++i) {
            // 首张立即拍摄，后续每张在上一张保存完成后等待 3 秒。
            if (i > 0) {
                std::this_thread::sleep_for(std::chrono::seconds(3));
            }
            std::vector<uint8_t> bytes;  // 每张照片独立分配响应缓冲区
            // DDS 首次发现相机服务可能需要时间，每张照片最多请求 3 次。
            for (int attempt = 1; attempt <= 3; ++attempt) {
                // 重新请求前清空上次响应，保证失败数据不会混入下一张。
                bytes.clear();
                const auto rc = client.GetImageSample(bytes);  // 图像写入 bytes，rc 表示请求状态
                // 返回码为 0 代表服务调用成功，文件头检查仍由 save_jpeg 负责。
                if (rc == 0) {
                    break;
                }
                // 发生错误时一并输出返回码、重试次数和网卡，便于定位通信问题。
                std::cerr << "GetImageSample returned " << rc << " (attempt " << attempt
                          << "/3, interface " << argv[1] << ")\n";
                // 第三次仍失败就返回错误，避免将空缓冲区写成一张照片。
                if (attempt == 3) {
                    return 1;
                }
                std::this_thread::sleep_for(std::chrono::seconds(1));  // 等待服务恢复后再试
            }
            // 请求成功才写盘。序号加一，使第一张的文件名以 _1.jpg 结尾。
            save_jpeg(directory, i + 1, bytes);
        }
    // 目录权限、写盘失败和 SDK 异常统一输出到标准错误。
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
