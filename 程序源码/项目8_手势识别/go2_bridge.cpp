// 项目 8 · Go2 相机与运动接口。
// Python 在两个独立进程中调用此程序，camera 负责采图，control 负责动作。
// 二进制图像和动作确认各占一条管道，诊断信息统一写到标准错误。
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>
#include <unitree/robot/go2/video/video_client.hpp>

#include <net/if.h>
#include <unistd.h>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace go2 = unitree::robot::go2;
using namespace std::chrono_literals;

// 相机进程连续请求 JPEG，保留压缩形式传给 Python，避免重复编码。
// 接收端的 frames() 将先读长度，再按该长度读取一张照片。
int stream_images(std::FILE* pipe)
{
    // VideoClient 负责图像请求。进入循环前完成初始化，后续复用同一个客户端。
    go2::VideoClient camera;
    camera.SetTimeout(1.0f);  // 秒
    camera.Init();
    // 重复使用容器的存储空间，降低每帧重新分配的开销。
    std::vector<uint8_t> jpeg;
    int failures = 0;  // 连续失败计数
    for (;;) {
        // 每次取图前清空旧内容，失败时不会沿用上一帧。
        jpeg.clear();
        const auto status = camera.GetImageSample(jpeg);
        // 检查服务返回码和图像长度。16 MiB 上限与 Python 端保持一致。
        // 长度通过检查后仍需在 Python 中解码，才能确认图像有效。
        if (status != 0 || jpeg.size() < 4 || jpeg.size() > 16 * 1024 * 1024) {
            std::cerr << "DDS GetImageSample failed: " << status
                      << " (" << jpeg.size() << " bytes)\n";
            // 一次丢帧可以重试，连续三次失败就交给上层报告异常。
            if (++failures == 3) {
                return 1;
            }
            std::this_thread::sleep_for(250ms);  // 短暂等待，避免立即重复请求
            continue;
        }
        // 只有连续失败才会触发退出，成功收到图片后重新计数。
        failures = 0;
        // 每个帧头固定为小端 32 位无符号整数，只统计图像正文长度。
        const auto size = static_cast<uint32_t>(jpeg.size());  // 前面的长度检查保证可用 32 位表示
        // 从低位到高位依次取出 4 个字节，与 Python 的 <I 格式对应。
        const uint8_t header[] = {uint8_t(size), uint8_t(size >> 8),
                                  uint8_t(size >> 16), uint8_t(size >> 24)};
        // 输出顺序为长度头、JPEG 正文、刷新缓冲。
        // 任一步短写都会破坏帧的边界，立即停止传输比继续追加更容易定位故障。
        if (std::fwrite(header, 1, sizeof(header), pipe) != sizeof(header) ||
            std::fwrite(jpeg.data(), 1, jpeg.size(), pipe) != jpeg.size() ||
            std::fflush(pipe) != 0) {  // 让读取方立即获得完整帧
            return 1;
        }
        // 主动留出请求间隔。实际帧率还取决于网络和相机响应时间。
        std::this_thread::sleep_for(60ms);
    }
}

// 控制进程逐行接收动作名，一次处理一条指令。
int control(std::FILE* pipe)
{
    // SportClient 与相机使用不同的请求超时，运动服务有独立的响应周期。
    go2::SportClient robot;
    robot.SetTimeout(2.0f);  // 运动服务超时，单位为秒
    robot.Init();
    std::string action;
    // 父进程关闭标准输入后结束循环，已开始的动作按本轮逻辑处理完毕。
    while (std::getline(std::cin, action)) {
        int32_t status;
        // 与 gesture.py 中的 ACTIONS 保持一致，依次对应伸出一、二、三根手指。
        if (action == "Sit") {
            status = robot.Sit();  // 坐下
        } else if (action == "Hello") {
            status = robot.Hello();  // 招手
        } else if (action == "Heart") {
            status = robot.Heart();  // 比心
        } else {
            // 动作名不在允许列表中就拒绝，不执行其它命令。
            std::cerr << "Unknown action: " << action << '\n';
            return 2;
        }
        // 保留 SDK 原始错误码供排查。失败时不再发送后续的起立请求。
        if (status != 0) {
            std::cerr << action << " RPC failed: " << status << '\n';
            return 1;
        }
        std::cerr << action << " RPC accepted\n";
        // RPC 返回成功表示请求已被接受，不能据此推断动作已经执行完毕。
        // 坐下预留 3 秒，招手和比心各预留 5 秒。
        std::this_thread::sleep_for(action == "Sit" ? 3s : 5s);
        // 每轮动作后主动请求恢复站立，并单独检查该请求的结果。
        status = robot.StandUp();
        if (status != 0) {
            std::cerr << "StandUp RPC failed: " << status << '\n';
            return 1;
        }
        // 等待 2 秒后再通知上层可以接收下一条动作。
        std::this_thread::sleep_for(2s);
        // READY 是进程间的就绪标记，不能替代关节传感器对姿态的确认。
        if (std::fputs("READY\n", pipe) == EOF || std::fflush(pipe) != 0) {
            return 1;
        }
    }
    return 0;
}

// 参数依次为工作模式和网卡名。预览只会启动 camera 分支。
int main(int argc, char** argv)
{
    // 先校验输入，避免错误网卡或拼写错误的模式进入 SDK。
    if (argc != 3 || if_nametoindex(argv[2]) == 0 ||
        (std::string(argv[1]) != "camera" && std::string(argv[1]) != "control")) {
        std::cerr << "Usage: go2_bridge camera|control INTERFACE\n";
        return 2;  // 参数错误
    }
    try {
        // 将普通日志与供 Python 读取的数据隔离。
        // 先复制原标准输出，再重定向常规输出，只有 pipe 用于传输协议数据。
        const int pipe_fd = dup(STDOUT_FILENO);
        if (pipe_fd < 0) {
            std::perror("dup");
            return 1;  // 无法建立数据通道
        }
        // 用智能指针托管 FILE，正常返回或出现异常时都能关闭管道。
        std::unique_ptr<std::FILE, decltype(&std::fclose)> pipe(fdopen(pipe_fd, "wb"), std::fclose);
        if (!pipe) {
            std::perror("fdopen");
            // fdopen 失败时文件描述符仍归调用方所有，需要手动关闭。
            close(pipe_fd);
            return 1;
        }
        // 此后 SDK 即使向标准输出写入日志，内容也会被转到标准错误。
        if (dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
            std::perror("dup2");
            return 1;
        }
        // 两个子进程分别绑定同一块网卡，使用 Go2 的 DDS 域 0。
        unitree::robot::ChannelFactory::Instance()->Init(0, argv[2]);
        return std::string(argv[1]) == "camera" ? stream_images(pipe.get()) : control(pipe.get());
    // 向上层保留错误说明；Python 还会依据退出码判断子进程是否正常。
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;  // 运行异常
    }
}
