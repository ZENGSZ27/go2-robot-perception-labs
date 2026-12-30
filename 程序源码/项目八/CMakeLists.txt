cmake_minimum_required(VERSION 3.16)
project(go2_gesture LANGUAGES CXX)

# 查找系统中已安装的 Unitree SDK2，复用它提供的头文件和库。
find_package(unitree_sdk2 CONFIG REQUIRED HINTS /opt/unitree_robotics)
add_executable(go2_bridge go2_bridge.cpp)
# 使用 C++17 编译示例，构建结果放在由 cmake -B 指定的目录下。
target_compile_features(go2_bridge PRIVATE cxx_std_17)
target_link_libraries(go2_bridge PRIVATE unitree_sdk2)

# 优先加载 SDK 配套的 CycloneDDS，防止 ROS 环境中的其它版本被优先链接。
target_link_options(go2_bridge PRIVATE "LINKER:--disable-new-dtags")
