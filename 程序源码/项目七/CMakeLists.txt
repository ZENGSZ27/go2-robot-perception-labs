cmake_minimum_required(VERSION 3.16)
project(go2_media LANGUAGES CXX)

# 查找系统中已安装的 Unitree SDK2，复用它提供的头文件和库。
find_package(unitree_sdk2 CONFIG REQUIRED HINTS /opt/unitree_robotics)
add_executable(go2_photo photo.cpp)
# 使用 C++17 编译示例，构建结果放在由 cmake -B 指定的目录下。
target_compile_features(go2_photo PRIVATE cxx_std_17)
target_link_libraries(go2_photo PRIVATE unitree_sdk2)

# 与手势程序使用相同的动态库查找顺序，优先加载 SDK 自带的 DDS 库。
target_link_options(go2_photo PRIVATE "LINKER:--disable-new-dtags")
